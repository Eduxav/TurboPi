import math
import time


class SonarAvoidanceFSM:
    """
    Desvio local simples por sonar frontal.

    Filosofia:
      - detectar obstáculo frontal
      - medir esquerda e direita por pulsos
      - escolher o lado mais livre
      - girar até abrir a frente
      - contornar em arco fixo por um tempo mínimo
      - devolver suavemente ao nav
      - aplicar cooldown para não rearmar cedo

    update() retorna:
      (v_safe_cmps, w_safe_rps)

    Convenção:
      v > 0 => frente
      w > 0 => anti-horário
    """

    def __init__(self, ctrl_getter):
        self._ctrl = ctrl_getter

        self.state = "IDLE"
        self.state_t0 = time.monotonic()
        self._suspend_until = 0.0

        # sonar filtrado
        self._d_f = None
        self._d_prev = None
        self._last_sonar_t = None
        self._d_rate = 0.0

        # rearm / cooldown
        self._cooldown_until = 0.0
        self._rearm_latch = False

        # lado escolhido
        self._side_sign = +1.0   # +1 esquerda, -1 direita

        # scan por pulsos
        self._phase = "NONE"
        self._phase_t0 = time.monotonic()
        self._left_mean = None
        self._right_mean = None
        self._measure_acc = 0.0
        self._measure_cnt = 0

        # bypass / exit
        self._exit_hold_w = 0.0

    # --------------------------------------------------
    # helpers
    # --------------------------------------------------
    @staticmethod
    def _clamp(x, lo, hi):
        return lo if x < lo else hi if x > hi else x

    def _set_state(self, st: str):
        self.state = st
        self.state_t0 = time.monotonic()

    def _set_phase(self, ph: str):
        self._phase = ph
        self._phase_t0 = time.monotonic()

    def suspend_temporarily(self, sec: float = 0.8):
        """
        Usado quando outra FSM (ex.: bump) assume prioridade.
        """
        until = time.monotonic() + max(0.0, float(sec))
        self._suspend_until = max(self._suspend_until, until)
        self.reset(keep_filter=True)

    def reset(self, keep_filter: bool = True):
        self.state = "IDLE"
        self.state_t0 = time.monotonic()

        self._cooldown_until = 0.0
        self._rearm_latch = False

        self._side_sign = +1.0

        self._phase = "NONE"
        self._phase_t0 = time.monotonic()
        self._left_mean = None
        self._right_mean = None
        self._measure_acc = 0.0
        self._measure_cnt = 0

        self._exit_hold_w = 0.0

        if not keep_filter:
            self._d_f = None
            self._d_prev = None
            self._last_sonar_t = None
            self._d_rate = 0.0

    def _filter_sonar(self, sonar_m, now):
        d_min_valid = float(self._ctrl("sonar_min_valid_m", 0.05))
        d_max_valid = float(self._ctrl("sonar_max_valid_m", 2.50))
        ema_alpha = float(self._ctrl("sonar_ema_alpha", 0.35))
        rate_deadband_mps = float(self._ctrl("sonar_rate_deadband_mps", 0.02))

        if sonar_m is None:
            return None, 0.0

        try:
            d_raw = float(sonar_m)
        except Exception:
            return None, 0.0

        if not (d_min_valid <= d_raw <= d_max_valid):
            return None, 0.0

        if self._d_f is None:
            self._d_f = d_raw
            self._d_prev = d_raw
            self._last_sonar_t = now
            self._d_rate = 0.0
            return self._d_f, self._d_rate

        dt = max(1e-3, now - (self._last_sonar_t if self._last_sonar_t is not None else now))
        self._d_f = (1.0 - ema_alpha) * float(self._d_f) + ema_alpha * d_raw
        self._d_rate = (float(self._d_f) - float(self._d_prev)) / dt
        self._d_prev = float(self._d_f)
        self._last_sonar_t = now

        if abs(self._d_rate) < rate_deadband_mps:
            self._d_rate = 0.0

        return self._d_f, self._d_rate

    def _start_measure(self):
        self._measure_acc = 0.0
        self._measure_cnt = 0

    def _push_measure(self, d_f):
        self._measure_acc += float(d_f)
        self._measure_cnt += 1

    def _mean_measure(self):
        if self._measure_cnt <= 0:
            return None
        return self._measure_acc / float(self._measure_cnt)

    # --------------------------------------------------
    # update
    # --------------------------------------------------
    def update(self, v_cmd: float, w_cmd: float, sonar_m: float, navinfo=None):
        now = time.monotonic()
        navinfo = navinfo if navinfo is not None else {}

        # suspensão temporária
        if now < self._suspend_until:
            navinfo["sonar_state"] = "SUSPENDED"
            return float(v_cmd), float(w_cmd)

        d_f, d_rate = self._filter_sonar(sonar_m, now)
        if d_f is None:
            navinfo["sonar_state"] = "NO_SONAR"
            return float(v_cmd), float(w_cmd)

        # ---------------- CONFIG ----------------
        warn_m = float(self._ctrl("sonar_warn_m", 0.32))
        hard_stop_m = float(self._ctrl("sonar_hard_stop_m", 0.14))
        open_front_m = float(self._ctrl("sonar_open_front_m", 0.28))
        recover_free_m = float(self._ctrl("sonar_recover_free_m", 0.40))
        rearm_m = float(self._ctrl("sonar_rearm_m", 0.42))

        side_margin_m = float(self._ctrl("sonar_side_margin_m", 0.04))
        trigger_close_rate_mps = float(self._ctrl("sonar_trigger_close_rate_mps", 0.05))

        scan_turn_rps = float(self._ctrl("sonar_scan_turn_rps", 0.55))
        scan_angle_deg = float(self._ctrl("sonar_scan_angle_deg", 30.0))
        scan_pulse_s_cfg = self._ctrl("sonar_scan_pulse_s", None)
        scan_settle_s = float(self._ctrl("sonar_scan_settle_s", 0.30))
        scan_measure_s = float(self._ctrl("sonar_scan_measure_s", 0.10))
        scan_measure_cycles = int(self._ctrl("sonar_scan_measure_cycles", 3))

        bypass_v_cmps = float(self._ctrl("sonar_bypass_v_cmps", 6.0))
        bypass_turn_rps = float(self._ctrl("sonar_bypass_turn_rps", 0.22))
        bypass_min_s = float(self._ctrl("sonar_bypass_min_s", 1.10))

        exit_s = float(self._ctrl("sonar_exit_s", 0.50))
        cooldown_s = float(self._ctrl("sonar_cooldown_s", 1.00))
        max_w_total_rps = float(self._ctrl("sonar_max_w_total_rps", 0.85))

        # pulso de 30° calculado automaticamente se não vier no cfg
        if scan_pulse_s_cfg is None:
            scan_pulse_s = math.radians(scan_angle_deg) / max(1e-6, abs(scan_turn_rps))
        else:
            scan_pulse_s = float(scan_pulse_s_cfg)

        st_dt = now - self.state_t0
        ph_dt = now - self._phase_t0

        # ---------------- rearm / cooldown ----------------
        if self._rearm_latch and d_f >= rearm_m:
            self._rearm_latch = False

        if now < self._cooldown_until:
            navinfo["sonar_state"] = "COOLDOWN"
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            return float(v_cmd), float(w_cmd)

        # ==================================================
        # IDLE
        # ==================================================
        if self.state == "IDLE":
            # trigger simples: obstáculo à frente e aproximando
            should_trigger = (
                (not self._rearm_latch) and
                (float(v_cmd) > 0.0) and
                (
                    d_f <= hard_stop_m or
                    (d_f < warn_m and d_rate < -trigger_close_rate_mps)
                )
            )

            if should_trigger:
                # preferência inicial: aproveita comando atual
                if abs(float(w_cmd)) > 0.05:
                    self._side_sign = +1.0 if float(w_cmd) >= 0.0 else -1.0
                else:
                    self._side_sign = float(self._ctrl("sonar_default_turn_pref", +1.0))

                self._rearm_latch = True
                self._left_mean = None
                self._right_mean = None
                self._set_state("CHOOSE_SIDE_LEFT")
                self._set_phase("TURN")
                navinfo["sonar_state"] = "CHOOSE_SIDE_LEFT"
                navinfo["sonar_m"] = float(d_f)
                navinfo["sonar_d_rate_mps"] = float(d_rate)
                return 0.0, 0.0

            navinfo["sonar_state"] = "IDLE"
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            return float(v_cmd), float(w_cmd)

        # ==================================================
        # CHOOSE_SIDE_LEFT / RIGHT
        # gira 30°, espera 0.30 s, mede parado
        # ==================================================
        if self.state in ("CHOOSE_SIDE_LEFT", "CHOOSE_SIDE_RIGHT"):
            sign = +1.0 if self.state == "CHOOSE_SIDE_LEFT" else -1.0

            # 1) TURN
            if self._phase == "TURN":
                if ph_dt < scan_pulse_s:
                    navinfo["sonar_state"] = self.state
                    navinfo["sonar_phase"] = "TURN"
                    navinfo["sonar_m"] = float(d_f)
                    return 0.0, float(sign * scan_turn_rps)

                self._set_phase("SETTLE")
                return 0.0, 0.0

            # 2) SETTLE
            if self._phase == "SETTLE":
                if ph_dt < scan_settle_s:
                    navinfo["sonar_state"] = self.state
                    navinfo["sonar_phase"] = "SETTLE"
                    navinfo["sonar_m"] = float(d_f)
                    return 0.0, 0.0

                self._start_measure()
                self._set_phase("MEASURE")
                return 0.0, 0.0

            # 3) MEASURE
            if self._phase == "MEASURE":
                self._push_measure(d_f)

                enough_time = ph_dt >= scan_measure_s
                enough_cycles = self._measure_cnt >= scan_measure_cycles

                navinfo["sonar_state"] = self.state
                navinfo["sonar_phase"] = "MEASURE"
                navinfo["sonar_m"] = float(d_f)
                navinfo["sonar_measure_cnt"] = int(self._measure_cnt)

                if not (enough_time or enough_cycles):
                    return 0.0, 0.0

                mean_d = self._mean_measure()
                if self.state == "CHOOSE_SIDE_LEFT":
                    self._left_mean = mean_d
                    self._set_state("CHOOSE_SIDE_RIGHT")
                    self._set_phase("TURN")
                else:
                    self._right_mean = mean_d
                    self._set_state("DECIDE")

                return 0.0, 0.0

        # ==================================================
        # DECIDE
        # ==================================================
        if self.state == "DECIDE":
            left_d = -1e9 if self._left_mean is None else float(self._left_mean)
            right_d = -1e9 if self._right_mean is None else float(self._right_mean)

            if left_d > right_d + side_margin_m:
                self._side_sign = +1.0
            elif right_d > left_d + side_margin_m:
                self._side_sign = -1.0
            else:
                # empate: mantém preferência anterior / do nav
                self._side_sign = +1.0 if self._side_sign >= 0.0 else -1.0

            self._set_state("TURN_TO_SIDE")

            navinfo["sonar_state"] = "DECIDE"
            navinfo["sonar_left_mean"] = float(left_d)
            navinfo["sonar_right_mean"] = float(right_d)
            navinfo["sonar_side_sign"] = float(self._side_sign)
            return 0.0, float(self._side_sign * scan_turn_rps)

        # ==================================================
        # TURN_TO_SIDE
        # gira até abrir a frente
        # ==================================================
        if self.state == "TURN_TO_SIDE":
            if d_f >= open_front_m:
                self._set_state("BYPASS")

                navinfo["sonar_state"] = "BYPASS"
                navinfo["sonar_side_sign"] = float(self._side_sign)
                return float(bypass_v_cmps), float(self._side_sign * bypass_turn_rps)

            navinfo["sonar_state"] = "TURN_TO_SIDE"
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            navinfo["sonar_side_sign"] = float(self._side_sign)
            return 0.0, float(self._side_sign * scan_turn_rps)

        # ==================================================
        # BYPASS
        # contorna em arco fixo por um tempo mínimo
        # ==================================================
        if self.state == "BYPASS":
            v_safe = float(bypass_v_cmps)
            w_safe = float(self._side_sign * bypass_turn_rps)

            # se fechou muito de novo, volta a girar
            if d_f <= hard_stop_m:
                self._set_state("TURN_TO_SIDE")
                navinfo["sonar_state"] = "BYPASS->TURN_TO_SIDE"
                navinfo["sonar_m"] = float(d_f)
                return 0.0, float(self._side_sign * scan_turn_rps)

            enough_time = st_dt >= bypass_min_s
            enough_free = d_f >= recover_free_m

            if enough_time and enough_free:
                self._exit_hold_w = w_safe
                self._set_state("EXIT")

                navinfo["sonar_state"] = "EXIT"
                navinfo["sonar_m"] = float(d_f)
                return float(v_safe), float(w_safe)

            navinfo["sonar_state"] = "BYPASS"
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            navinfo["sonar_side_sign"] = float(self._side_sign)
            return v_safe, w_safe

        # ==================================================
        # EXIT
        # devolve suavemente ao nav
        # ==================================================
        if self.state == "EXIT":
            mix = self._clamp(st_dt / max(1e-3, exit_s), 0.0, 1.0)
            hold_w = float(self._exit_hold_w) * (1.0 - mix)

            v_safe = float(v_cmd)
            w_safe = self._clamp(float(w_cmd) + hold_w, -max_w_total_rps, max_w_total_rps)

            if st_dt >= exit_s:
                self._cooldown_until = now + cooldown_s
                self._set_state("IDLE")

            navinfo["sonar_state"] = "EXIT"
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_hold_w"] = float(hold_w)
            return v_safe, w_safe

        # fallback
        self._set_state("IDLE")
        navinfo["sonar_state"] = "IDLE_FALLBACK"
        return float(v_cmd), float(w_cmd)
