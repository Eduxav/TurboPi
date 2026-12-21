#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import math
from typing import List, Tuple, Optional, Dict, Any


import numpy as np
from app_config import calconfig
cfg = calconfig.load_config()


def wrap_pi(a: float) -> float:
    return float(np.arctan2(np.sin(a), np.cos(a)))


def clamp(x: float, lo: float, hi: float) -> float:
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x

def deep_get(obj, path, default=None):
    cur = obj
    for part in path.split("."):
        if cur is None:
            return default

        if isinstance(cur, dict):
            if part not in cur:
                return default
            cur = cur[part]
        else:
            if not hasattr(cur, part):
                return default
            cur = getattr(cur, part)

    return cur
    
class TurboPiPurePursuitNavigator:
    """
    Pure Pursuit + state machine (TRACK / HOLD_MAP) + launch_point (ALIGN->DRIVE)
    com calibração unificada em cfg.SLAM2.Control.*

    Retorna:
      v_cmps (cm/s)  (pode ser negativo)
      w_rps          (neg=esq, pos=dir)
      done (bool)
      navinfo (dict)
    """

    def __init__(self, mapper, pose_est=None):
        self.cfg = cfg
        self.mapper = mapper
        self.pose_est = pose_est
        calconfig.subscribe(self)

        # estado NAV
        self._nav_state = "TRACK"
        self._nav_state_t0 = time.time()
        self._nav_hold_ok_count = 0
        self._nav_wiggle_dir = 1.0

        # filtros/prev
        self._alpha_f = 0.0
        self._w_prev = 0.0
        self._v_prev_cmps = 0.0
        self._v_prev_cmd = 0.0

        self._last_ctrl_t = time.time()
        self._last_launch_t = time.time()

        # assinatura do path
        self._path_sig = None
        self._i0_last = 0

        # launch state
        self._lp_cmd_sig = None
        self._lp_state = "LP_ALIGN"
        self._lp_start_time = 0.0
        self._lp_yaw_target = 0.0
        self._lp_goal = (0.0, 0.0)
        
        self.done_launch = 0

    # ============================================================
    # CFG helpers
    # ============================================================
    def _mapper_cfg(self, name: str, default):
        mcfg = getattr(self.cfg, "Mapper", None)
        if mcfg is None:
            return default
        return getattr(mcfg, name, default)

    def _ctrl(self, key, default=None):
        return deep_get(self.cfg, f"SLAM2.Control.{key}", default)

    def _nav(self, key, default=None):
        return deep_get(self.cfg, f"SLAM2.Nav.{key}", default)
  
    # ============================================================
    # Mapper thresholds (log-odds)
    # ============================================================
    def _lo_thresholds(self) -> Tuple[float, float]:
        max_lo = float(self._mapper_cfg("max_log_odds", 8.0))
        lo_occ_thr = float(self._mapper_cfg("lo_occ_thr_frac", 0.5)) * max_lo
        lo_free_thr = float(self._mapper_cfg("lo_free_thr_frac", -0.1)) * max_lo
        if lo_free_thr > lo_occ_thr:
            lo_free_thr, lo_occ_thr = lo_occ_thr, lo_free_thr
        return lo_free_thr, lo_occ_thr

    def _cell_class(self, lo_val: float) -> str:
        lo_free, lo_occ = self._lo_thresholds()
        v = float(lo_val)
        if v >= lo_occ:
            return "occ"
        if v <= lo_free:
            return "free"
        return "unk"

    def _grid_value(self, r: int, c: int) -> Optional[float]:
        g = self.mapper.grid
        H, W = g.shape
        if r < 0 or r >= H or c < 0 or c >= W:
            return None
        return float(g[r, c])

    # ============================================================
    # PATH quality on map (unknown/occupied corridor)
    # ============================================================
    def path_map_quality(self, path_xy: List[Tuple[float, float]]) -> Tuple[float, float, int]:
        if not path_xy or len(path_xy) < 2:
            return 1.0, 1.0, 0

        tf = self.mapper.tf
        step_m = float(self._nav("nav_path_sample_step_m", 0.10))
        corridor = int(self._nav("nav_corridor_cells", 2))

        unk = 0
        occ = 0
        tot = 0

        lastx, lasty = path_xy[0]
        carry = 0.0

        for (x, y) in path_xy[1:]:
            dx = x - lastx
            dy = y - lasty
            seg = math.hypot(dx, dy)
            if seg < 1e-9:
                lastx, lasty = x, y
                continue

            ux = dx / seg
            uy = dy / seg
            dist = step_m - carry

            while dist <= seg:
                sx = lastx + ux * dist
                sy = lasty + uy * dist

                r, c = tf.meters_to_cell(float(sx), float(sy))
                v0 = self._grid_value(r, c)

                if v0 is None:
                    unk += 1
                    tot += 1
                    dist += step_m
                    continue

                cls0 = self._cell_class(v0)
                if cls0 == "unk":
                    unk += 1

                is_occ = (cls0 == "occ")

                if (not is_occ) and corridor > 0:
                    for dr in range(-corridor, corridor + 1):
                        rr = r + dr
                        for dc in range(-corridor, corridor + 1):
                            cc = c + dc
                            vv = self._grid_value(rr, cc)
                            if vv is None:
                                continue
                            if self._cell_class(vv) == "occ":
                                is_occ = True
                                break
                        if is_occ:
                            break

                if is_occ:
                    occ += 1

                tot += 1
                dist += step_m

            carry = (carry + seg) % step_m
            lastx, lasty = x, y

        if tot <= 0:
            return 1.0, 1.0, 0

        return (unk / tot), (occ / tot), tot

    # ============================================================
    # Pure pursuit helpers
    # ============================================================
    @staticmethod
    def _closest_index(path_xy: List[Tuple[float, float]], x: float, y: float) -> Tuple[int, float]:
        best_i = 0
        best_d = 1e18
        for i, (px, py) in enumerate(path_xy):
            d = (px - x) * (px - x) + (py - y) * (py - y)
            if d < best_d:
                best_d = d
                best_i = i
        return best_i, math.sqrt(best_d)

    @staticmethod
    def _lookahead_point(path_xy: List[Tuple[float, float]], i0: int, x: float, y: float, Ld: float) -> Tuple[int, Tuple[float, float]]:
        acc = 0.0
        lastx, lasty = path_xy[i0]
        for i in range(i0 + 1, len(path_xy)):
            px, py = path_xy[i]
            acc += math.hypot(px - lastx, py - lasty)
            lastx, lasty = px, py
            if acc >= Ld:
                return i, (px, py)
        return len(path_xy) - 1, path_xy[-1]

    # ============================================================
    # State machine helpers
    # ============================================================
    def _nav_set_state(self, s: str, reason: str = ""):
        if self._nav_state != s:
            self._nav_state = s
            self._nav_state_t0 = time.time()
            self._nav_hold_ok_count = 0

    def _nav_time_in_state(self) -> float:
        return time.time() - self._nav_state_t0

    # ============================================================
    # Unificados: yaw, slew, PWM, sonar
    # ============================================================
    def _yaw_w_cmd(self, yaw_err_rad: float) -> float:
        k_yaw = float(self._ctrl("k_yaw", 1.0))
        w_max = float(self.cfg.car.max_radratio_rps)
        w_cmd = clamp(k_yaw * yaw_err_rad, -w_max, +w_max)

        return float(w_cmd)


    def _apply_w_pulse(self, w_req: float, now: float) -> Tuple[float, Dict[str, float]]:
        info = {
            "w_pwm_active": 0.0,
            "w_pwm_duty": 0.0,
            "w_pwm_period_s": 0.0,
        }

        w_req = float(w_req)
        sgn = 1.0 if w_req >= 0.0 else -1.0
        aw = abs(w_req)

        w_pulse_min = float(self._ctrl("w_pulse_min_rps", 0.35))
        period = float(self._ctrl("w_pulse_period_s", 0.30))
        enable = bool(self._ctrl("w_pulse_enable", True))

        if (not enable)  or (w_pulse_min <= 0.0) or (period <= 1e-3):
            return w_req, info

        if aw >= w_pulse_min:
            return w_req, info

        duty = clamp(aw / w_pulse_min, 0.0, 1.0)
        #print("duty",aw / w_pulse_min)
        duty_min = float(self._ctrl("w_pulse_duty_min", 0.08))
        if duty < duty_min:
            duty = duty_min

        reset_delta = float(self._ctrl("w_pulse_duty_reset_delta", 0.25))

        last_sign = float(getattr(self, "_w_pwm_sign", 0.0))
        last_duty = float(getattr(self, "_w_pwm_duty", -1.0))
        t0 = float(getattr(self, "_w_pwm_t0", now))

        if (last_sign == 0.0) or (sgn != last_sign) or (abs(duty - last_duty) > reset_delta):
            t0 = now
            self._w_pwm_t0 = t0

        self._w_pwm_sign = sgn
        self._w_pwm_duty = duty
        phase = (now - t0) % period
        on_time = duty * period

        w_out = (sgn * w_pulse_min) if (phase < on_time) else 0.0

        info["w_pwm_active"] = 1.0
        info["w_pwm_duty"] = float(duty)
        info["w_pwm_period_s"] = float(period)
        return float(w_out), info
    
    def _apply_sonar_safety(
        self,
        v_cmps_final: float,
        w_rps_final: float,
        sonar_m: float,
        navinfo: Dict[str, Any],
    ) -> Tuple[float, float]:
        """
        Sonar safety com FSM de evasão:
          IDLE    -> operação normal
          SCAN    -> mede esquerda/direita e escolhe lado
          TURN    -> gira parado até abrir espaço
          ESCAPE  -> anda um mínimo contornando
          RECOVER -> devolve gradualmente ao nav

        Retorna:
          v_cmps_safe, w_rps_safe
        """
        import time
        import math

        def _clamp(x, lo, hi):
            return lo if x < lo else hi if x > hi else x

        use_sonar = bool(self._ctrl("use_sonar_safety", True))
        if (not use_sonar) or (sonar_m is None):
            return float(v_cmps_final), float(w_rps_final)

        try:
            d_raw = float(sonar_m)
        except Exception:
            return float(v_cmps_final), float(w_rps_final)

        d_min_valid = float(self._ctrl("sonar_min_valid_m", 0.05))
        d_max_valid = float(self._ctrl("sonar_max_valid_m", 2.50))
        if not (d_min_valid <= d_raw <= d_max_valid):
            return float(v_cmps_final), float(w_rps_final)

        now = time.perf_counter()

        # --------------------------------------------------
        # Parâmetros
        # --------------------------------------------------
        warn_m = float(self._ctrl("sonar_warn_m", 0.30))
        turn_start_m = float(self._ctrl("sonar_turn_start_m", 0.20))
        stop_m = float(self._ctrl("sonar_stop_m", 0.10))
        resume_m = float(self._ctrl("sonar_resume_m", 0.15))
        clear_turn_m = float(self._ctrl("sonar_clear_turn_m", 0.18))
        clear_escape_m = float(self._ctrl("sonar_clear_escape_m", 0.30))
        rearm_m = float(self._ctrl("sonar_rearm_m", 0.38))

        stop_frames = int(self._ctrl("sonar_stop_frames", 2))
        ema_alpha = float(self._ctrl("sonar_ema_alpha", 0.8))
        rate_deadband_mps = float(self._ctrl("sonar_rate_deadband_mps", 0.03))
        closing_trigger_mps = float(self._ctrl("sonar_closing_trigger_mps", 0.08))

        sonar_turn_only_rps = float(self._ctrl("sonar_turn_only_rps", 0.40))
        sonar_turn_bias_min = float(self._ctrl("sonar_turn_bias_min_rps", 0.08))
        sonar_turn_bias_max = float(self._ctrl("sonar_turn_bias_max_rps", 0.70))
        sonar_max_w_total_rps = float(self._ctrl("sonar_max_w_total_rps", 0.80))

        # SCAN
        sonar_scan_turn_rps = float(self._ctrl("sonar_scan_turn_rps", 0.30))
        sonar_scan_side_s = float(self._ctrl("sonar_scan_side_s", 0.35))
        sonar_scan_settle_s = float(self._ctrl("sonar_scan_settle_s", 0.18))
        sonar_scan_confirm_cycles = int(self._ctrl("sonar_scan_confirm_cycles", 3))
        sonar_scan_margin_m = float(self._ctrl("sonar_scan_margin_m", 0.05))
        sonar_scan_pref_default = float(self._ctrl("sonar_scan_pref_default", 1.0))

        # TURN
        sonar_turn_min_s = float(self._ctrl("sonar_turn_min_s", 0.40))
        sonar_turn_good_frames = int(self._ctrl("sonar_turn_good_frames", 3))
        sonar_scan_bad_steps = int(self._ctrl("sonar_scan_bad_steps", 10))
        sonar_scan_improve_eps_mps = float(self._ctrl("sonar_scan_improve_eps_mps", 0.04))

        # ESCAPE
        sonar_escape_v_cmps = float(self._ctrl("sonar_escape_v_cmps", 7.0))
        sonar_escape_w_rps = float(self._ctrl("sonar_escape_w_rps", 0.18))
        sonar_escape_min_s = float(self._ctrl("sonar_escape_min_s", 0.90))

        # RECOVER
        sonar_recover_s = float(self._ctrl("sonar_recover_s", 0.60))

        # Predictive
        sonar_v_scale_floor = float(self._ctrl("sonar_v_scale_floor", 0.18))
        sonar_closing_gain = float(self._ctrl("sonar_closing_gain", 0.8))

        # --------------------------------------------------
        # Memória / init
        # --------------------------------------------------
        if not hasattr(self, "_sonar_state"):
            self._sonar_state = "IDLE"

        if not hasattr(self, "_sonar_state_ts"):
            self._sonar_state_ts = now

        if not hasattr(self, "_sonar_f_m"):
            self._sonar_f_m = d_raw

        if not hasattr(self, "_sonar_prev_f_m"):
            self._sonar_prev_f_m = d_raw

        if not hasattr(self, "_sonar_prev_ts"):
            self._sonar_prev_ts = now

        if not hasattr(self, "_sonar_stop_cnt"):
            self._sonar_stop_cnt = 0

        if not hasattr(self, "_sonar_turn_pref"):
            self._sonar_turn_pref = 1.0 if w_rps_final >= 0.0 else -1.0

        if not hasattr(self, "_sonar_turn_good_cnt"):
            self._sonar_turn_good_cnt = 0

        if not hasattr(self, "_sonar_bad_cnt"):
            self._sonar_bad_cnt = 0

        if not hasattr(self, "_sonar_rearm_latch"):
            self._sonar_rearm_latch = False

        if not hasattr(self, "_sonar_scan_phase"):
            self._sonar_scan_phase = "INIT"

        if not hasattr(self, "_sonar_scan_phase_ts"):
            self._sonar_scan_phase_ts = now

        if not hasattr(self, "_sonar_scan_left_best"):
            self._sonar_scan_left_best = 0.0

        if not hasattr(self, "_sonar_scan_right_best"):
            self._sonar_scan_right_best = 0.0

        if not hasattr(self, "_sonar_scan_left_cnt"):
            self._sonar_scan_left_cnt = 0

        if not hasattr(self, "_sonar_scan_right_cnt"):
            self._sonar_scan_right_cnt = 0

        # --------------------------------------------------
        # Filtro
        # --------------------------------------------------
        d_prev_f = float(self._sonar_f_m)
        d_f = (1.0 - ema_alpha) * d_prev_f + ema_alpha * d_raw
        self._sonar_f_m = d_f

        dt = max(1e-3, now - float(self._sonar_prev_ts))
        d_prev = float(self._sonar_prev_f_m)
        d_rate = (d_f - d_prev) / dt
        self._sonar_prev_f_m = d_f
        self._sonar_prev_ts = now

        if abs(d_rate) < rate_deadband_mps:
            d_rate = 0.0

        # --------------------------------------------------
        # Helpers
        # --------------------------------------------------
        def _set_state(st: str):
            self._sonar_state = st
            self._sonar_state_ts = now

        def _set_scan_phase(ph: str):
            self._sonar_scan_phase = ph
            self._sonar_scan_phase_ts = now

        st = self._sonar_state
        st_dt = now - float(self._sonar_state_ts)

        # contador de stop
        if d_f <= stop_m:
            self._sonar_stop_cnt += 1
        else:
            self._sonar_stop_cnt = 0

        # rearm
        if self._sonar_rearm_latch and d_f >= rearm_m:
            self._sonar_rearm_latch = False

        # --------------------------------------------------
        # Trigger da evasão
        # --------------------------------------------------
        forward_cmd = (v_cmps_final > 4.0)
        imminent_block = (self._sonar_stop_cnt >= stop_frames)
        strong_closing = (forward_cmd and d_f < turn_start_m and d_rate < -closing_trigger_mps)
        print("Safety",st)
        if st == "IDLE" and (not self._sonar_rearm_latch) and (imminent_block or strong_closing):
            # trava decisão inicial
            if abs(w_rps_final) > 0.08:
                self._sonar_turn_pref = 1.0 if w_rps_final >= 0.0 else -1.0
            else:
                self._sonar_turn_pref = sonar_scan_pref_default

            self._sonar_turn_good_cnt = 0
            self._sonar_bad_cnt = 0
            self._sonar_scan_left_best = 0.0
            self._sonar_scan_right_best = 0.0
            self._sonar_scan_left_cnt = 0
            self._sonar_scan_right_cnt = 0
            self._sonar_rearm_latch = True

            _set_state("SCAN")
            _set_scan_phase("SETTLE_CENTER")
            st = "SCAN"
            st_dt = 0.0

        # --------------------------------------------------
        # SCAN: mede esquerda e direita
        # --------------------------------------------------
        if st == "SCAN":
            ph = self._sonar_scan_phase
            ph_dt = now - float(self._sonar_scan_phase_ts)

            v_safe = 0.0
            w_safe = 0.0

            if ph == "SETTLE_CENTER":
                if ph_dt >= sonar_scan_settle_s:
                    self._sonar_scan_left_best = d_f
                    self._sonar_scan_right_best = d_f
                    self._sonar_scan_left_cnt = 0
                    self._sonar_scan_right_cnt = 0
                    _set_scan_phase("TURN_LEFT")

            elif ph == "TURN_LEFT":
                w_safe = +abs(sonar_scan_turn_rps)
                if ph_dt >= sonar_scan_side_s:
                    _set_scan_phase("MEASURE_LEFT")

            elif ph == "MEASURE_LEFT":
                if d_f > self._sonar_scan_left_best:
                    self._sonar_scan_left_best = d_f
                self._sonar_scan_left_cnt += 1
                if self._sonar_scan_left_cnt >= sonar_scan_confirm_cycles:
                    _set_scan_phase("TURN_RIGHT")

            elif ph == "TURN_RIGHT":
                # tempo dobrado para ir da posição esquerda até direita
                w_safe = -abs(sonar_scan_turn_rps)
                if ph_dt >= (2.0 * sonar_scan_side_s):
                    _set_scan_phase("MEASURE_RIGHT")

            elif ph == "MEASURE_RIGHT":
                if d_f > self._sonar_scan_right_best:
                    self._sonar_scan_right_best = d_f
                self._sonar_scan_right_cnt += 1
                if self._sonar_scan_right_cnt >= sonar_scan_confirm_cycles:
                    _set_scan_phase("DECIDE")

            elif ph == "DECIDE":
                left_best = float(self._sonar_scan_left_best)
                right_best = float(self._sonar_scan_right_best)

                if left_best > (right_best + sonar_scan_margin_m):
                    self._sonar_turn_pref = +1.0
                elif right_best > (left_best + sonar_scan_margin_m):
                    self._sonar_turn_pref = -1.0
                else:
                    # empate: usa tendência do nav anterior ou default
                    if abs(w_rps_final) > 0.08:
                        self._sonar_turn_pref = 1.0 if w_rps_final >= 0.0 else -1.0
                    else:
                        self._sonar_turn_pref = sonar_scan_pref_default

                _set_state("TURN")
                st = "TURN"
                st_dt = 0.0

            navinfo["sonar_state"] = "SCAN"
            navinfo["sonar_scan_phase"] = ph
            navinfo["sonar_scan_left_best"] = float(self._sonar_scan_left_best)
            navinfo["sonar_scan_right_best"] = float(self._sonar_scan_right_best)
            navinfo["sonar_turn_pref"] = float(self._sonar_turn_pref)
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            navinfo["reject_reason"] = (navinfo.get("reject_reason", "") + " | sonar_scan").strip()

            return float(v_safe), float(w_safe)

        # --------------------------------------------------
        # TURN: gira parado com lado travado
        # --------------------------------------------------
        if st == "TURN":
            if d_rate > sonar_scan_improve_eps_mps:
                self._sonar_turn_good_cnt += 1
                self._sonar_bad_cnt = 0
            else:
                self._sonar_bad_cnt += 1
                self._sonar_turn_good_cnt = max(0, self._sonar_turn_good_cnt - 1)

            # se insistiu e não abriu, troca lado
            if self._sonar_bad_cnt >= sonar_scan_bad_steps:
                self._sonar_turn_pref *= -1.0
                self._sonar_bad_cnt = 0
                self._sonar_turn_good_cnt = 0

            v_safe = 0.0
            w_safe = self._sonar_turn_pref * sonar_turn_only_rps

            enough_turn_time = (st_dt >= sonar_turn_min_s)
            enough_clearance = (d_f >= clear_turn_m)
            enough_good = (self._sonar_turn_good_cnt >= sonar_turn_good_frames)

            if enough_turn_time and enough_clearance and enough_good:
                _set_state("ESCAPE")
                st = "ESCAPE"
                st_dt = 0.0

            navinfo["sonar_state"] = "TURN"
            navinfo["turn_only"] = True
            navinfo["sonar_turn_pref"] = float(self._sonar_turn_pref)
            navinfo["sonar_turn_good_cnt"] = int(self._sonar_turn_good_cnt)
            navinfo["sonar_bad_cnt"] = int(self._sonar_bad_cnt)
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            navinfo["reject_reason"] = (navinfo.get("reject_reason", "") + " | sonar_turn_only").strip()

            return float(v_safe), float(w_safe)

        # --------------------------------------------------
        # ESCAPE: avança um mínimo contornando
        # --------------------------------------------------
        if st == "ESCAPE":
            v_safe = float(sonar_escape_v_cmps)
            w_safe = self._sonar_turn_pref * sonar_escape_w_rps

            if d_f <= resume_m:
                _set_state("TURN")
                navinfo["sonar_state"] = "ESCAPE->TURN"
                return 0.0, float(self._sonar_turn_pref * sonar_turn_only_rps)

            enough_time = (st_dt >= sonar_escape_min_s)
            enough_clearance = (d_f >= clear_escape_m)

            if enough_time and enough_clearance:
                _set_state("RECOVER")
                st = "RECOVER"
                st_dt = 0.0

            navinfo["sonar_state"] = "ESCAPE"
            navinfo["sonar_turn_pref"] = float(self._sonar_turn_pref)
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            navinfo["reject_reason"] = (navinfo.get("reject_reason", "") + " | sonar_escape").strip()

            return float(v_safe), float(w_safe)

        # --------------------------------------------------
        # RECOVER: devolve ao nav de forma suave
        # --------------------------------------------------
        if st == "RECOVER":
            mix = _clamp(st_dt / max(1e-3, sonar_recover_s), 0.0, 1.0)

            hold_w = self._sonar_turn_pref * sonar_escape_w_rps * (1.0 - mix)
            v_safe = float(v_cmps_final)
            w_safe = _clamp(w_rps_final + hold_w, -sonar_max_w_total_rps, sonar_max_w_total_rps)

            if d_f <= resume_m:
                _set_state("TURN")
                navinfo["sonar_state"] = "RECOVER->TURN"
                return 0.0, float(self._sonar_turn_pref * sonar_turn_only_rps)

            if st_dt >= sonar_recover_s and d_f >= rearm_m:
                _set_state("IDLE")

            navinfo["sonar_state"] = "RECOVER"
            navinfo["sonar_turn_pref"] = float(self._sonar_turn_pref)
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            navinfo["reject_reason"] = (navinfo.get("reject_reason", "") + " | sonar_recover").strip()

            return float(v_safe), float(w_safe)

        # --------------------------------------------------
        # IDLE: ação preditiva normal
        # --------------------------------------------------
        if d_f >= warn_m:
            navinfo["sonar_state"] = "IDLE"
            navinfo["sonar_m"] = float(d_f)
            navinfo["sonar_d_rate_mps"] = float(d_rate)
            return float(v_cmps_final), float(w_rps_final)

        # risco progressivo
        risk = (warn_m - d_f) / max(1e-6, (warn_m - stop_m))
        risk = _clamp(risk, 0.0, 1.0)

        closing_term = _clamp(max(0.0, -d_rate) * sonar_closing_gain, 0.0, 0.35)
        risk = _clamp(risk + closing_term, 0.0, 1.0)

        if d_f < turn_start_m:
            v_scale = max(sonar_v_scale_floor, 1.0 - 0.85 * risk)
        else:
            v_scale = max(0.35, 1.0 - 0.55 * risk)

        v_safe = v_cmps_final * v_scale

        if abs(w_rps_final) > 0.05:
            turn_pref = 1.0 if w_rps_final >= 0.0 else -1.0
        else:
            turn_pref = float(self._sonar_turn_pref)

        w_bias = sonar_turn_bias_min + (sonar_turn_bias_max - sonar_turn_bias_min) * risk
        w_safe = w_rps_final + turn_pref * w_bias
        w_safe = _clamp(w_safe, -sonar_max_w_total_rps, sonar_max_w_total_rps)

        navinfo["sonar_state"] = "IDLE"
        navinfo["sonar_m"] = float(d_f)
        navinfo["sonar_d_rate_mps"] = float(d_rate)
        navinfo["sonar_risk"] = float(risk)
        navinfo["sonar_turn_pref"] = float(turn_pref)
        navinfo["sonar_w_bias"] = float(turn_pref * w_bias)

        if d_f < turn_start_m:
            navinfo["reject_reason"] = (navinfo.get("reject_reason", "") + " | sonar_predict_turn").strip()
        else:
            navinfo["reject_reason"] = (navinfo.get("reject_reason", "") + " | sonar_warn").strip()

        return float(v_safe), float(w_safe)
  
    # ============================================================
    # compute_cmd
    # ============================================================
    def compute_cmd(
        self,
        pose: Tuple[float, float, float],
        path_xy: List[Tuple[float, float]],
        sonar_m: float,
    ):
        x, y, th = float(pose[0]), float(pose[1]), float(pose[2])

        navinfo: Dict[str, Any] = {
            "state": self._nav_state,
            "lidar_quality": 0.0,
            "lidar_ok": False,
            "reject_reason": "",
            "lidar_last_score": 0.0,
            "frac_unknown": 1.0,
            "frac_occ": 1.0,
            "samples": 0,
            "need_replan": False,
            "need_clear_dynamic": False,
            "need_recovery": False,
            "recovery_mode": "",
            "turn_only": False,
        }

        now = time.time()
        dt_ctrl = max(1e-3, now - getattr(self, "_last_ctrl_t", now))
        dt_cap = float(self._ctrl("dt_ctrl_cap_s", 0.20))
        dt_ctrl = min(dt_ctrl, dt_cap)
        self._last_ctrl_t = now

        th_fwd = th

        if not path_xy or len(path_xy) < 2:
            return 0.0, 0.0, True, navinfo

        goal_tol_m = float(self._ctrl("goal_tol_m", 0.10))
        gx, gy = path_xy[-1]
        dist_goal = math.hypot(gx - x, gy - y)
        if dist_goal <= goal_tol_m*2:
            self._nav_set_state("TRACK", reason="goal_reached")
            navinfo["state"] = self._nav_state
            self._w_prev = 0.0
            self._v_prev_cmd = 0.0
            return 0.0, 0.0, True, navinfo

        q = 0.0
        q_last = 0.0
        ok = False
        rej = ""

        if self.pose_est is not None:
            st = self.pose_est.get_state_info()
            q = float(st.get("lidar_quality", 0.0))
            q_last = float(st.get("last_score", q))
            ok = bool(st.get("lidar_ok", False))
            rej = str(st.get("reject_reason", ""))

        rej_l = rej.lower()
        benign = (
            ("match_throttled" in rej_l)
            or ("hold_map" in rej_l)
            or ("scan_invalid" in rej_l)
        )
        if q_last <= 0.0 and benign:
            q_last = q

        ok_eff = ok
        if (not ok_eff) and benign and (q >= 0.60):
            ok_eff = True

        navinfo["lidar_quality"] = float(q)
        navinfo["lidar_ok"] = bool(ok_eff)
        navinfo["reject_reason"] = str(rej)
        navinfo["lidar_last_score"] = float(q_last)

        frac_unk, frac_occ, nsmpl = self.path_map_quality(path_xy)
        navinfo["frac_unknown"] = float(frac_unk)
        navinfo["frac_occ"] = float(frac_occ)
        navinfo["samples"] = int(nsmpl)

        Q_BAD = float(self._nav("q_bad", 0.22))
        Q_OK = float(self._nav("q_ok", 0.60))
        UNK_BAD = float(self._nav("unk_bad", 0.65))
        OCC_BAD = float(self._nav("occ_bad", 0.30))
        HOLD_OK_FRAMES = int(self._nav("hold_ok_frames", 10))
        HOLD_TIMEOUT_S = float(self._nav("hold_timeout_s", 1.2))

        planner_bad = (frac_unk > UNK_BAD) or (frac_occ > OCC_BAD)
        loc_bad = (
            (q_last < Q_BAD)
            or ("score_low" in rej_l)
            or ("no_match" in rej_l)
            or ("no_localizer" in rej_l)
        )

        if self._nav_state != "HOLD_MAP":
            if planner_bad or loc_bad:
                self._nav_set_state("HOLD_MAP", reason=f"planner_bad={planner_bad} loc_bad={loc_bad}")
            else:
                self._nav_set_state("TRACK", reason="ok")
        else:
            good_now = (q_last >= Q_OK) and (not planner_bad)

            if good_now:
                self._nav_hold_ok_count += 1
            else:
                self._nav_hold_ok_count = 0

            if self._nav_hold_ok_count >= HOLD_OK_FRAMES:
                self._nav_set_state("TRACK", reason=f"hold_ok_frames>={HOLD_OK_FRAMES}")

            if self._nav_time_in_state() > HOLD_TIMEOUT_S:
                navinfo["need_recovery"] = True
                if planner_bad:
                    navinfo["need_replan"] = True
                    navinfo["need_clear_dynamic"] = True
                self._nav_state_t0 = time.time()

        navinfo["state"] = self._nav_state

        if self._nav_state == "HOLD_MAP":
            speed_cmd = 0.0
            wiggle = float(self._nav("hold_wiggle_rps", 0.0))
            wiggle_after = float(self._nav("hold_wiggle_after_s", 0.25))

            if wiggle > 0.0 and self._nav_time_in_state() > wiggle_after:
                ang_ratio = float(self._nav_wiggle_dir) * wiggle
            else:
                ang_ratio = 0.0

            w_max = float(self.cfg.car.max_radratio_rps)
            ang_ratio = clamp(ang_ratio, -w_max, +w_max)
            self._w_prev = ang_ratio
            return float(speed_cmd), float(ang_ratio), False, navinfo

        v_prev_cmd = float(getattr(self, "_v_prev_cmd", 0.0))
        max_v_cmps = float(self.cfg.car.max_speed_cmps)
        v_prev_cmps = (abs(v_prev_cmd) / 100.0) * max_v_cmps

        sig = (
            len(path_xy),
            float(path_xy[0][0]),
            float(path_xy[0][1]),
            float(path_xy[-1][0]),
            float(path_xy[-1][1]),
        )
        if self._path_sig is None:
            self._path_sig = sig
        elif sig != self._path_sig:
            self._i0_last = 0
            self._path_sig = sig

        use_dynamic_ld = bool(self._ctrl("use_dynamic_lookahead", True))
        if use_dynamic_ld:
            ld_min = float(self._ctrl("lookahead_min_m", 0.25))
            ld_max = float(self._ctrl("lookahead_max_m", 0.80))
            ld_k_v = float(self._ctrl("lookahead_k_v", 0.006))
            Ld = clamp(ld_min + ld_k_v * v_prev_cmps, ld_min, ld_max)
        else:
            Ld = float(self._ctrl("lookahead_m", 0.50))
        Ld = max(0.15, float(Ld))

        i0_raw, _ = self._closest_index(path_xy, x, y)
        i0 = max(i0_raw, int(getattr(self, "_i0_last", 0)))
        self._i0_last = i0

        _, (tx, ty) = self._lookahead_point(path_xy, i0, x, y, Ld)

        target_ang = math.atan2(ty - y, tx - x)
        alpha_raw = wrap_pi(target_ang - th_fwd)

        tau = float(self._ctrl("alpha_lpf_tau_s", 0.25))
        a = dt_ctrl / (tau + dt_ctrl)
        self._alpha_f = (1.0 - a) * getattr(self, "_alpha_f", alpha_raw) + a * alpha_raw
        alpha = float(self._alpha_f)

        kappa_gain = float(self._ctrl("kappa_gain", 0.7))
        kappa = kappa_gain * (2.0 * math.sin(alpha)) / max(Ld, 1e-3)

        hx = math.cos(th_fwd)
        hy = math.sin(th_fwd)
        dot_fwd = hx * (tx - x) + hy * (ty - y)

        a0 = float(self._ctrl("align_a0", 0.55))
        a1 = float(self._ctrl("align_a1", 0.99))
        aa = abs(alpha)
        t = (aa - a0) / max(1e-6, (a1 - a0))
        t = clamp(t, 0.0, 1.0)
        align_w = t * t * (3.0 - 2.0 * t)

        k_align = float(self._ctrl("k_align", 0.7))
        w_align = k_align * alpha

        vkp = float(self._ctrl("compute_vkp", 0.20))
        v_cmps_base = min(vkp * dist_goal * 100.0, max_v_cmps)

        k_v_curv = float(self._ctrl("k_v_curv", 0.10))
        v_cmps_curv = v_cmps_base / (1.0 + k_v_curv * abs(kappa))
        alpha_stop = float(self._ctrl("alpha_stop", 1.25))
        alpha_gate_p = float(self._ctrl("alpha_gate_p", 2.0))
        v_gate_floor = float(self._ctrl("v_gate_floor", 0.08))

        gate = 1.0 - (abs(alpha) / max(alpha_stop, 1e-3)) ** alpha_gate_p
        gate = clamp(gate, 0.0, 1.0)
        gate = v_gate_floor + (1.0 - v_gate_floor) * gate
        v_cmps_gate = v_cmps_curv * gate

        if Q_OK > Q_BAD:
            q_scale = (q_last - Q_BAD) / (Q_OK - Q_BAD)
        else:
            q_scale = 1.0
        q_scale = clamp(q_scale, 0.0, 1.0)

        q_floor = float(self._ctrl("q_floor", 0.25))
        v_cmps_q = v_cmps_gate * (q_floor + (1.0 - q_floor) * q_scale)

        v_min_cmps = float(self.cfg.car.min_speed_cmps)
        allow_creep = bool(self._ctrl("allow_creep", True))
        creep_cmps = float(self._ctrl("creep_cmps", max(0.0, 0.6 * v_min_cmps)))

        if (abs(alpha) > float(self._ctrl("alpha_freeze_v", 1.15))) or (dot_fwd < 0.0):
            v_cmps = creep_cmps if allow_creep else 0.0
        else:
            if gate < 0.05:
                v_cmps = 0.0
            else:
                v_cmps = clamp(v_cmps_q, v_min_cmps, max_v_cmps)

        w_pp = (v_cmps / 100.0) * kappa
        w_cmd = (1.0 - align_w) * w_pp + align_w * w_align
        w_cont = clamp(w_cmd, -float(self.cfg.car.max_radratio_rps), +float(self.cfg.car.max_radratio_rps))

        w_cont = w_cmd 

        if bool(self._ctrl("w_pulse_enable", True)):
            w_final, pwm_info = self._apply_w_pulse(w_cont, now)
            navinfo.update(pwm_info)
        else:
            w_final = w_cont

        v_cmps_final = v_cmps 

        # v_cmps_final, w_final = self._apply_sonar_safety(
            # v_cmps_final=v_cmps_final,
            # w_rps_final=w_final,
            # sonar_m=sonar_m,
            # navinfo=navinfo,
        # )

        debug = bool(self._nav("debug_print_cmd", False))
        if debug:
            print(
                "RPP",
                "alpha=", round(alpha, 3),
                "v=", round(v_cmps_final, 2),
                "w=", round(w_final, 3),
                "q=", round(q_last, 2),
                "unk=", round(frac_unk, 2),
                "occ=", round(frac_occ, 2),
            )

        return float(v_cmps_final), float(w_final), False, navinfo
    # ============================================================
    # launch_point (ALIGN -> DRIVE) usando os MESMOS controles
    # ============================================================
    def launch_point(
        self,
        pose: Tuple[float, float, float],
        dist: float,
        yawtarget: float,
        sonar_m: float,
    ) -> Tuple[float, float, bool, Dict[str, Any]]:

        x, y, th = float(pose[0]), float(pose[1]), float(pose[2])
        now = time.time()
        dt_ctrl = max(1e-3, now - getattr(self, "_last_launch_t", now))
        dt_cap = float(self._ctrl("dt_ctrl_cap_s", 0.20))
        dt_ctrl = min(dt_ctrl, dt_cap)
        self._last_launch_t = now

        navinfo: Dict[str, Any] = {
            "state": getattr(self, "_lp_state", "LP_ALIGN"),
            "turn_only": False,
            "reject_reason": "",
            "need_recovery": False,
            "goal": None,
            "yaw_err_rad": None,
            "dist_rem_m": None,
        }

        cmd_sig = (round(float(dist), 3), round(float(yawtarget), 3))
        if getattr(self, "_lp_cmd_sig", None) != cmd_sig:
            self._lp_cmd_sig = cmd_sig
            self._lp_state = "LP_ALIGN"
            self._w_prev = 0.0
            self._v_prev_cmps = 0.0
            self._lp_start_time = now
            self.done_launch = 0


            yaw_target = float(yawtarget)   # rad absoluto
            gx = x + float(dist) * math.cos(yaw_target)
            gy = y + float(dist) * math.sin(yaw_target)

            self._lp_yaw_target = float(yaw_target)
            self._lp_goal = (float(gx), float(gy))

        timeout_s = float(self._ctrl("launch_timeout_s", 8.0))
        if (now - float(getattr(self, "_lp_start_time", now))) > timeout_s:
            self._lp_state = "LP_ALIGN"
            self._w_prev = 0.0
            self._v_prev_cmps = 0.0
            self._lp_cmd_sig = None
            self.done_launch = 0

            navinfo["reject_reason"] = "launch_timeout"
            navinfo["need_recovery"] = True
            return 0.0, 0.0, True, navinfo

        yaw_target = float(self._lp_yaw_target)
        gx, gy = self._lp_goal
        navinfo["goal"] = (gx, gy)

        yaw_err = wrap_pi(yaw_target - th)

        dx = gx - x
        dy = gy - y
        ux = math.cos(yaw_target)
        uy = math.sin(yaw_target)
        dist_rem = dx * ux + dy * uy

        navinfo["yaw_err_rad"] = float(yaw_err)
        navinfo["dist_rem_m"] = float(dist_rem)

        yaw_tol = math.radians(float(self._ctrl("yaw_tol_deg", 5.0)))
        goal_tol_m = float(self._ctrl("goal_tol_m", 0.15))

        okdone = (abs(dist_rem) <= goal_tol_m) and (abs(yaw_err) <= yaw_tol)
        if okdone:
            self.done_launch += 1
        else:
            self.done_launch = 0

        if self.done_launch > 5:
            self._lp_state = "LP_ALIGN"
            self._w_prev = 0.0
            self._v_prev_cmps = 0.0
            self._lp_cmd_sig = None
            self.done_launch = 0
            return 0.0, 0.0, True, navinfo
        elif self.done_launch > 0:
            self._w_prev = 0.0
            self._v_prev_cmps = 0.0
            return 0.0, 0.0, False, navinfo

        if self._lp_state == "LP_ALIGN":

            if abs(yaw_err) <= yaw_tol:
                self._lp_state = "LP_DRIVE"
            else:
                v_cmd = 0
                w_cont = self._yaw_w_cmd(yaw_err)
                if bool(self._ctrl("w_pulse_enable", True)):
                    w_final, pwm_info = self._apply_w_pulse(w_cont, now)
                    navinfo.update(pwm_info)
                else:
                    w_final = w_cont

                navinfo["turn_only"] = True
                navinfo["state"] = self._lp_state
                return float(v_cmd), float(w_final), False, navinfo

        k_v = float(self._ctrl("k_v_dist_cmps_per_m", 50.0))
        max_v_cmps = float(self.cfg.car.max_speed_cmps)

        v_cmd = clamp(k_v * dist_rem, -max_v_cmps, +max_v_cmps)

        w_cmd = self._yaw_w_cmd(yaw_err)
        w_cont = w_cmd

        if bool(self._ctrl("w_pulse_enable", True)):
            w_final, pwm_info = self._apply_w_pulse(w_cont, now)
            navinfo.update(pwm_info)
        else:
            w_final = w_cont

        v_final = v_cmd 

        # segurança sonar só quando indo para frente
        if v_final > 0.0:
            v_final, w_final = self._apply_sonar_safety(
                v_cmps_final=v_final,
                w_rps_final=w_final,
                sonar_m=sonar_m,
                navinfo=navinfo,
            )
        navinfo["state"] = self._lp_state
        return float(v_final), float(w_final), False, navinfo
 
    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new


class DockChargeV4:
    """
    Fluxo:
      1) ALIGN_POSE
         - alinha o robô no yaw gravado da dock (at_dock_pose[2])
         - se enxergar tag, vai direto para ALIGN_TAG
         - senão vai para SEARCH_TAG

      2) SEARCH_TAG
         - varre yaw com pausas para localizar a tag
         - ao localizar tag, recalcula pose corrigida e vai para ALIGN_TAG

      3) ALIGN_TAG
         - fase LAT: corrige lateral em Y
         - fase YAW: corrige heading em W
         - fase CONFIRM: exige N ciclos alinhados
         - fase APPROACH: aproxima em X até dock_pre_dist_m

         se perder a tag por mais de tag_lost_timeout_s:
           volta para ALIGN_POSE

      4) REVERSE_STEP
         - entra de ré em X negativo
         - mantém yaw = tag_pose_corr[2]
         - a cada reverse_step_m volta para ALIGN_TAG

      5) FINAL_REVERSE
         - quando distância da tag <= dock_in_dist_m
         - continua de ré lentamente mantendo yaw
         - termina quando bat_status == "charging"

    update(...) retorna:
        vx_cmps, vy_cmps, w_rps, done, info

    Convenção:
      - X = frente/trás
      - Y = lateral
      - W = rotação
    """

    ST_IDLE = "IDLE"
    ST_ALIGN_POSE = "ALIGN_POSE"
    ST_SEARCH_TAG = "SEARCH_TAG"
    ST_ALIGN_TAG = "ALIGN_TAG"
    ST_REVERSE_STEP = "REVERSE_STEP"
    ST_FINAL_REVERSE = "FINAL_REVERSE"
    ST_CHARGING = "CHARGING"
    ST_FAIL = "FAIL"

    ALIGN_LAT = "LAT"
    ALIGN_YAW = "YAW"
    ALIGN_CONFIRM = "CONFIRM"
    ALIGN_APPROACH = "APPROACH"

    def __init__(self, navigator, tf):
        self.nav = navigator
        self.tf = tf
        self.cfg = cfg
        calconfig.subscribe(self)

        self.state = self.ST_IDLE
        self.align_phase = self.ALIGN_LAT
        self._t_enter = time.time()

        self.look_at_dock_pose: Optional[Tuple[float, float, float]] = None
        self.at_dock_pose: Optional[Tuple[float, float, float]] = None

        self._last_tag: Optional[Dict[str, Any]] = None
        self._last_tag_seen_t = 0.0
        self._align_confirm_count = 0

        self._search_angles_rad = []
        self._search_idx = 0
        self._search_wait_until = 0.0

        self._reverse_start_pose: Optional[Tuple[float, float, float]] = None
        self.tag_pose_corr: Optional[Tuple[float, float, float]] = None

        self.dbg: Dict[str, Any] = {}

    # --------------------------------------------------
    # cfg helpers
    # --------------------------------------------------
    def _dock(self, name: str, default):
        slam2 = getattr(self.cfg, "SLAM2", None)
        if slam2 is None:
            return default
        ctrl = getattr(slam2, "Control", None)
        if ctrl is None:
            return default
        dock = getattr(ctrl, "Dock", None)
        if dock is None:
            return default
        return getattr(dock, name, default)

    def _ctrl(self, name: str, default):
        slam2 = getattr(self.cfg, "SLAM2", None)
        if slam2 is None:
            return default
        ctrl = getattr(slam2, "Control", None)
        if ctrl is None:
            return default
        return getattr(ctrl, name, default)

    # --------------------------------------------------
    # utils
    # --------------------------------------------------
    def _enter(self, st: str):
        self.state = st
        self._t_enter = time.time()
        self.dbg = {"enter": st}

    @staticmethod
    def _wrap_pi(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    @staticmethod
    def _deg2rad(v: float) -> float:
        return v * math.pi / 180.0

    @staticmethod
    def _clamp(v: float, vmin: float, vmax: float) -> float:
        return max(vmin, min(vmax, v))

    @staticmethod
    def _dist_xy(p0: Tuple[float, float, float], p1: Tuple[float, float, float]) -> float:
        return math.hypot(p1[0] - p0[0], p1[1] - p0[1])

    # --------------------------------------------------
    # lifecycle
    # --------------------------------------------------
    def start(self, pose, at_dock_pose, look_at_dock_pose):
        self.look_at_dock_pose = tuple(look_at_dock_pose)
        self.at_dock_pose = tuple(at_dock_pose)

        self._last_tag = None
        self._last_tag_seen_t = 0.0
        self._align_confirm_count = 0

        self._search_idx = 0
        self._search_wait_until = 0.0
        self._reverse_start_pose = None

        self.align_phase = self.ALIGN_LAT
        self.tag_pose_corr = (
            self.look_at_dock_pose[0],
            self.look_at_dock_pose[1],
            self.at_dock_pose[2],
        )

        self._enter(self.ST_ALIGN_POSE)

    def stop(self):
        self._enter(self.ST_IDLE)
        
    # -------------------------------------------------------------
    ## Searching help functions
    #-----------------------------------------------------
    def _build_search_lateral_offsets(self):
        """
        Offsets laterais em relação ao ponto inicial do search.
        Exemplo desejado:
          0 cm, +10 cm, +20 cm, -20 cm, +20 cm
        """
        step = float(self._dock("search_lat_step_m", 0.10))
        span = float(self._dock("search_lat_span_m", 0.20))

        # para o padrão que você pediu
        self._search_lat_offsets_m = [0.0, step, 2.0 * step, -span, span]
        print("self._search_lat_offsets_m",self._search_lat_offsets_m)
        self._search_idx = 0
        
    def _start_search_lateral(self, pose):
        self._search_start_pose = (float(pose[0]), float(pose[1]), float(pose[2]))
        self._build_search_lateral_offsets()
        self._search_wait_until = 0.0
        self._search_pulse_until = 0.0
        self._search_pulse_vy = 0.0        

    def _search_target_from_offset(self, lat_offset_m: float):

        x0, y0, _ = self._search_start_pose
        yaw_ref = float(self.at_dock_pose[2])

        lx = -math.sin(yaw_ref)
        ly =  math.cos(yaw_ref)

        gx = x0 + lx * lat_offset_m
        gy = y0 + ly * lat_offset_m
        return gx, gy, yaw_ref      
          
    def _enter_search_tag(self, pose):
        self._search_start_pose = (float(pose[0]), float(pose[1]), float(pose[2]))
        self._search_wait_until = 0.0
        self._search_pulse_until = 0.0
        self._search_pulse_vy = 0.0
        self._search_hold_until = 0.0
        self._build_search_lateral_offsets()    
    # --------------------------------------------------
    # tag validation / memory
    # --------------------------------------------------
    def _tag_valid(self, result: Optional[Dict[str, Any]]) -> bool:
        if not result:
            return False
        if not result.get("detected", False):
            return False

        area = float(result.get("area_px2", 0.0) or 0.0)
        min_area = float(self._dock("tag_min_area_px2", 200.0))
        if area < min_area:
            return False

        return True

    def _update_tag_memory(self, tag_result: Optional[Dict[str, Any]], back_cam_enab: bool):
        now = time.time()
        if back_cam_enab and self._tag_valid(tag_result):
            self._last_tag = dict(tag_result)
            self._last_tag_seen_t = now
            return True
        return False

    def _tag_recent(self) -> bool:
        timeout = float(self._dock("tag_lost_timeout_s", 2.0))
        return (time.time() - self._last_tag_seen_t) <= timeout

    # --------------------------------------------------
    # corrected pose
    # --------------------------------------------------
    def _compute_tag_pose_corr(
        self,
        pose: Tuple[float, float, float],
        look_at_dock_pose: Tuple[float, float, float],
        at_dock_pose: Tuple[float, float, float],
        tag_result: Dict[str, Any],
    ) -> Tuple[float, float, float]:
        """
        Corrige x, y e yaw do carro com base na tag.

        Convenção:
          - distance_m é longitudinal frente/trás do robô
          - lateral_error_m é lateral do robô
          - ambos vêm no frame do body/câmera
          - convertemos para world via body_to_world()
        """
        x, y, th = pose

        tag_lateral_sign = float(self._dock("tag_lateral_sign", -1.0))
        yaw_sign = float(self._dock("yaw_sign", 1.0))
        final_align_dist_m = float(self._dock("final_align_dist_m", 0.30))
        camera_forward_m = float(self._dock("camera_forward_m", 0.0))
        camera_lateral_m = float(self._dock("camera_lateral_m", 0.0))

        yaw_error_rad = yaw_sign * float(tag_result.get("yaw_error_rad", 0.0))
        lateral_error_m = tag_lateral_sign * float(tag_result.get("lateral_error_m", 0.0))
        distance_m = float(tag_result.get("distance_m", 0.0))

        # erro longitudinal e lateral no frame BODY
        err_long_body = (distance_m - final_align_dist_m) + camera_forward_m
        err_lat_body = lateral_error_m + camera_lateral_m

        dx_world, dy_world = self.tf.body_to_world(
            err_long_body,
            err_lat_body,
            (0.0, 0.0, th),
        )

        x_meas = x - dx_world
        y_meas = y - dy_world
        th_meas = self._wrap_pi(th - yaw_error_rad)

        if self.tag_pose_corr is None:
            x_corr, y_corr, th_corr = x_meas, y_meas, th_meas
        else:
            px, py, pth = self.tag_pose_corr
            alpha = 0.25
            x_corr = (1.0 - alpha) * px + alpha * x_meas
            y_corr = (1.0 - alpha) * py + alpha * y_meas
            th_corr = self._wrap_pi((1.0 - alpha) * pth + alpha * th_meas)

        # ancora parcialmente no yaw salvo da dock para evitar drift
        th_corr = self._wrap_pi(0.7 * th_corr + 0.3 * at_dock_pose[2])

        return (x_corr, y_corr, th_corr)

    # --------------------------------------------------
    # align metrics
    # --------------------------------------------------
    def _align_metrics(self, tag_result: Dict[str, Any]) -> Dict[str, float]:
        tag_lateral_sign = float(self._dock("tag_lateral_sign", -1.0))
        yaw_sign = float(self._dock("yaw_sign", 1.0))

        lateral_error_m = tag_lateral_sign * float(tag_result.get("lateral_error_m", 0.0))
        yaw_error_rad = yaw_sign * float(tag_result.get("yaw_error_rad", 0.0))
        distance_m = float(tag_result.get("distance_m", 999.0))
        final_align_dist_m = float(self._dock("final_align_dist_m", 0.30))

        return {
            "lat": lateral_error_m,
            "yaw": yaw_error_rad,
            "dist": distance_m,
            "dist_err_final": distance_m - final_align_dist_m,
        }

    # --------------------------------------------------
    # yaw helper
    # --------------------------------------------------
    def _yaw_cmd_to_target(self, pose, yawtarget, sonar_m):
        """
        Usa launch_point só para GIRAR.
        Ignora qualquer velocidade linear retornada por launch_point.
        """
        v, w, done_lp, nav = self.nav.launch_point(
            pose=pose,
            dist=0.0,
            yawtarget=yawtarget,
            sonar_m=sonar_m,
        )
        return 0.0, 0.0, float(w), done_lp, {"nav": nav, "yawtarget": yawtarget}

    # --------------------------------------------------
    # fine align command
    # --------------------------------------------------
    def _compute_align_command(
        self,
        pose: Tuple[float, float, float],
        tag_result: Dict[str, Any],
        sonar_m: float = None,
    ) -> Tuple[float, float, float, bool, Dict[str, Any]]:
        """
        Retorna:
            vx_cmps, vy_cmps, w_rps, ready_reverse, dbg

        Convenção:
          - X = frente/trás
          - Y = lateral

        Estratégia:
          - nunca mistura correção lateral e yaw no mesmo ciclo
          - ALIGN_LAT: corrige só vy
          - ALIGN_YAW: corrige só yaw via launch_point
          - ALIGN_CONFIRM: confirma estabilidade
        """
        import time

        m = self._align_metrics(tag_result)

        lat_err = float(m.get("lat", 0.0))
        yaw_err = float(m.get("yaw", 0.0))

        lat_tol = float(self._dock("align_lat_tol_m", 0.04))
        yaw_tol = self._deg2rad(float(self._dock("align_yaw_tol_deg", 4.0)))
        confirm_need = int(self._dock("align_confirm_cycles", 6))

        align_k_lat = float(self._dock("align_k_lat", 35.0))
        align_max_lat_cmps = float(self._dock("align_max_lat_cmps", 20.0))
        align_min_lat_cmps = float(self._dock("align_min_lat_cmps", 9))

        # pulso lateral
        lat_pulse_zone_m = float(self._dock("align_lat_pulse_zone_m", 0.50))
        lat_pulse_min_s = float(self._dock("align_lat_pulse_min_s", 0.3))
        lat_pulse_max_s = float(self._dock("align_lat_pulse_max_s", 0.60))
        lat_pulse_gain_s_per_m = float(self._dock("align_lat_pulse_gain_s_per_m", 10.0))
        lat_hold_after_pulse_s = float(self._dock("align_lat_hold_after_pulse_s", 0.50))

        # pid lateral fino
        lat_pid_zone_m = float(self._dock("align_lat_pid_zone_m", 0.08))
        lat_pid_kp = float(self._dock("align_lat_pid_kp", 55.0))
        lat_pid_ki = float(self._dock("align_lat_pid_ki", 0.0))
        lat_pid_kd = float(self._dock("align_lat_pid_kd", 8.0))
        lat_pid_i_limit = float(self._dock("align_lat_pid_i_limit", 0.10))

        # launch
        align_launch_v_max_cmps = float(self._dock("align_launch_v_max_cmps", 10.0))
        align_launch_w_max_rps = float(self._dock("align_launch_w_max_rps", 0.70))
        align_yaw_step_max_deg = float(self._dock("align_yaw_step_max_deg", 10.0))
        yaw_step_max = self._deg2rad(align_yaw_step_max_deg)

        lat_reenter_mul = float(self._dock("align_lat_reenter_mul", 1.15))
        yaw_reenter_mul = float(self._dock("align_yaw_reenter_mul", 1.15))

        now = time.time()

        # lazy init
        if not hasattr(self, "_align_confirm_count"):
            self._align_confirm_count = 0
        if not hasattr(self, "_align_lat_i"):
            self._align_lat_i = 0.0
        if not hasattr(self, "_align_lat_prev_err"):
            self._align_lat_prev_err = 0.0
        if not hasattr(self, "_align_lat_prev_t"):
            self._align_lat_prev_t = None
        if not hasattr(self, "_align_lat_pulse_until"):
            self._align_lat_pulse_until = 0.0
        if not hasattr(self, "_align_lat_pulse_cmd"):
            self._align_lat_pulse_cmd = 0.0
        if not hasattr(self, "_align_hold_until"):
            self._align_hold_until = 0.0

        def _reset_lat_pid():
            self._align_lat_i = 0.0
            self._align_lat_prev_err = 0.0
            self._align_lat_prev_t = now

        def _start_lat_pulse(err_m: float):
            raw_cmd = -align_k_lat * err_m
            pulse_cmd = self._clamp(raw_cmd, -align_max_lat_cmps, align_max_lat_cmps)

            if abs(pulse_cmd) < align_min_lat_cmps:
                pulse_cmd = align_min_lat_cmps if pulse_cmd >= 0.0 else -align_min_lat_cmps

            dur = self._clamp(
                abs(err_m) * lat_pulse_gain_s_per_m,
                lat_pulse_min_s,
                lat_pulse_max_s,
            )
            self._align_lat_pulse_cmd = pulse_cmd
            self._align_lat_pulse_until = now + dur
            self._align_hold_until = self._align_lat_pulse_until + lat_hold_after_pulse_s

        def _lat_pid_step(err_m: float) -> float:
            prev_t = self._align_lat_prev_t
            if prev_t is None:
                dt = 0.05
            else:
                dt = max(1e-3, min(0.20, now - prev_t))

            self._align_lat_prev_t = now

            self._align_lat_i += err_m * dt
            self._align_lat_i = self._clamp(
                self._align_lat_i,
                -lat_pid_i_limit,
                lat_pid_i_limit,
            )

            d_err = (err_m - self._align_lat_prev_err) / dt
            self._align_lat_prev_err = err_m

            u = (
                -lat_pid_kp * err_m
                -lat_pid_ki * self._align_lat_i
                -lat_pid_kd * d_err
            )
            u = self._clamp(u, -align_max_lat_cmps, align_max_lat_cmps)

            if abs(err_m) > lat_tol and abs(u) < align_min_lat_cmps:
                u = align_min_lat_cmps if u >= 0.0 else -align_min_lat_cmps

            return u

        dbg = {
            "phase": self.align_phase,
            "metrics": m,
            "lat_err": lat_err,
            "yaw_err": yaw_err,
        }

        vx = 0.0
        vy = 0.0
        w = 0.0
        ready_reverse = False

        # =========================================================
        # 1) ALIGN LAT -> só lateral
        # =========================================================
        if self.align_phase == self.ALIGN_LAT:

            if abs(lat_err) <= lat_tol:
                _reset_lat_pid()
                self.align_phase = self.ALIGN_YAW
                dbg["phase"] = self.align_phase
                return 0.0, 0.0, 0.0, False, dbg

            # pulso ativo
            if now < self._align_lat_pulse_until:
                vy = self._align_lat_pulse_cmd
                dbg.update({
                    "phase": "ALIGN_LAT_PULSE",
                    "vy_cmd": vy,
                })
                return 0.0, vy, 0.0, False, dbg
            # hold após pulso
            if now < self._align_hold_until:
                dbg.update({
                    "phase": "ALIGN_LAT_HOLD",
                    "vy_cmd": 0.0,
                })
                return 0.0, 0.0, 0.0, False, dbg

            # erro grande -> pulso
            if abs(lat_err) >= lat_pulse_zone_m:
                _start_lat_pulse(lat_err)
                vy = self._align_lat_pulse_cmd
                dbg.update({
                    "phase": "ALIGN_LAT_PULSE_START",
                    "vy_cmd": vy,
                })
                return 0.0, vy, 0.0, False, dbg

            # erro menor -> PID fino
            if abs(lat_err) <= lat_pid_zone_m:
                vy = _lat_pid_step(lat_err)
                dbg.update({
                    "phase": "ALIGN_LAT_PID",
                    "vy_cmd": vy,
                    "lat_i": self._align_lat_i,
                })
                return 0.0, vy, 0.0, False, dbg

            # intermediário -> pulso curto
            _start_lat_pulse(lat_err)
            vy = self._align_lat_pulse_cmd
            dbg.update({
                "phase": "ALIGN_LAT_PULSE_MID",
                "vy_cmd": vy,
            })
            return 0.0, vy, 0.0, False, dbg

        # =========================================================
        # 2) ALIGN YAW -> só yaw via launch
        # =========================================================
        if self.align_phase == self.ALIGN_YAW:

            if abs(yaw_err) <= yaw_tol:
                self.align_phase = self.ALIGN_CONFIRM
                self._align_confirm_count = 0
                dbg["phase"] = self.align_phase
                return 0.0, 0.0, 0.0, False, dbg

            yaw_step = self._clamp(yaw_err, -yaw_step_max, yaw_step_max)
            yawtarget = self._wrap_pi(pose[2] + yaw_step)

            v_lp, w_lp, done_lp, nav = self.nav.launch_point(
                pose=pose,
                dist=0.0,
                yawtarget=yawtarget,
                sonar_m=sonar_m,
            )

            vx = self._clamp(v_lp, -align_launch_v_max_cmps, align_launch_v_max_cmps)
            w = self._clamp(w_lp, -align_launch_w_max_rps, align_launch_w_max_rps)

            dbg.update({
                "phase": "ALIGN_YAW",
                "yawtarget": yawtarget,
                "yaw_step": yaw_step,
                "launch_done": done_lp,
                "launch_nav": nav,
                "vx_cmd": vx,
                "w_cmd": w,
            })
            return vx, 0.0, w, False, dbg

        # =========================================================
        # 3) ALIGN CONFIRM
        # =========================================================
        if self.align_phase == self.ALIGN_CONFIRM:

            if abs(lat_err) > (lat_tol * lat_reenter_mul):
                self.align_phase = self.ALIGN_LAT
                self._align_confirm_count = 0
                _reset_lat_pid()
                dbg["phase"] = "REENTER_ALIGN_LAT"
                return 0.0, 0.0, 0.0, False, dbg

            if abs(yaw_err) > (yaw_tol * yaw_reenter_mul):
                self.align_phase = self.ALIGN_YAW
                self._align_confirm_count = 0
                dbg["phase"] = "REENTER_ALIGN_YAW"
                return 0.0, 0.0, 0.0, False, dbg

            self._align_confirm_count += 1

            if self._align_confirm_count >= confirm_need:
                ready_reverse = True
                dbg.update({
                    "phase": "READY_REVERSE",
                    "confirm_count": self._align_confirm_count,
                })
                return 0.0, 0.0, 0.0, True, dbg

            dbg.update({
                "phase": "ALIGN_CONFIRM",
                "confirm_count": self._align_confirm_count,
            })
            return 0.0, 0.0, 0.0, False, dbg

        return 0.0, 0.0, 0.0, False, dbg
  
    # --------------------------------------------------
    # main update
    # --------------------------------------------------
    def update(
        self,
        pose: Tuple[float, float, float],
        sonar_m: float,
        tag_result: Optional[Dict[str, Any]],
        look_at_dock_pose: Tuple[float, float, float],
        at_dock_pose: Tuple[float, float, float],
        bat_status: str,
        bumper_rear: bool = False,
        back_cam_enab: bool = False,
    ) -> Tuple[float, float, float, bool, Dict[str, Any]]:

        now = time.time()
        dt_state = now - self._t_enter

        self.look_at_dock_pose = tuple(look_at_dock_pose)
        self.at_dock_pose = tuple(at_dock_pose)

        info: Dict[str, Any] = {
            "state": self.state,
            "pose": pose,
            "align_phase": self.align_phase,
            "tag_pose_corr": self.tag_pose_corr,
        }

        # sucesso real
        if bat_status == "charging":
            self._enter(self.ST_CHARGING)
            return 0.0, 0.0, 0.0, True, {
                "state": self.ST_CHARGING,
                "reason": "charging_detected",
            }

        # opcional: não mata por bumper traseiro no final da dock
        if bumper_rear and self.state not in (self.ST_FINAL_REVERSE, self.ST_CHARGING):
            self._enter(self.ST_FAIL)
            return 0.0, 0.0, 0.0, True, {
                "state": self.ST_FAIL,
                "reason": "rear_bumper",
            }

        if self.state in (self.ST_IDLE, self.ST_CHARGING, self.ST_FAIL):
            return 0.0, 0.0, 0.0, True, {"state": self.state}

        tag_ok = self._update_tag_memory(tag_result, back_cam_enab)

        # toda vez que localizar a tag, recalcula pose corrigida
        if tag_ok and self._last_tag is not None:
            self.tag_pose_corr = self._compute_tag_pose_corr(
                pose=pose,
                look_at_dock_pose=self.look_at_dock_pose,
                at_dock_pose=self.at_dock_pose,
                tag_result=self._last_tag,
            )
            info["tag_ok"] = True
            m = self._align_metrics(self._last_tag)
            dock_in_dist_m = float(self._dock("dock_in_dist_m", 0.20))
            if m["dist"] <= dock_in_dist_m and self.state != self.ST_FINAL_REVERSE:
                self._enter(self.ST_FINAL_REVERSE)
                return 0.0, 0.0, 0.0, False, {"state": self.ST_FINAL_REVERSE}
        else:
            info["tag_ok"] = False
        


        turn_timeout_s = float(self._dock("turn_timeout_s", 15.0))
        search_timeout_s = float(self._dock("search_timeout_s", 20.0))
        reverse_timeout_s = float(self._dock("reverse_timeout_s", 20.0))
        in_the_dock_timeout_s = float(self._dock("in_the_dock_timeout_s", 8.0))
        # --------------------------------------------------
        # 1) ALIGN_POSE
        # --------------------------------------------------
        if self.state == self.ST_ALIGN_POSE:
            yawtarget = float(self.at_dock_pose[2])

            vx, vy, w, done_turn, navinfo = self._yaw_cmd_to_target(
                pose=pose,
                yawtarget=yawtarget,
                sonar_m=sonar_m,
            )
            info.update(navinfo)
            now = time.time()
            if done_turn:
                if tag_ok:
                    self.align_phase = self.ALIGN_LAT
                    self._enter(self.ST_ALIGN_TAG)
                    return 0.0, 0.0, 0.0, False, {"state": self.ST_ALIGN_TAG}
                elif now - self._last_tag_seen_t > 1:
                    if self._last_tag is not None:
                        self._enter(self.ST_IDLE)
                        return 0.0, 0.0, 0.0, False, {"state": self.ST_IDLE}
                    else:
                        self._enter_search_tag(pose)
                        self._enter(self.ST_SEARCH_TAG)
                        return 0.0, 0.0, 0.0, False, {"state": self.ST_SEARCH_TAG}
                else:
                    return 0.0, 0.0, 0.0, False, {"state": "WAIT"}

            if dt_state > turn_timeout_s:
                self._search_idx = 0
                self._search_wait_until = 0.0
                self._enter(self.ST_FAIL)
                return 0.0, 0.0, 0.0, False, {
                    "state": self.ST_SEARCH_TAG,
                    "reason": "align_pose_timeout",
                }
            debug_logs = bool(self._dock("debug_logs", False))
            if debug_logs:
                print("state",self.state,done_turn,tag_ok,vx, vy, w,math.degrees(pose[2]),math.degrees(yawtarget))

            return vx, vy, w, False, info


        # --------------------------------------------------
        # 2) SEARCH_TAG
        # --------------------------------------------------
        # --------------------------------------------------
        if self.state == self.ST_SEARCH_TAG:
            if tag_ok:
                self.align_phase = self.ALIGN_LAT
                self._enter(self.ST_ALIGN_TAG)
                return 0.0, 0.0, 0.0, False, {"state": self.ST_ALIGN_TAG}

            if dt_state > search_timeout_s:
                self._enter(self.ST_FAIL)
                return 0.0, 0.0, 0.0, True, {
                    "state": self.ST_FAIL,
                    "reason": "search_timeout",
                }

            # inicialização lazy
            if not hasattr(self, "_search_start_pose") or self._search_start_pose is None:
                self._start_search_lateral(pose)

            if now < getattr(self, "_search_wait_until", 0.0):
                return 0.0, 0.0, 0.0, False, {
                    "state": self.ST_SEARCH_TAG,
                    "mode": "WAIT_RECOGNITION",
                    "search_idx": self._search_idx,
                    "search_offsets": getattr(self, "_search_lat_offsets_m", []),
                }

            if not getattr(self, "_search_lat_offsets_m", None):
                self._build_search_lateral_offsets()

            # se terminou a sequência, reinicia
            if self._search_idx >= len(self._search_lat_offsets_m):
                self._search_idx = 0

            lat_offset = self._search_lat_offsets_m[self._search_idx]

            gx, gy, yawtarget = self._search_target_from_offset(lat_offset)

            dx = gx - pose[0]
            dy = gy - pose[1]

            # erro no corpo usando yaw de referência do dock
            th = yawtarget
            ex_b = math.cos(th) * dx + math.sin(th) * dy
            ey_b = -math.sin(th) * dx + math.cos(th) * dy

            # ey_b = erro lateral em relação ao target da varredura
            search_goal_tol_m = float(self._dock("search_goal_tol_m", 0.03))
            search_pause_s = float(self._dock("search_pause_s", 0.80))

            # yaw fixo no dock
            yaw_tol = self._deg2rad(float(self._dock("search_yaw_tol_deg", 5.0)))
            yaw_err = self._wrap_pi(yawtarget - pose[2])

            search_max_w = float(self._dock("search_max_w_rps", 0.60))

            # primeiro segura yaw
            vx = 0.0
            vy = 0.0
            w = 0.0

            if abs(yaw_err) > yaw_tol:
                v_lp, w_lp, done_lp, navinfo = self.nav.launch_point(
                    pose=pose,
                    dist=0.0,
                    yawtarget=yawtarget,
                    sonar_m=sonar_m,
                )
                w = self._clamp(w_lp, -search_max_w, search_max_w)

                info.update(navinfo)
                info.update({
                    "state": self.ST_SEARCH_TAG,
                    "mode": "YAW_ONLY",
                    "search_idx": self._search_idx,
                    "search_lat_offset_m": lat_offset,
                    "search_target_xy": (gx, gy),
                    "yawtarget": yawtarget,
                    "yaw_err": yaw_err,
                    "ex_b": ex_b,
                    "ey_b": ey_b,
                })
                debug_logs = bool(self._dock("debug_logs", False))
                if debug_logs:
                    print("Search ajust yaw",w)
                return 0.0, 0.0, w, False, info
            # se já chegou no offset atual, pausa para reconhecer e avança
            if abs(ey_b) <= search_goal_tol_m:
                self._search_idx += 1
                self._search_wait_until = now + search_pause_s
                self._search_pulse_until = 0.0
                self._search_pulse_vy = 0.0

                info.update({
                    "state": self.ST_SEARCH_TAG,
                    "mode": "STEP_DONE_WAIT",
                    "search_idx": self._search_idx,
                    "search_lat_offset_m": lat_offset,
                    "search_target_xy": (gx, gy),
                    "yawtarget": yawtarget,
                    "yaw_err": yaw_err,
                    "ey_b": ey_b,
                })
                return 0.0, 0.0, 0.0, False, info

            # --------------------------------------------------
            # movimento lateral por pulso
            # --------------------------------------------------
            search_k_y = float(self._dock("search_k_y", 40.0))
            search_max_y_cmps = float(self._dock("search_max_y_cmps", 10.0))
            search_min_y_cmps = float(self._dock("search_min_y_cmps", 4.0))

            search_pulse_min_s = float(self._dock("search_pulse_min_s", 0.08))
            search_pulse_max_s = float(self._dock("search_pulse_max_s", 0.25))
            search_pulse_gain_s_per_m = float(self._dock("search_pulse_gain_s_per_m", 1.0))
            search_hold_after_pulse_s = float(self._dock("search_hold_after_pulse_s", 0.08))

            if not hasattr(self, "_search_pulse_until"):
                self._search_pulse_until = 0.0
            if not hasattr(self, "_search_pulse_vy"):
                self._search_pulse_vy = 0.0
            if not hasattr(self, "_search_hold_until"):
                self._search_hold_until = 0.0

            # pulso em andamento
            if now < self._search_pulse_until:
                vy = self._search_pulse_vy
                info.update({
                    "state": self.ST_SEARCH_TAG,
                    "mode": "LATERAL_PULSE",
                    "search_idx": self._search_idx,
                    "search_lat_offset_m": lat_offset,
                    "vy_cmd": vy,
                    "ey_b": ey_b,
                })
                debug_logs = bool(self._dock("debug_logs", False))
                if debug_logs:
                    print("Search pulse vy",vy)

                return 0.0, vy, 0.0, False, info

            # hold após pulso
            if now < getattr(self, "_search_hold_until", 0.0):
                info.update({
                    "state": self.ST_SEARCH_TAG,
                    "mode": "HOLD_AFTER_PULSE",
                    "search_idx": self._search_idx,
                    "search_lat_offset_m": lat_offset,
                    "ey_b": ey_b,
                })
                return 0.0, 0.0, 0.0, False, info

            # cria novo pulso
            raw_vy = self._clamp(-search_k_y * ey_b, -search_max_y_cmps, search_max_y_cmps)
            if abs(raw_vy) < search_min_y_cmps:
                raw_vy = search_min_y_cmps if raw_vy >= 0.0 else -search_min_y_cmps

            pulse_dt = self._clamp(
                abs(ey_b) * search_pulse_gain_s_per_m,
                search_pulse_min_s,
                search_pulse_max_s,
            )

            self._search_pulse_vy = raw_vy
            self._search_pulse_until = now + pulse_dt
            self._search_hold_until = self._search_pulse_until + search_hold_after_pulse_s
            debug_logs = bool(self._dock("debug_logs", False))
            if debug_logs:
                print("Search calc vy",raw_vy,pulse_dt, abs(ey_b) )

            info.update({
                "state": self.ST_SEARCH_TAG,
                "mode": "LATERAL_PULSE_START",
                "search_idx": self._search_idx,
                "search_lat_offset_m": lat_offset,
                "search_target_xy": (gx, gy),
                "yawtarget": yawtarget,
                "yaw_err": yaw_err,
                "ey_b": ey_b,
                "vy_cmd": raw_vy,
                "pulse_dt": pulse_dt,
            })
            return 0.0, raw_vy, 0.0, False, info
               
        # --------------------------------------------------
        # 3) ALIGN_TAG
        # --------------------------------------------------

        if self.state == self.ST_ALIGN_TAG:
            if  not tag_ok:
                self.align_phase = self.ALIGN_LAT
                self._enter(self.ST_ALIGN_POSE)
                return 0.0, 0.0, 0.0, False, {
                    "state": self.ST_ALIGN_POSE,
                    "reason": "tag_lost_more_than_timeout",
                }

            vx, vy, w, ready_reverse, dbg = self._compute_align_command(
                pose=pose,
                tag_result=self._last_tag,
                sonar_m=sonar_m,

            )
            info.update(dbg)
            m = self._align_metrics(self._last_tag)
            dock_in_dist_m = float(self._dock("dock_in_dist_m", 0.20))
            if ready_reverse or m["dist"] <= dock_in_dist_m:
                self._reverse_start_pose = pose
                self._enter(self.ST_REVERSE_STEP)
                return 0.0, 0.0, 0.0, False, {"state": self.ST_REVERSE_STEP}
            debug_logs = bool(self._dock("debug_logs", False))
            if debug_logs:
                print("state",self.state,tag_ok,ready_reverse,vx, vy, w)

            return vx, vy, w, False, info

        # --------------------------------------------------
        # 4) REVERSE_STEP
        # --------------------------------------------------
        if self.state == self.ST_REVERSE_STEP:
            if dt_state > reverse_timeout_s:
                self._enter(self.ST_FAIL)
                return 0.0, 0.0, 0.0, True, {
                    "state": self.ST_FAIL,
                    "reason": "reverse_timeout",
                }

            if self._last_tag is None or not self._tag_recent():
                self.align_phase = self.ALIGN_LAT
                self._enter(self.ST_ALIGN_POSE)
                return 0.0, 0.0, 0.0, False, {
                    "state": self.ST_ALIGN_POSE,
                    "reason": "tag_lost_during_reverse",
                }

            m = self._align_metrics(self._last_tag)
            dock_in_dist_m = float(self._dock("dock_in_dist_m", 0.20))
            if m["dist"] <= dock_in_dist_m:
                self._enter(self.ST_FINAL_REVERSE)
                return 0.0, 0.0, 0.0, False, {"state": self.ST_FINAL_REVERSE}

            reverse_step_m = float(self._dock("reverse_step_m", 0.10))
            reverse_speed_cmps = float(self._dock("reverse_speed_cmps", -8.0))
            reverse_k_yaw = float(self._dock("reverse_k_yaw", 1.0))
            reverse_max_w = float(self._dock("reverse_max_w", 0.50))

            yaw_ref = self.tag_pose_corr[2] if self.tag_pose_corr is not None else self.at_dock_pose[2]
            yaw_err = self._wrap_pi(yaw_ref - pose[2])
            w = self._clamp(reverse_k_yaw * yaw_err, -reverse_max_w, reverse_max_w)

            # ré é em X negativo
            vx = reverse_speed_cmps
            vy = 0.0

            moved = 0.0 if self._reverse_start_pose is None else self._dist_xy(self._reverse_start_pose, pose)

            info.update({
                "yaw_ref": yaw_ref,
                "yaw_err": yaw_err,
                "moved_m": moved,
                "tag_dist": m["dist"],
            })

            if moved >= reverse_step_m:
                self.align_phase = self.ALIGN_LAT
                self._enter(self.ST_ALIGN_TAG)
                return 0.0, 0.0, 0.0, False, {
                    "state": self.ST_ALIGN_TAG,
                    "reason": "reverse_step_complete",
                }

            return vx, vy, w, False, info

        # --------------------------------------------------
        # 5) FINAL_REVERSE
        # --------------------------------------------------
        if self.state == self.ST_FINAL_REVERSE:
            if dt_state > in_the_dock_timeout_s:
                self._enter(self.ST_FAIL)
                return 0.0, 0.0, 0.0, True, {
                    "state": self.ST_FAIL,
                    "reason": "final_reverse_timeout",
                }

            final_reverse_speed_cmps = float(self._dock("final_reverse_speed_cmps", -4.0))
            final_reverse_k_yaw = float(self._dock("final_reverse_k_yaw", 1.0))
            final_reverse_max_w = float(self._dock("final_reverse_max_w", 0.35))

            yaw_ref = self.tag_pose_corr[2] if self.tag_pose_corr is not None else self.at_dock_pose[2]
            yaw_err = self._wrap_pi(yaw_ref - pose[2])
            w = self._clamp(final_reverse_k_yaw * yaw_err, -final_reverse_max_w, final_reverse_max_w)

            # mantém correção viva se ainda vê tag
            if self._last_tag is not None and self._tag_recent():
                self.tag_pose_corr = self._compute_tag_pose_corr(
                    pose=pose,
                    look_at_dock_pose=self.look_at_dock_pose,
                    at_dock_pose=self.at_dock_pose,
                    tag_result=self._last_tag,
                )
            debug_logs = bool(self._dock("debug_logs", False))
            if debug_logs:
                print("reverse final",final_reverse_speed_cmps,w,dt_state)
            # ré final em X negativo
            return final_reverse_speed_cmps, 0.0, w, False, {
                "state": self.ST_FINAL_REVERSE,
                "yaw_ref": yaw_ref,
                "yaw_err": yaw_err,
            }

        return 0.0, 0.0, 0.0, False, {
            "state": self.state,
            "note": "fallback",
        }

    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new
