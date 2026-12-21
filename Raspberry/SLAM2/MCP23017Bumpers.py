#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import board
import busio
from dataclasses import dataclass
from adafruit_mcp230xx.mcp23017 import MCP23017
from digitalio import Direction, Pull
from enum import Enum, auto
import math

@dataclass
class BumperState:
    front_right: bool
    front_left: bool
    rear_center: bool

    @property
    def any_front(self) -> bool:
        return self.front_right or self.front_left

    @property
    def any(self) -> bool:
        return self.front_right or self.front_left or self.rear_center


class MCP23017Bumpers:
    """
    MCP23017 @ 0x20
    Frente direita  = A0 OR B0
    Frente esquerda = A1 OR B1
    Traseiro centro = A2 OR B2
    Pull-up interno | Switch fecha para GND
    """

    def __init__(
        self,
        i2c_addr: int = 0x20,
        debounce_ms: int = 30,
        poll_hz: float = 100.0,
    ):
        self.debounce_s = debounce_ms / 1000.0
        self.dt = 1.0 / poll_hz

        # I2C
        i2c = busio.I2C(board.SCL, board.SDA)
        self.mcp = MCP23017(i2c, address=i2c_addr)

        # --- GPIOs ---
        self.pins = {
            # Frente direita
            "fr_a": self._make_pin("A", 0),
            "fr_b": self._make_pin("B", 0),

            # Frente esquerda
            "fl_a": self._make_pin("A", 1),
            "fl_b": self._make_pin("B", 1),

            # Traseiro centro
            "r_a":  self._make_pin("A", 2),
            "r_b":  self._make_pin("B", 2),
        }

        # debounce
        now = time.monotonic()
        self._raw = self._read_raw()
        self._debounced = self._raw.copy()
        self._last_change = {k: now for k in self._raw}

    def _make_pin(self, bank: str, idx: int):
        mcp_idx = idx if bank == "A" else 8 + idx
        pin = self.mcp.get_pin(mcp_idx)
        pin.direction = Direction.INPUT
        pin.pull = Pull.UP
        return pin

    def _read_raw(self):
        return {k: bool(p.value) for k, p in self.pins.items()}

    def update(self) -> BumperState:
        now = time.monotonic()
        raw = self._read_raw()
        for k, v in raw.items():
            if v != self._raw[k]:
                self._raw[k] = v
                self._last_change[k] = now

            if (now - self._last_change[k]) >= self.debounce_s:
                self._debounced[k] = v

        # pressed = NOT value (pull-up)
        fr = (not self._debounced["fr_a"]) or (not self._debounced["fr_b"])
        fl = (not self._debounced["fl_a"]) or (not self._debounced["fl_b"])
        rc = (not self._debounced["r_a"])  or (not self._debounced["r_b"])

        return BumperState(
            front_right=fr,
            front_left=fl,
            rear_center=rc,
        )

import math
import time
from enum import Enum, auto


class BumpRecoverState(Enum):
    IDLE = auto()
    STOP = auto()
    BACKOFF = auto()
    SCAN_TURN = auto()
    RETURN_TO_BEST = auto()
    ESCAPE_FWD = auto()
    FORWARD = auto()
    TRAPPED_ALIGN = auto()
    TRAPPED_BACKOUT = auto()


class BumpRecovery:
    """
    Recovery pós-colisão, separado do sonar safety preventivo.

    Papel desta classe:
      - atuar SOMENTE quando houver acionamento de bumper
      - parar, recuar/avançar, procurar saída
      - usar sonar apenas como apoio para escolher e validar a fuga

    update() retorna:
      (active, speed_cmd_cmps, ang_rate_rps, reason)

    Convenção:
      speed_cmd > 0  = frente
      speed_cmd < 0  = ré
      ang_rate_rps   = yaw rate
    """

    def __init__(self):
        self.state = BumpRecoverState.IDLE
        self.t0 = 0.0
        self.reason = ""

        # -----------------------------
        # tempos
        # -----------------------------
        self.t_stop = 0.18
        self.t_back = 0.65
        self.t_fwd = 0.80
        self.trapped_back_time = 1.40

        # -----------------------------
        # velocidades
        # -----------------------------
        self.speed_back = -18.0
        self.speed_back_strong = -24.0
        self.speed_fwd = +16.0
        self.speed_fwd_fast = +22.0

        self.turn_rps = 0.50
        self.turn_rps_min = 0.16
        self.scan_turn_rps = 0.34
        self.trapped_align_rps = 0.52

        # -----------------------------
        # sonar de apoio
        # -----------------------------
        self.scan_timeout = 2.0
        self.scan_yaw_limit_deg = 60.0
        self.scan_sonar_min_valid = 0.05
        self.scan_sonar_max_valid = 2.50
        self.scan_sonar_ema_alpha = 0.25
        self.scan_improve_eps_m = 0.015
        self.scan_open_good_m = 0.24
        self.escape_sonar_good_m = 0.40
        self.escape_sonar_bad_m = 0.16

        # -----------------------------
        # trapped
        # -----------------------------
        self.trapped_yaw_tol_deg = 8.0
        self.bump_memory_window_s = 8.0
        self.bump_trapped_count = 3

        # -----------------------------
        # suavização
        # -----------------------------
        self.cmd_speed_slew_cmps2 = 110.0
        self.cmd_turn_slew_rps2 = 2.2

        # -----------------------------
        # internos
        # -----------------------------
        self._last_update_t = None
        self._cmd_speed = 0.0
        self._cmd_turn = 0.0

        self._last_free_yaw = None
        self._entry_yaw = None
        self._escape_yaw = None

        self._bump_events = []

        self._turn_sign = 0.0
        self._scan_sign = 0.0
        self._scan_yaw0 = None
        self._best_yaw = None
        self._best_sonar = -1.0
        self._sonar_f = None
        self._target_yaw = None
        self._scan_swap_done = False

    # --------------------------------------------------
    # helpers
    # --------------------------------------------------
    @staticmethod
    def _wrap_pi(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    @staticmethod
    def _clamp(x: float, lo: float, hi: float) -> float:
        return lo if x < lo else hi if x > hi else x

    def _slew(self, cur: float, target: float, rate_per_s: float, dt: float) -> float:
        if dt <= 0.0:
            return target
        step = rate_per_s * dt
        if target > cur:
            return min(cur + step, target)
        return max(cur - step, target)

    def _set_cmd(self, target_speed: float, target_turn: float, now: float):
        if self._last_update_t is None:
            dt = 0.02
        else:
            dt = max(0.001, min(0.10, now - self._last_update_t))

        self._cmd_speed = self._slew(
            self._cmd_speed, target_speed, self.cmd_speed_slew_cmps2, dt
        )
        self._cmd_turn = self._slew(
            self._cmd_turn, target_turn, self.cmd_turn_slew_rps2, dt
        )
        self._last_update_t = now
        return self._cmd_speed, self._cmd_turn

    def _transition(self, new_state: BumpRecoverState, now: float):
        self.state = new_state
        self.t0 = now

    def _filter_sonar(self, sonar_m):
        if sonar_m is None:
            return None
        try:
            d = float(sonar_m)
        except Exception:
            return None

        if not (self.scan_sonar_min_valid <= d <= self.scan_sonar_max_valid):
            return None

        if self._sonar_f is None:
            self._sonar_f = d
        else:
            a = self.scan_sonar_ema_alpha
            self._sonar_f = (1.0 - a) * self._sonar_f + a * d
        return self._sonar_f

    def _reset_scan(self):
        self._scan_yaw0 = None
        self._best_yaw = None
        self._best_sonar = -1.0
        self._target_yaw = None
        self._sonar_f = None
        self._scan_swap_done = False

    def _register_bump_event(self, bump_state, yaw_now):
        now = time.monotonic()

        if bump_state.front_right:
            reason = "front_right"
        elif bump_state.front_left:
            reason = "front_left"
        elif bump_state.rear_center:
            reason = "rear_center"
        else:
            return

        self._bump_events.append((now, reason, None if yaw_now is None else float(yaw_now)))
        tmin = now - self.bump_memory_window_s
        self._bump_events = [e for e in self._bump_events if e[0] >= tmin]

    def _is_probably_trapped(self):
        if len(self._bump_events) < self.bump_trapped_count:
            return False

        reasons = [r for _, r, _ in self._bump_events]
        has_left = any(r == "front_left" for r in reasons)
        has_right = any(r == "front_right" for r in reasons)

        if has_left and has_right:
            return True

        return len(self._bump_events) >= self.bump_trapped_count

    def _compute_turn_to_yaw(self, yaw_now: float, target_yaw: float,
                             kp: float, max_rps: float, min_rps: float = 0.0):
        yaw_err = self._wrap_pi(target_yaw - yaw_now)
        cmd = self._clamp(kp * yaw_err, -max_rps, max_rps)
        if abs(cmd) < min_rps and abs(yaw_err) > math.radians(2.0):
            cmd = math.copysign(min_rps, yaw_err)
        return cmd, yaw_err

    def _score_open_direction(self, sonar_f: float, yaw_rel: float):
        """
        Score da direção de fuga:
          - favorece distância maior
          - penaliza giro excessivo
        """
        if sonar_f is None:
            sonar_term = 0.0
        else:
            sonar_term = sonar_f

        yaw_penalty = 0.10 * abs(yaw_rel)
        return sonar_term - yaw_penalty

    def note_free_motion(self, bump_state, pose_yaw, v_cmd=0.0):
        if not bump_state.any and v_cmd > 0.0:
            self._last_free_yaw = float(pose_yaw)

    # --------------------------------------------------
    # trigger
    # --------------------------------------------------
    def trigger(self, bump_state, yaw_now=None):
        now = time.monotonic()
        self._register_bump_event(bump_state, yaw_now)

        if self._last_free_yaw is not None:
            self._entry_yaw = float(self._last_free_yaw)
            self._escape_yaw = self._wrap_pi(self._entry_yaw + math.pi)
        elif yaw_now is not None:
            self._entry_yaw = float(yaw_now)
            self._escape_yaw = self._wrap_pi(float(yaw_now) + math.pi)
        else:
            self._entry_yaw = None
            self._escape_yaw = None

        if bump_state.front_right:
            # obstáculo na frente direita -> tendência girar para esquerda
            self._turn_sign = +1.0
            self._scan_sign = +1.0
            self.reason = "front_right"
        elif bump_state.front_left:
            # obstáculo na frente esquerda -> tendência girar para direita
            self._turn_sign = -1.0
            self._scan_sign = -1.0
            self.reason = "front_left"
        elif bump_state.rear_center:
            self._turn_sign = 0.0
            self._scan_sign = 0.0
            self.reason = "rear_center"
        else:
            return

        self._reset_scan()
        if yaw_now is not None:
            self._scan_yaw0 = float(yaw_now)

        self._transition(BumpRecoverState.STOP, now)

    # --------------------------------------------------
    # update
    # --------------------------------------------------
    def update(self, bump_state, sonar_m=None, yaw_now=None):
        """
        Retorna:
          (active, speed_cmd, ang_rate_rps, reason)
        """
        now = time.monotonic()

        # IDLE só reage a bump real
        if self.state == BumpRecoverState.IDLE:
            if bump_state.any:
                self.trigger(bump_state, yaw_now=yaw_now)
            else:
                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (False, spd, turn, "")

        # sonar só é usado como apoio durante recovery
        sonar_f = self._filter_sonar(sonar_m)

        if bump_state.any:
            self._register_bump_event(bump_state, yaw_now)

        dt = now - self.t0

        # prioridade de "preso"
        if self.state in (
            BumpRecoverState.STOP,
            BumpRecoverState.BACKOFF,
            BumpRecoverState.SCAN_TURN,
            BumpRecoverState.RETURN_TO_BEST,
            BumpRecoverState.ESCAPE_FWD,
        ):
            if self._is_probably_trapped() and self._escape_yaw is not None:
                self._transition(BumpRecoverState.TRAPPED_ALIGN, now)

        # --------------------------------------------------
        # STOP
        # --------------------------------------------------
        if self.state == BumpRecoverState.STOP:
            if dt >= self.t_stop:
                if bump_state.rear_center:
                    self._transition(BumpRecoverState.FORWARD, now)
                else:
                    self._transition(BumpRecoverState.BACKOFF, now)

            spd, turn = self._set_cmd(0.0, 0.0, now)
            return (True, spd, turn, f"REC_STOP:{self.reason}")

        # --------------------------------------------------
        # BACKOFF
        # --------------------------------------------------
        if self.state == BumpRecoverState.BACKOFF:
            target_back = self.speed_back_strong if bump_state.any else self.speed_back

            if dt >= self.t_back:
                self._reset_scan()
                if yaw_now is not None:
                    self._scan_yaw0 = float(yaw_now)
                self._transition(BumpRecoverState.SCAN_TURN, now)

            spd, turn = self._set_cmd(target_back, 0.0, now)
            return (True, spd, turn, f"REC_BACK:{self.reason}")

        # --------------------------------------------------
        # SCAN_TURN
        # gira parado buscando uma direção mais aberta
        # --------------------------------------------------
        if self.state == BumpRecoverState.SCAN_TURN:
            if yaw_now is None:
                if dt >= self.scan_timeout:
                    self._transition(BumpRecoverState.ESCAPE_FWD, now)
                    spd, turn = self._set_cmd(0.0, 0.0, now)
                    return (True, spd, turn, f"REC_SCAN_DONE_NOYAW:{self.reason}")

                spd, turn = self._set_cmd(0.0, self._scan_sign * self.scan_turn_rps, now)
                return (True, spd, turn, f"REC_SCAN_NOYAW:{self.reason}")

            yaw_now = float(yaw_now)

            if self._scan_yaw0 is None:
                self._scan_yaw0 = yaw_now

            yaw_rel = self._wrap_pi(yaw_now - self._scan_yaw0)
            yaw_lim = math.radians(self.scan_yaw_limit_deg)

            if sonar_f is not None:
                score = self._score_open_direction(sonar_f, yaw_rel)
                best_score = self._score_open_direction(self._best_sonar, 0.0) if self._best_yaw is not None else -1e9

                if self._best_yaw is None or score > best_score + self.scan_improve_eps_m:
                    self._best_yaw = yaw_now
                    self._best_sonar = sonar_f

                # se já abriu bem, pode assumir cedo
                if sonar_f >= self.scan_open_good_m and abs(yaw_rel) >= math.radians(10.0):
                    self._target_yaw = yaw_now
                    self._transition(BumpRecoverState.RETURN_TO_BEST, now)
                    spd, turn = self._set_cmd(0.0, 0.0, now)
                    return (True, spd, turn, f"REC_SCAN_EARLY_OPEN:{self.reason}")

            reached_limit = abs(yaw_rel) >= yaw_lim
            timed_out = dt >= self.scan_timeout

            if reached_limit or timed_out:
                # se não achou melhora no lado inicial, tenta inverter uma vez
                if (self._best_yaw is None or self._best_sonar < self.scan_open_good_m) and (not self._scan_swap_done):
                    self._scan_swap_done = True
                    self._scan_sign *= -1.0
                    self._scan_yaw0 = yaw_now
                    self._best_yaw = None
                    self._best_sonar = -1.0
                    self.t0 = now
                    spd, turn = self._set_cmd(0.0, 0.0, now)
                    return (True, spd, turn, f"REC_SCAN_SWAP:{self.reason}")

                if self._best_yaw is None:
                    self._best_yaw = yaw_now
                    self._best_sonar = sonar_f if sonar_f is not None else -1.0

                self._target_yaw = self._best_yaw
                self._transition(BumpRecoverState.RETURN_TO_BEST, now)

                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_SCAN_DONE:{self.reason}")

            spd, turn = self._set_cmd(0.0, self._scan_sign * self.scan_turn_rps, now)
            return (True, spd, turn, f"REC_SCAN:{self.reason}")

        # --------------------------------------------------
        # RETURN_TO_BEST
        # --------------------------------------------------
        if self.state == BumpRecoverState.RETURN_TO_BEST:
            if yaw_now is None or self._target_yaw is None:
                self._transition(BumpRecoverState.ESCAPE_FWD, now)
                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_RETURN_SKIP:{self.reason}")

            turn_cmd, yaw_err = self._compute_turn_to_yaw(
                float(yaw_now), float(self._target_yaw),
                kp=1.4,
                max_rps=self.turn_rps,
                min_rps=self.turn_rps_min
            )

            if abs(yaw_err) <= math.radians(5.0):
                self._transition(BumpRecoverState.ESCAPE_FWD, now)
                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_ALIGNED_BEST:{self.reason}")

            spd, turn = self._set_cmd(0.0, turn_cmd, now)
            return (True, spd, turn, f"REC_RETURN:{self.reason}")

        # --------------------------------------------------
        # ESCAPE_FWD
        # anda um mínimo na saída encontrada
        # --------------------------------------------------
        if self.state == BumpRecoverState.ESCAPE_FWD:
            if bump_state.any:
                if self._is_probably_trapped() and self._escape_yaw is not None:
                    self._transition(BumpRecoverState.TRAPPED_ALIGN, now)
                else:
                    self._transition(BumpRecoverState.STOP, now)

                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_REBUMP:{self.reason}")

            # velocidade conforme folga do sonar
            target_fwd = self.speed_fwd_fast
            if sonar_f is not None:
                if sonar_f < self.escape_sonar_bad_m:
                    target_fwd = self.speed_fwd * 0.45
                elif sonar_f < self.escape_sonar_good_m:
                    ratio = sonar_f / max(self.escape_sonar_good_m, 1e-6)
                    target_fwd = self.speed_fwd * max(0.45, ratio)
                else:
                    target_fwd = self.speed_fwd_fast

            target_turn = 0.0
            if yaw_now is not None and self._target_yaw is not None:
                yaw_err = self._wrap_pi(self._target_yaw - float(yaw_now))
                target_turn = self._clamp(1.0 * yaw_err, -0.26, +0.26)

            # se ainda está muito fechado, volta a girar
            if sonar_f is not None and sonar_f < self.escape_sonar_bad_m:
                self._transition(BumpRecoverState.SCAN_TURN, now)
                spd, turn = self._set_cmd(0.0, self._scan_sign * self.scan_turn_rps, now)
                return (True, spd, turn, f"REC_ESCAPE_RESCAN:{self.reason}")

            # terminou a fuga mínima
            if dt >= 1.00 and (sonar_f is None or sonar_f >= self.escape_sonar_good_m):
                self._transition(BumpRecoverState.IDLE, now)
                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_DONE:{self.reason}")

            spd, turn = self._set_cmd(target_fwd, target_turn, now)
            return (True, spd, turn, f"REC_ESCAPE:{self.reason}")

        # --------------------------------------------------
        # FORWARD
        # caso de colisão traseira
        # --------------------------------------------------
        if self.state == BumpRecoverState.FORWARD:
            target_fwd = self.speed_fwd

            if sonar_f is not None and sonar_f < self.escape_sonar_bad_m:
                target_fwd *= 0.5

            if dt >= self.t_fwd:
                self._transition(BumpRecoverState.IDLE, now)
                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_DONE:{self.reason}")

            spd, turn = self._set_cmd(target_fwd, 0.0, now)
            return (True, spd, turn, f"REC_FWD:{self.reason}")

        # --------------------------------------------------
        # TRAPPED_ALIGN
        # --------------------------------------------------
        if self.state == BumpRecoverState.TRAPPED_ALIGN:
            if yaw_now is None or self._escape_yaw is None:
                self._transition(BumpRecoverState.TRAPPED_BACKOUT, now)
                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_TRAP_ALIGN_SKIP:{self.reason}")

            turn_cmd, yaw_err = self._compute_turn_to_yaw(
                float(yaw_now), float(self._escape_yaw),
                kp=1.7,
                max_rps=self.trapped_align_rps,
                min_rps=self.turn_rps_min
            )

            if abs(yaw_err) <= math.radians(self.trapped_yaw_tol_deg):
                self._transition(BumpRecoverState.TRAPPED_BACKOUT, now)
                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_TRAP_ALIGNED:{self.reason}")

            spd, turn = self._set_cmd(0.0, turn_cmd, now)
            return (True, spd, turn, f"REC_TRAP_ALIGN:{self.reason}")

        # --------------------------------------------------
        # TRAPPED_BACKOUT
        # --------------------------------------------------
        if self.state == BumpRecoverState.TRAPPED_BACKOUT:
            if dt >= self.trapped_back_time:
                self._reset_scan()
                if yaw_now is not None:
                    self._scan_yaw0 = float(yaw_now)
                self._transition(BumpRecoverState.SCAN_TURN, now)
                spd, turn = self._set_cmd(0.0, 0.0, now)
                return (True, spd, turn, f"REC_TRAP_BACK_DONE:{self.reason}")

            target_back = self.speed_back_strong
            target_turn = 0.0

            if yaw_now is not None and self._escape_yaw is not None:
                yaw_err = self._wrap_pi(self._escape_yaw - float(yaw_now))
                target_turn = self._clamp(1.0 * yaw_err, -0.28, +0.28)

            spd, turn = self._set_cmd(target_back, target_turn, now)
            return (True, spd, turn, f"REC_TRAP_BACK:{self.reason}")

        # fallback
        self._transition(BumpRecoverState.IDLE, now)
        spd, turn = self._set_cmd(0.0, 0.0, now)
        return (False, spd, turn, "")
       
def main():
    bump = MCP23017Bumpers()

    print("Pressione os bumpers (CTRL+C para sair)")
    last = None
    while True:
        st = bump.update()
        if st != last:
            print(st)
            last = st
        time.sleep(bump.dt)

if __name__ == "__main__":
    main()
