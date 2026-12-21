import time
from dataclasses import dataclass
from collections import deque
from typing import Deque, Tuple, Optional
import statistics as stats
import math

@dataclass
class StuckConfig:
    # janelas curtas pra reagir rápido
    window_s: float = 0.9

    # --- stuck andando (distância ao GOAL final) ---
    min_cmd_v_cmps: float = 6.0
    dist_eps_m: float = 0.02          # precisa reduzir pelo menos 2cm na janela
    t_stuck_fwd_s: float = 0.7

    # --- stuck girando (redução de |alpha|) ---
    min_cmd_w_rps: float = 0.25
    alpha_eps_rad: float = 0.10       # precisa reduzir |alpha| pelo menos ~0.10 rad (~6°)
    t_stuck_turn_s: float = 0.9

    # cooldown / override
    cooldown_s: float = 2.0
    t_recover_s: float = 0.8
    speed_back_cmd: float = -22.0     # cm/s
    turn_rps: float = 0.40            # rps

    # anti-jitter de amostra (clamp, não reject)
    max_step_gain: float = 1.6
    max_step_margin_m: float = 0.010  # 1 cm (mais tolerante)
    eps_same_m: float = 1e-4


class StuckRecovery:
    """
    Forte:
      - stuck_fwd: v_cmd alto e dist_goal não reduz
      - stuck_turn: w_cmd alto e |alpha| não reduz
    Mantém dist_goal como referência principal de deslocamento (modo forward).
    """

    def __init__(self, cfg: Optional[StuckConfig] = None):
        self.cfg = cfg or StuckConfig()

        self._hist_d: Deque[Tuple[float, float]] = deque()      # (t, dist_goal_m)
        self._hist_a: Deque[Tuple[float, float]] = deque()      # (t, abs(alpha))

        self._cooldown_until = 0.0
        self._bad_since_fwd: Optional[float] = None
        self._bad_since_turn: Optional[float] = None

        self._override_until = 0.0
        self._override_cmd = (0.0, 0.0, "")
        self._cooldown_pending = False

    # ---------- helpers ----------
    def _prune(self, hist, now: float):
        tmin = now - float(self.cfg.window_s)
        while hist and hist[0][0] < tmin:
            hist.popleft()

    def _push_dist(self, now: float, d: float, v_cmd_cmps: float):
        self._prune(self._hist_d, now)
        if not self._hist_d:
            self._hist_d.append((now, float(d)))
            return

        t_prev, d_prev = self._hist_d[-1]
        dt = max(1e-3, now - float(t_prev))
        v_mps = abs(float(v_cmd_cmps)) / 100.0  # cm/s -> m/s

        max_step = float(self.cfg.max_step_gain) * v_mps * dt + float(self.cfg.max_step_margin_m)
        dd = float(d) - float(d_prev)

        # clamp (não rejeita; rejeitar estava “travando” seu hist e atrasando detecção)
        if abs(dd) > max_step:
            d = float(d_prev) + (max_step if dd > 0 else -max_step)

        if abs(float(d) - float(d_prev)) <= float(self.cfg.eps_same_m):
            self._hist_d[-1] = (now, float(d_prev))
        else:
            self._hist_d.append((now, float(d)))

    def _push_alpha(self, now: float, alpha: float):
        self._prune(self._hist_a, now)
        a = abs(float(alpha))
        if not self._hist_a:
            self._hist_a.append((now, a))
            return
        a_prev = float(self._hist_a[-1][1])
        if abs(a - a_prev) < 1e-4:
            self._hist_a[-1] = (now, a_prev)
        else:
            self._hist_a.append((now, a))

    def _median_progress(self, hist: Deque[Tuple[float, float]]) -> float:
        n = len(hist)
        if n < 5:
            return 0.0
        xs = [float(v) for (_, v) in hist]
        k = max(2, n // 3)  # 33% inicio vs fim
        x0 = stats.median(xs[:k])
        x1 = stats.median(xs[-k:])
        return float(x0 - x1)  # positivo = caiu

    # ---------- main ----------
    def update(
        self,
        dist_goal_m: float,
        v_cmd_cmps: float,
        w_cmd_rps: float,
        alpha: float,
        bump_active: bool,
        drive_enabled: bool = True,
    ):
        now = time.monotonic()

        # 0) override ativo
        if now < self._override_until:
            v, w, why = self._override_cmd
            return (True, float(v), float(w), f"override_active:{why}", True)

        # 1) terminou override -> entra cooldown uma vez
        if self._cooldown_pending:
            self._cooldown_pending = False
            self._cooldown_until = now + float(self.cfg.cooldown_s)
            self._hist_d.clear()
            self._hist_a.clear()
            self._bad_since_fwd = None
            self._bad_since_turn = None
            return (False, 0.0, 0.0, "cooldown_start", False)

        # 2) resets
        if not drive_enabled:
            self._hist_d.clear()
            self._hist_a.clear()
            self._bad_since_fwd = None
            self._bad_since_turn = None
            return (False, 0.0, 0.0, "drive_disabled", False)

        if now < self._cooldown_until:
            return (False, 0.0, 0.0, "cooldown", False)

        if bump_active:
            self._hist_d.clear()
            self._hist_a.clear()
            self._bad_since_fwd = None
            self._bad_since_turn = None
            return (False, 0.0, 0.0, "bump_active", True)

        # 3) alimenta históricos
        self._push_dist(now, float(dist_goal_m), float(v_cmd_cmps))
        self._push_alpha(now, float(alpha))

        # 4) detectores por modo
        v_try = abs(float(v_cmd_cmps)) >= float(self.cfg.min_cmd_v_cmps)
        w_try = abs(float(w_cmd_rps)) >= float(self.cfg.min_cmd_w_rps)

        # ---- MODE A: andando (v alto) ----
        if v_try:
            prog_d = self._median_progress(self._hist_d)   # quanto a dist caiu
            if prog_d < float(self.cfg.dist_eps_m):
                if self._bad_since_fwd is None:
                    self._bad_since_fwd = now
                if (now - self._bad_since_fwd) >= float(self.cfg.t_stuck_fwd_s):
                    # recovery latch
                    turn_sign = 1.0 if float(alpha) >= 0 else -1.0
                    v_over = float(self.cfg.speed_back_cmd)
                    w_over = float(self.cfg.turn_rps) * turn_sign
                    why = f"stuck_fwd prog_d={prog_d:.3f}"
                    self._override_cmd = (v_over, w_over, why)
                    self._override_until = now + float(self.cfg.t_recover_s)
                    self._cooldown_pending = True
                    self._bad_since_fwd = None
                    self._bad_since_turn = None
                    return (True, v_over, w_over, "stuck_triggered_fwd", True)
            else:
                self._bad_since_fwd = None

        # ---- MODE B: girando (w alto, v baixo) ----
        # (isso é exatamente o caso do seu log: v_cmps fica 0 em turn-only)
        if (not v_try) and w_try:
            prog_a = self._median_progress(self._hist_a)   # quanto |alpha| caiu
            if prog_a < float(self.cfg.alpha_eps_rad):
                if self._bad_since_turn is None:
                    self._bad_since_turn = now
                if (now - self._bad_since_turn) >= float(self.cfg.t_stuck_turn_s):
                    # recovery latch (aqui pode ser só "backup + giro")
                    turn_sign = 1.0 if float(alpha) >= 0 else -1.0
                    v_over = float(self.cfg.speed_back_cmd)
                    w_over = float(self.cfg.turn_rps) * turn_sign
                    why = f"stuck_turn prog_a={prog_a:.3f}"
                    self._override_cmd = (v_over, w_over, why)
                    self._override_until = now + float(self.cfg.t_recover_s)
                    self._cooldown_pending = True
                    self._bad_since_fwd = None
                    self._bad_since_turn = None
                    return (True, v_over, w_over, "stuck_triggered_turn", True)
            else:
                self._bad_since_turn = None
        else:
            # se não está em turn-only, zera o timer de turn-stuck
            self._bad_since_turn = None

        return (False, 0.0, 0.0, "ok", False)
