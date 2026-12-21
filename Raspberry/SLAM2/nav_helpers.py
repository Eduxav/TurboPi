# ==============================
# nav_helpers.py  (NOVO)
# ==============================
from __future__ import annotations
import time
import math
from dataclasses import dataclass
from typing import List, Tuple, Optional

import numpy as np

Cell = Tuple[int, int]          # (r,c)
Point = Tuple[float, float]     # (x,y) em metros


def slice_path_by_length(path_xy: List[Point], x: float, y: float, max_len_m: float = 2.5) -> List[Point]:
    """Recorta o path global para um subpath local (mais estável p/ RPP)."""
    if not path_xy or len(path_xy) < 2:
        return path_xy

    # índice mais próximo
    best_i = 0
    best_d2 = 1e18
    for i, (px, py) in enumerate(path_xy):
        d2 = (px - x) * (px - x) + (py - y) * (py - y)
        if d2 < best_d2:
            best_d2 = d2
            best_i = i

    out = [path_xy[best_i]]
    acc = 0.0
    for j in range(best_i + 1, len(path_xy)):
        x0, y0 = out[-1]
        x1, y1 = path_xy[j]
        ds = math.hypot(x1 - x0, y1 - y0)
        acc += ds
        out.append((x1, y1))
        if acc >= max_len_m:
            break
    return out


def clamp(v: float, a: float, b: float) -> float:
    return a if v < a else b if v > b else v


def nearest_free_cell(grid_bin: np.ndarray, rc: Cell, max_r: int = 10) -> Optional[Cell]:
    """Grid binário: 0 livre, !=0 bloqueado"""
    H, W = grid_bin.shape
    r0, c0 = int(rc[0]), int(rc[1])
    if 0 <= r0 < H and 0 <= c0 < W and grid_bin[r0, c0] == 0:
        return (r0, c0)

    for rr in range(1, max_r + 1):
        rmin = max(0, r0 - rr)
        rmax = min(H - 1, r0 + rr)
        cmin = max(0, c0 - rr)
        cmax = min(W - 1, c0 + rr)
        # “anel” do quadrado
        for c in range(cmin, cmax + 1):
            for r in (rmin, rmax):
                if grid_bin[r, c] == 0:
                    return (r, c)
        for r in range(rmin + 1, rmax):
            for c in (cmin, cmax):
                if grid_bin[r, c] == 0:
                    return (r, c)
    return None


@dataclass
class GateCrossConfig:
    gate_thr_cells: int = 4       # <=4 células do obstáculo = “estreito”
    enter_dist_m: float = 0.55    # entra em CROSS_GATE quando perto do gate
    cross_step_m: float = 0.30    # mira 0.30m do outro lado
    hold_time_s: float = 1.2      # mantém modo gate por um tempo (evita oscillation)


class GateCrosser:
    """
    Detecta se o path entra em região estreita (porta) via dist_cells,
    e produz um alvo "do outro lado" para atravessar sem travar na quina.
    """
    def __init__(self, tf, cfg: GateCrossConfig | None = None):
        self.tf = tf
        self.cfg = cfg or GateCrossConfig()
        self._mode_until = 0.0
        self._cross_cell: Optional[Cell] = None

    def reset(self):
        self._mode_until = 0.0
        self._cross_cell = None

    def _find_gate_index(self, path_cells: List[Cell], dist_cells: np.ndarray) -> Optional[int]:
        if dist_cells is None or path_cells is None or len(path_cells) < 3:
            return None
        thr = int(self.cfg.gate_thr_cells)
        H, W = dist_cells.shape
        # procura o primeiro ponto do path em região estreita
        for i in range(1, min(len(path_cells) - 1, 120)):  # limita custo
            r, c = path_cells[i]
            if 0 <= r < H and 0 <= c < W:
                if dist_cells[r, c] <= thr:
                    return i
        return None

    def _make_cross_cell(self, path_cells: List[Cell], gate_idx: int) -> Optional[Cell]:
        # direção aproximada: gate - prev
        step_cells = int(round(self.cfg.cross_step_m / float(self.tf.grid_res_m)))
        step_cells = max(3, min(12, step_cells))  # clamp 0.15m..0.60m

        rg, cg = path_cells[gate_idx]
        r0, c0 = path_cells[gate_idx - 1]
        dr = rg - r0
        dc = cg - c0
        dr = -1 if dr < 0 else (1 if dr > 0 else 0)
        dc = -1 if dc < 0 else (1 if dc > 0 else 0)
        if dr == 0 and dc == 0:
            return None
        return (rg + dr * step_cells, cg + dc * step_cells)

    def update_and_get_target(
        self,
        now: float,
        odo_xy: Point,
        path_cells: Optional[List[Cell]],
        dist_cells: Optional[np.ndarray],
        grid_bin: Optional[np.ndarray],
    ) -> Optional[Point]:
        """
        Retorna:
          - None -> siga normal
          - (x,y) -> use este target temporário (CROSS_GATE)
        """
        if path_cells is None or len(path_cells) < 3 or dist_cells is None or grid_bin is None:
            self.reset()
            return None

        # se ainda está em CROSS_GATE, continua
        if now < self._mode_until and self._cross_cell is not None:
            rc = nearest_free_cell(grid_bin, self._cross_cell, max_r=10) or self._cross_cell
            xg, yg = self.tf.cell_to_meters(rc[0], rc[1])
            return (xg, yg)

        # detecta gate novo
        gate_idx = self._find_gate_index(path_cells, dist_cells)
        if gate_idx is None:
            self.reset()
            return None

        gate_rc = path_cells[gate_idx]
        gx, gy = self.tf.cell_to_meters(gate_rc[0], gate_rc[1])
        dist_gate = math.hypot(gx - odo_xy[0], gy - odo_xy[1])
        if dist_gate > float(self.cfg.enter_dist_m):
            # ainda longe: não entra em gate mode
            self.reset()
            return None

        cross_rc = self._make_cross_cell(path_cells, gate_idx)
        if cross_rc is None:
            self.reset()
            return None

        cross_rc = nearest_free_cell(grid_bin, cross_rc, max_r=12) or cross_rc
        self._cross_cell = cross_rc
        self._mode_until = now + float(self.cfg.hold_time_s)
        x2, y2 = self.tf.cell_to_meters(cross_rc[0], cross_rc[1])
        return (x2, y2)


@dataclass
class DynamicObstacleConfig:
    radius_m: float = 0.20   # bolha
    ttl_s: float = 5.0       # dura 5s
    occ_value: float = 0.75  # prob “ocupado” na layer dinâmica (0..1)
    cool_s: float = 0.6      # evita spam


class DynamicObstacleLayer:
    """
    Layer dinâmica temporária: marca “bolha” de obstáculo quando rec/stuck.
    Você integra isso no mapper (somando/max com prob_dyn/combined).
    """
    def __init__(self, tf, cfg: DynamicObstacleConfig | None = None):
        self.tf = tf
        self.cfg = cfg or DynamicObstacleConfig()
        self._events: List[Tuple[float, Cell, int]] = []  # (t_expire, center_rc, rad_cells)
        self._last_mark_t = 0.0

    def mark_front(self, now: float, odo_x: float, odo_y: float, odo_th: float, dist_m: float = 0.25) -> None:
        if (now - self._last_mark_t) < float(self.cfg.cool_s):
            return
        self._last_mark_t = now

        cx = odo_x + dist_m * math.cos(odo_th)
        cy = odo_y + dist_m * math.sin(odo_th)
        center = self.tf.meters_to_cell(cx, cy)
        rad_cells = int(max(2, round(float(self.cfg.radius_m) / float(self.tf.grid_res_m))))
        t_exp = now + float(self.cfg.ttl_s)
        self._events.append((t_exp, center, rad_cells))

    def apply_to_prob(self, prob_dyn: np.ndarray) -> None:
        """
        Aplica in-place: prob_dyn[r,c] = max(prob_dyn, occ_value) em regiões marcadas.
        """
        now = time.time()
        # remove expirados
        self._events = [(te, rc, rad) for (te, rc, rad) in self._events if te > now]
        if not self._events:
            return
        H, W = prob_dyn.shape
        val = float(self.cfg.occ_value)
        for _, (r0, c0), rad in self._events:
            rmin = max(0, r0 - rad)
            rmax = min(H - 1, r0 + rad)
            cmin = max(0, c0 - rad)
            cmax = min(W - 1, c0 + rad)
            rr = np.arange(rmin, rmax + 1)[:, None]
            cc = np.arange(cmin, cmax + 1)[None, :]
            mask = (rr - r0) ** 2 + (cc - c0) ** 2 <= rad ** 2
            sub = prob_dyn[rmin:rmax + 1, cmin:cmax + 1]
            sub[mask] = np.maximum(sub[mask], val)
            prob_dyn[rmin:rmax + 1, cmin:cmax + 1] = sub
