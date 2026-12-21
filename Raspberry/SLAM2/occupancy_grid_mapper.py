#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import time
import cv2, threading
import numpy as np
from typing import Tuple, Optional, List
import matplotlib.pyplot as plt
from scipy.ndimage import distance_transform_edt, binary_dilation,binary_closing
from pathlib import Path
import json



from app_config import calconfig
cfg = calconfig.load_config()


def wrap_pi(a: float) -> float:
    return float(np.arctan2(np.sin(a), np.cos(a)))


def wrap_360_deg(x: float) -> float:
    return (float(x) % 360.0 + 360.0) % 360.0


class OccupancyGridMapper:
    """
    Xiaomi-like Occupancy Mapper (STATIC + DYNAMIC + temporal hysteresis + lightweight scan-matching)

    Melhorias incluídas nesta versão:
    - ✅ Parâmetro `stationary` (opcional) para reduzir/zerar FREE (MISS) em movimento
    - ✅ “SPLAT” 3x3 no HIT (dinâmico e opcional no estático) para pegar obstáculos finos (pé de cadeira)
    - ✅ MISS mais fraco em movimento (config interno conservador)
    - ✅ `hit_margin_m` e `free_trunc_m` defaults alinhados com grid 0.025m (se None)
    - ✅ Mantém TODAS as funções existentes e o sistema de calibração (calupdate/on_calibration_update)
    """

    def __init__(self, tfmap):
        self.tf = tfmap
        self.cfg = cfg
        calconfig.subscribe(self)
        self._temporal_ready = False
        self.width = int(self.tf.grid_w)
        self.height = int(self.tf.grid_h)
        self.resolution = float(self.tf.grid_res_m)
        self.dynamic_grid = None
        self.calupdate(self.cfg)



        # grids
        self.grid = np.zeros((self.height, self.width), dtype=np.float32)  # STATIC

        # stats
        self.update_count = 0
        self.total_rays = 0

        # temporal buffers
        self._temporal_ready = False
        self._occ_ms = None
        self._free_ms = None

        # dt tracking
        self._last_update_ts = None

        # inflation cache
        self._infl_cache_key = None
        self._infl_offsets = None
        
        self._cache_lock = threading.Lock()

        self._prob_static_cache = None
        self._prob_combined_cache = None

        self._occ_static_cache_unknown = None   # unknown = -1
        self._occ_static_cache_free = None      # unknown = 0

        self._occ_combined_cache_unknown = None
        self._occ_combined_cache_free = None

        self._cache_valid = False
        # map yaw offset (se não existir)
        if not hasattr(self, "map_yaw_offset_rad"):
            self.map_yaw_offset_rad = 0.0
            
        if not hasattr(self, "observed_mask") or self.observed_mask is None or self.observed_mask.shape != self.grid.shape:
            self.observed_mask = np.zeros(self.grid.shape, dtype=np.bool_)

        print("✓ OccupancyGridMapper (Xiaomi-like) inicializado")
        print(f"  - Grid: {self.width}x{self.height} @ {self.resolution:.3f} m/célula")
        print(f"  - Layers: {'STATIC+DYNAMIC' if self.enable_xiaomi_layers else 'STATIC'}")
        print(f"  - Scan-matching: {self.enable_scan_matching}")

    # =========================================================================
    # Temporal buffers / hysteresis
    # =========================================================================
    def _ensure_temporal_buffers(self):
        if self._temporal_ready:
            return
        self._occ_ms = np.zeros((self.height, self.width), dtype=np.float32)
        self._free_ms = np.zeros((self.height, self.width), dtype=np.float32)
        self._temporal_ready = True

    def _temporal_accept(self, rr: int, cc: int, obs: int, dt_ms: float) -> bool:
        """
        obs: 1 => observado OCUPADO (hit)
             0 => observado LIVRE (miss ao longo do raio)

        Retorna True quando pode aplicar update no STATIC grid.
        """
        g = float(self.grid[rr, cc])
        is_occ = (g >= self.lo_occ_thr)
        is_free = (g <= self.lo_free_thr)

        occ_ms = self._occ_ms
        free_ms = self._free_ms

        # apaga evidência oposta quando observa um estado
        opp_decay = 1.5

        if obs == 1:
            occ_ms[rr, cc] = min(20000.0, occ_ms[rr, cc] + dt_ms)
            free_ms[rr, cc] = max(0.0, free_ms[rr, cc] - dt_ms * opp_decay)

            thr = self.switch_free_to_occ_ms if is_free else self.confirm_occ_ms
            if occ_ms[rr, cc] >= thr:
                occ_ms[rr, cc] = 0.0
                return True
            return False

        else:
            free_ms[rr, cc] = min(20000.0, free_ms[rr, cc] + dt_ms)
            occ_ms[rr, cc] = max(0.0, occ_ms[rr, cc] - dt_ms * opp_decay)

            thr = self.switch_occ_to_free_ms if is_occ else self.confirm_free_ms
            if free_ms[rr, cc] >= thr:
                free_ms[rr, cc] = 0.0
                return True
            return False

    # =========================================================================
    # Scan-matching (light)
    # =========================================================================
    def _score_pose_hitmatch(self, pose, ang_deg, rng_m, max_range: float, min_range: float = 0.02) -> float:
        """
        Score alto => mais hits caem em células já ocupadas no STATIC.
        """
        x0, y0, th = float(pose[0]), float(pose[1]), float(pose[2])

        # origem do lidar
        try:
            xL0, yL0 = self.tf.body_to_world(float(self.tf.lidar_x), float(self.tf.lidar_y), (x0, y0, th))
        except Exception:
            xL0, yL0 = x0, y0

        static = self.grid
        score = 0.0
        cnt = 0

        n = len(rng_m)
        if n <= 0:
            return -1e18
        step = max(1, int(math.ceil(n / float(max(1, self.sm_max_points)))))

        hit_gate = float(max_range) - float(self.sm_hit_margin_m)

        for a_deg, d in zip(ang_deg[::step], rng_m[::step]):
            d = float(d)
            if not (min_range <= d <= float(max_range)):
                continue
            # só usa hits (paredes)
            if d >= hit_gate:
                continue

            try:
                x_hit, y_hit = self.tf.ray_end_world((x0, y0, th), float(a_deg), d)
            except Exception:
                a = th + math.radians(float(a_deg))
                x_hit = xL0 + d * math.cos(a)
                y_hit = yL0 + d * math.sin(a)

            rr, cc = self.tf.meters_to_cell(x_hit, y_hit)
            if 0 <= rr < self.height and 0 <= cc < self.width:
                lo = float(static[rr, cc])
                if lo > self.sm_min_lo_reward:
                    score += lo
                    cnt += 1

        if cnt <= 0:
            return -1e18
        return score / float(cnt)

    def refine_pose_by_scan_match(self, pose_pred, ang_deg, rng_m, max_range: float):
        if not self.enable_scan_matching:
            return pose_pred

        x, y, th = float(pose_pred[0]), float(pose_pred[1]), float(pose_pred[2])

        dxs = np.arange(-self.sm_dx_m, self.sm_dx_m + 1e-12, self.sm_grid_step_m, dtype=np.float64)
        dys = np.arange(-self.sm_dy_m, self.sm_dy_m + 1e-12, self.sm_grid_step_m, dtype=np.float64)
        dths = np.arange(-self.sm_dtheta_deg, self.sm_dtheta_deg + 1e-12, self.sm_step_deg, dtype=np.float64)

        best_pose = (x, y, th)
        best_score = -1e18

        for dth_deg in dths:
            th_c = th + math.radians(float(dth_deg))
            for dx in dxs:
                for dy in dys:
                    pose_c = (x + float(dx), y + float(dy), th_c)
                    s = self._score_pose_hitmatch(pose_c, ang_deg, rng_m, max_range)
                    if s > best_score:
                        best_score = s
                        best_pose = pose_c

        return best_pose

    # =========================================================================
    # Core helpers
    # =========================================================================
    @staticmethod
    def _clamp_add(grid: np.ndarray, rr: int, cc: int, add: float, lo_min: float, lo_max: float):
        v = float(grid[rr, cc]) + float(add)
        if v < lo_min:
            v = lo_min
        elif v > lo_max:
            v = lo_max
        grid[rr, cc] = np.float32(v)

    def _is_valid_rc(self, r: int, c: int) -> bool:
        return 0 <= int(r) < self.height and 0 <= int(c) < self.width

    def _bresenham_rc(self, r0: int, c0: int, r1: int, c1: int) -> List[Tuple[int, int]]:
        r0 = int(r0); c0 = int(c0); r1 = int(r1); c1 = int(c1)
        cells: List[Tuple[int, int]] = []
        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        sr = 1 if r0 < r1 else -1
        sc = 1 if c0 < c1 else -1
        err = dc - dr
        r, c = r0, c0
        while True:
            cells.append((r, c))
            if r == r1 and c == c1:
                break
            e2 = 2 * err
            if e2 > -dr:
                err -= dr
                c += sc
            if e2 < dc:
                err += dc
                r += sr
        return cells

    def _get_inflation_offsets(self, inflation_radius_m: float, cell_m: float):
        if inflation_radius_m <= 1e-6:
            self._infl_cache_key = (0, cell_m)
            self._infl_offsets = None
            return None

        infl_cells = int(round(float(inflation_radius_m) / float(cell_m)))
        key = (infl_cells, float(cell_m))
        if self._infl_cache_key == key and self._infl_offsets is not None:
            return self._infl_offsets

        if infl_cells <= 0:
            self._infl_cache_key = key
            self._infl_offsets = None
            return None

        rr = range(-infl_cells, infl_cells + 1)
        offsets = [(dr, dc) for dr in rr for dc in rr if (dr * dr + dc * dc) <= (infl_cells * infl_cells)]
        self._infl_cache_key = key
        self._infl_offsets = offsets
        return offsets


    # =========================================================================
    # Map outputs
    # =========================================================================
    def get_probability_grid_static(self) -> np.ndarray:
        return 1.0 / (1.0 + np.exp(-self.grid))


    def get_probability_grid_dynamic(self) -> Optional[np.ndarray]:
        if not self.enable_xiaomi_layers or self.dynamic_grid is None:
            return None
        return 1.0 / (1.0 + np.exp(-self.dynamic_grid))

    def get_occupancy_grid(self, unknown_is_free: bool = False, use_combined: bool = True) -> np.ndarray:
        with self._cache_lock:
            if self._cache_valid:
                if use_combined and self.enable_xiaomi_layers and self.dynamic_grid is not None:
                    cache = self._occ_combined_cache_free if unknown_is_free else self._occ_combined_cache_unknown
                else:
                    cache = self._occ_static_cache_free if unknown_is_free else self._occ_static_cache_unknown

                if cache is not None:
                    return cache.copy()

        # fallback
        self._rebuild_probability_and_occ_caches()
        with self._cache_lock:
            if use_combined and self.enable_xiaomi_layers and self.dynamic_grid is not None:
                cache = self._occ_combined_cache_free if unknown_is_free else self._occ_combined_cache_unknown
            else:
                cache = self._occ_static_cache_free if unknown_is_free else self._occ_static_cache_unknown
            return cache.copy()
    
    def get_probability_grid_combined(self) -> np.ndarray:
        with self._cache_lock:
            if self._cache_valid and self._prob_combined_cache is not None:
                return self._prob_combined_cache.copy()

        # fallback, caso cache ainda não esteja pronto
        self._rebuild_probability_and_occ_caches()
        with self._cache_lock:
            return self._prob_combined_cache.copy()

    def _rebuild_probability_and_occ_caches(self) -> None:
        """
        Recalcula caches de probabilidade e ocupação.
        Deve ser chamado dentro da thread de update, após atualizar os grids.
        """
        g = self.grid

        # -------- static prob --------
        # evita chamadas repetidas de get_probability_grid_static()
        p_static = 1.0 / (1.0 + np.exp(-g))
        p_static = p_static.astype(np.float32, copy=False)

        # -------- static occupancy --------
        occ_static_unknown = np.full(g.shape, -1, dtype=np.int8)
        occ_static_unknown[g <= self.lo_free_thr] = 0
        occ_static_unknown[g >= self.lo_occ_thr] = 1

        occ_static_free = np.zeros(g.shape, dtype=np.int8)
        occ_static_free[g >= self.lo_occ_thr] = 1

        # default: combined = static
        p_combined = p_static
        occ_combined_unknown = occ_static_unknown
        occ_combined_free = occ_static_free

        # -------- combined prob / occupancy --------
        if self.enable_xiaomi_layers and self.dynamic_grid is not None:
            gd = self.dynamic_grid

            p_dyn = 1.0 / (1.0 + np.exp(-gd))
            p_dyn = p_dyn.astype(np.float32, copy=False)

            dynobs = getattr(self, "dynobs", None)
            if dynobs is not None:
                try:
                    # só copia se realmente precisar aplicar dynobs
                    p_dyn = p_dyn.copy()
                    dynobs.apply_to_prob(p_dyn)
                except Exception:
                    pass

            # combinação in-place reduz alocação
            p_combined = np.empty_like(p_static, dtype=np.float32)
            np.subtract(1.0, p_static, out=p_combined)   # p_combined = 1 - p_static
            tmp = np.empty_like(p_dyn, dtype=np.float32)
            np.multiply(0.7, p_dyn, out=tmp)             # tmp = 0.7 * p_dyn
            np.subtract(1.0, tmp, out=tmp)               # tmp = 1 - 0.7 * p_dyn
            np.multiply(p_combined, tmp, out=p_combined) # p_combined = (1-p_static)*(1-0.7*p_dyn)
            np.subtract(1.0, p_combined, out=p_combined) # p_combined = 1 - ...

            occ_combined_unknown = np.full(p_combined.shape, -1, dtype=np.int8)
            occ_combined_unknown[p_combined <= self.free_threshold] = 0
            occ_combined_unknown[p_combined >= self.occupied_threshold] = 1

            occ_combined_free = np.zeros(p_combined.shape, dtype=np.int8)
            occ_combined_free[p_combined >= self.occupied_threshold] = 1

        with self._cache_lock:
            self._prob_static_cache = p_static
            self._prob_combined_cache = p_combined

            self._occ_static_cache_unknown = occ_static_unknown
            self._occ_static_cache_free = occ_static_free

            self._occ_combined_cache_unknown = occ_combined_unknown
            self._occ_combined_cache_free = occ_combined_free

            self._cache_valid = True
    def build_costmap_for_planning_from_prob(
            self,
            resolution: float,
            robot_radius_m: float,
            extra_margin_m: float = 0.02,

            occ_thr_override: float | None = None,
            free_thr_override: float | None = None,

            unknown_inside_observed_is_free: bool = True,
            unknown_outside_observed_is_blocked: bool = True,
            use_real_observed_mask_if_available: bool = True,

            gap_fill_cells: int = 0,          # antes 1. deixa 0 para ficar leve
            gap_fill_structure: str = "square",

            clearance_pad_cells: int = 0,

            return_mode: str = "binary",
            use_clearance_cost: bool = False,
            clear_sigma_m: float = 0.7,
            clear_w: float = 40.0,
            blocked_cost: float = 1e6,
            unknown_is_costly_free: bool = False,
            unknown_cost: float = 8.0,

            use_static_and_dynamic: bool = False,   # antes True. para planner, deixe False
            dynamic_occ_bias: float = 0.0,
            soft_occ_thr: float | None = None,

            use_edt_clearance: bool = False,
        ):
        """
        Versão otimizada para planner.

        Caminho rápido:
          - não calcula EDT se return_mode="binary"
          - usa OpenCV para morfologia, mais rápido que scipy.ndimage
          - evita get_probability_grid_combined() por padrão
          - reduz cópias grandes de array
        """

        import math
        import numpy as np
        import cv2

        # -------------------------------------------------
        # Cache de kernels
        # -------------------------------------------------
        if not hasattr(self, "_costmap_kernel_cache"):
            self._costmap_kernel_cache = {}

        kcache = self._costmap_kernel_cache

        # -------------------------------------------------
        # Probabilidade base
        # -------------------------------------------------
        prob_static = self.get_probability_grid_static()
        prob_static = np.asarray(prob_static, dtype=np.float32)

        H, W = prob_static.shape

        occ_thr = float(self.occupied_threshold) if occ_thr_override is None else float(occ_thr_override)
        free_thr = float(self.free_threshold) if free_thr_override is None else float(free_thr_override)

        prob_ref = prob_static

        # -------------------------------------------------
        # Ocupado / livre
        # -------------------------------------------------
        occ = prob_static >= occ_thr
        free_conf = prob_static <= free_thr

        # Dinâmico somente se realmente quiser no planner.
        # Isso costuma pesar bastante.
        if use_static_and_dynamic and getattr(self, "enable_xiaomi_layers", False):
            try:
                prob_dyn = self.get_probability_grid_combined()
                prob_dyn = np.asarray(prob_dyn, dtype=np.float32)

                if prob_dyn.shape == prob_static.shape:
                    if dynamic_occ_bias != 0.0:
                        pd = prob_dyn + float(dynamic_occ_bias)
                        np.clip(pd, 0.0, 1.0, out=pd)
                    else:
                        pd = prob_dyn

                    occ |= pd >= occ_thr
                    free_conf |= pd <= free_thr
                    prob_ref = np.maximum(prob_static, pd)
            except Exception:
                prob_ref = prob_static

        if soft_occ_thr is not None:
            soft_thr = float(soft_occ_thr)
            if 0.0 < soft_thr < occ_thr:
                occ |= prob_ref >= soft_thr

        # -------------------------------------------------
        # Observed mask
        # -------------------------------------------------
        observed = None

        if use_real_observed_mask_if_available:
            for nm in ("observed_mask", "seen_mask", "_observed_mask", "_seen_mask"):
                m = getattr(self, nm, None)
                if m is not None:
                    m = np.asarray(m, dtype=bool)
                    if m.shape == prob_ref.shape:
                        observed = m
                        break

        if observed is None:
            observed = occ | free_conf

        # unknown = não ocupado e não livre confiável
        unknown = ~(occ | free_conf)

        # -------------------------------------------------
        # Blocked base
        # -------------------------------------------------
        blocked = occ.copy()

        if unknown_outside_observed_is_blocked:
            blocked |= unknown & ~observed

        if not unknown_inside_observed_is_free:
            blocked |= unknown & observed

        # -------------------------------------------------
        # Gap fill opcional
        # -------------------------------------------------
        g = int(max(0, gap_fill_cells))

        if g > 0:
            key = ("close", g, gap_fill_structure)
            kernel = kcache.get(key)

            if kernel is None:
                if gap_fill_structure == "cross":
                    kernel = cv2.getStructuringElement(
                        cv2.MORPH_CROSS,
                        (2 * g + 1, 2 * g + 1)
                    )
                else:
                    kernel = cv2.getStructuringElement(
                        cv2.MORPH_RECT,
                        (2 * g + 1, 2 * g + 1)
                    )

                kcache[key] = kernel

            blocked_u8 = blocked.astype(np.uint8, copy=False)
            blocked_u8 = cv2.morphologyEx(
                blocked_u8,
                cv2.MORPH_CLOSE,
                kernel,
                iterations=1
            )
            blocked = blocked_u8.astype(bool, copy=False)

        # -------------------------------------------------
        # Inflação do robô
        # -------------------------------------------------
        req_m = float(robot_radius_m) + float(extra_margin_m)
        req_cells = int(math.ceil(req_m / float(resolution)))

        if clearance_pad_cells and clearance_pad_cells > 0:
            req_cells += int(clearance_pad_cells)

        req_cells = max(1, req_cells)

        # -------------------------------------------------
        # Caminho rápido: sem EDT
        # -------------------------------------------------
        if not use_edt_clearance and return_mode == "binary" and not use_clearance_cost:
            key = ("ellipse", req_cells)
            kernel = kcache.get(key)

            if kernel is None:
                size = 2 * req_cells + 1
                kernel = cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE,
                    (size, size)
                )
                kcache[key] = kernel

            blocked_u8 = blocked.astype(np.uint8, copy=False)

            blocked_inflated_u8 = cv2.dilate(
                blocked_u8,
                kernel,
                iterations=1
            )

            costmap_bin = blocked_inflated_u8.astype(np.uint8, copy=False)
            blocked_inflated = blocked_inflated_u8.astype(bool, copy=False)

            return costmap_bin, blocked_inflated, None

        # -------------------------------------------------
        # Caminho intermediário: cost sem clearance
        # -------------------------------------------------
        if not use_edt_clearance and not use_clearance_cost:
            key = ("ellipse", req_cells)
            kernel = kcache.get(key)

            if kernel is None:
                size = 2 * req_cells + 1
                kernel = cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE,
                    (size, size)
                )
                kcache[key] = kernel

            blocked_u8 = blocked.astype(np.uint8, copy=False)
            blocked_inflated_u8 = cv2.dilate(
                blocked_u8,
                kernel,
                iterations=1
            )

            blocked_inflated = blocked_inflated_u8.astype(bool, copy=False)
            costmap_bin = blocked_inflated_u8.astype(np.uint8, copy=False)

            cost = np.ones((H, W), dtype=np.float32)
            cost[blocked_inflated] = float(blocked_cost)

            if return_mode == "cost":
                return cost, blocked_inflated, None

            return costmap_bin, cost, blocked_inflated, None

        # -------------------------------------------------
        # Caminho pesado: EDT só quando realmente necessário
        # -------------------------------------------------
        from scipy.ndimage import distance_transform_edt

        free = ~blocked
        dist_m = distance_transform_edt(free, sampling=float(resolution))

        navigable = free & (dist_m >= req_m)
        costmap_bin = (~navigable).astype(np.uint8)

        dist_cells = (dist_m / float(resolution)).astype(np.float32, copy=False)

        if return_mode == "binary":
            return costmap_bin, blocked, dist_cells

        cost = np.ones((H, W), dtype=np.float32)
        cost[~navigable] = float(blocked_cost)

        if unknown_is_costly_free:
            m = unknown & navigable
            if np.any(m):
                cost[m] *= float(unknown_cost)

        if use_clearance_cost:
            m = navigable
            if np.any(m):
                sigma = max(1e-3, float(clear_sigma_m))
                clr = dist_m[m] - req_m
                clr = np.maximum(clr, 0.0)
                cost[m] += float(clear_w) * np.exp(-clr / sigma).astype(np.float32, copy=False)

        if return_mode == "cost":
            return cost, blocked, dist_cells

        return costmap_bin, cost, blocked, dist_cells    
    
    def update(
        self,
        pose: Tuple[float, float, float],
        lidarscan=None,
        max_range: float = 8.0,
        # robustez / estética
        min_range: float = 0.06,
        hit_margin_m: Optional[float] = 0.15,
        free_trunc_m: Optional[float] = 0.1,
        ray_step_cells: int = 1,
        max_rays_per_update: Optional[int] = 240,
        # inflação (online) — aplicada no STATIC quando hit confirmado
        inflation_radius_m: float = 0.15,
        inflation_hit_scale: float = 0.15,
        # proteção adicional
        protect_occupied: bool = True,
        ignore_zero_ranges: bool = True,
        # parado / andando
        stationary: Optional[bool] = None,
    ):
        if lidarscan is None:
            lidarscan = getattr(self, "lidarscan", None)
        if lidarscan is None:
            return

        scan = np.asarray(lidarscan, dtype=np.float32)
        if scan.ndim != 2 or scan.shape[1] < 2 or scan.size == 0:
            return

        # dt
        now = time.perf_counter()
        if self._last_update_ts is None:
            dt_s = 0.10
            dt_ms = 100.0
        else:
            dt_s = float(now - self._last_update_ts)
            dt_s = max(0.001, min(0.5, dt_s))
            dt_ms = dt_s * 1000.0
        self._last_update_ts = now

        if self.enable_xiaomi_layers:
            self._ensure_temporal_buffers()

        stationary = True if (stationary is None) else bool(stationary)

        # -----------------------------
        # políticas: qualidade vs performance
        # -----------------------------
        step_free = max(1, int(ray_step_cells))
        miss_accept_stride = 1
        max_free_cells = None

        # andando: FREE mais fraco
        moving_miss_scale = 0.35
        moving_hit_scale = 1.10

        # parado: FREE forte
        miss_mul = 1.0 if stationary else float(moving_miss_scale)

        # pose
        x0, y0, th = float(pose[0]), float(pose[1]), float(pose[2])
        th = float(th) + float(getattr(self, "map_yaw_offset_rad", 0.0))

        # origem lidar
        try:
            xL0, yL0 = self.tf.body_to_world(
                float(self.tf.lidar_x), float(self.tf.lidar_y), (x0, y0, th)
            )
        except Exception:
            xL0, yL0 = x0, y0

        rL0, cL0 = self.tf.meters_to_cell(xL0, yL0)
        if not self._is_valid_rc(rL0, cL0):
            return

        # parse scan
        ang_all = scan[:, 0].astype(np.float64, copy=False)
        rng_all = scan[:, 1].astype(np.float64, copy=False)

        ang_ok = np.isfinite(ang_all)
        if not np.any(ang_ok):
            return

        ang_deg = np.mod(ang_all[ang_ok], 360.0)
        rng_m = rng_all[ang_ok]

        rng_finite = np.isfinite(rng_m)
        if ignore_zero_ranges:
            rng_valid = rng_finite & (rng_m > 0.0)
        else:
            rng_valid = rng_finite
        rng_valid &= (rng_m >= 0.0)

        # downsample com PHASE
        if max_rays_per_update is not None and len(rng_m) > int(max_rays_per_update):
            step = int(np.ceil(len(rng_m) / float(max_rays_per_update)))
            step = max(1, step)
            phase = int(self.update_count % step)
            ang_deg = ang_deg[phase::step]
            rng_m = rng_m[phase::step]
            rng_valid = rng_valid[phase::step]

        # scan-matching leve
        self.update_count += 1
        if self.enable_xiaomi_layers and self.enable_scan_matching and (self.update_count % self.sm_every_n_updates == 0):
            m_sm = (
                rng_valid
                & (rng_m >= float(min_range))
                & (rng_m < (float(max_range) - float(hit_margin_m or 0.0)))
            )
            if np.any(m_sm):
                x0, y0, th = self.refine_pose_by_scan_match(
                    (x0, y0, th), ang_deg[m_sm], rng_m[m_sm], max_range
                )
                try:
                    xL0, yL0 = self.tf.body_to_world(
                        float(self.tf.lidar_x), float(self.tf.lidar_y), (x0, y0, th)
                    )
                except Exception:
                    xL0, yL0 = x0, y0
                rL0, cL0 = self.tf.meters_to_cell(xL0, yL0)
                if not self._is_valid_rc(rL0, cL0):
                    return

        cell_m = float(self.resolution)
        if hit_margin_m is None:
            hit_margin_m = max(0.08, 3.0 * cell_m)
        if free_trunc_m is None:
            free_trunc_m = max(0.08, 3.0 * cell_m)

        infl_offsets = self._get_inflation_offsets(float(inflation_radius_m), cell_m)

        static = self.grid
        lo_min = self.min_log_odds
        lo_max = self.max_log_odds

        add_miss = float(self.lo_gain * self.miss_gain * self.log_odds_miss)
        add_hit  = float(self.lo_gain * self.log_odds_hit)
        add_infl = float(inflation_hit_scale) * add_hit

        # Dynamic decay
        dyn = self.dynamic_grid
        if self.enable_xiaomi_layers and dyn is not None:
            decay = float(self.dyn_decay_per_s) * dt_s
            if decay > 0.0:
                dyn *= np.float32(max(0.0, 1.0 - decay))

        # Proteção de MISS
        protect_static = bool(protect_occupied) or bool(self.protect_static_occupied)
        if protect_static:
            strong_occ_thr = 0.90 * float(self.max_log_odds)

            def miss_scale(rr: int, cc: int) -> float:
                return 0.25 if float(static[rr, cc]) >= strong_occ_thr else 1.0
        else:
            def miss_scale(rr: int, cc: int) -> float:
                return 1.0

        # HIT splat 3x3
        splat = [
            (0, 0), (1, 0), (-1, 0), (0, 1), (0, -1),
            (1, 1), (1, -1), (-1, 1), (-1, -1)
        ]

        # FREE splat leve
        free_splat = [
            (0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)
        ]
        self._static_dirty = False
        self._dynamic_dirty = False
        for ang_i, d, v in zip(ang_deg, rng_m, rng_valid):
            self.total_rays += 1
            if not bool(v):
                continue

            d = float(d)

            # classifica hit/no-hit
            if d >= float(max_range):
                hit = False
                d = float(max_range)
            else:
                hit = (d < (float(max_range) - float(hit_margin_m)))

            # ignora muito perto
            if d < float(min_range):
                continue

            # -------------------------
            # 1) FREE (MISS)
            # -------------------------
            if miss_mul > 0.0:
                if hit:
                    d_free = d - float(free_trunc_m)
                else:
                    d_free = float(max_range)

                if d_free < 0.0:
                    d_free = 0.0

                try:
                    x_free, y_free = self.tf.ray_end_world((x0, y0, th), float(ang_i), float(d_free))
                except Exception:
                    a = th + math.radians(float(ang_i))
                    x_free = xL0 + float(d_free) * math.cos(a)
                    y_free = yL0 + float(d_free) * math.sin(a)

                r_free, c_free = self.tf.meters_to_cell(x_free, y_free)
                cells_free = self._bresenham_rc(rL0, cL0, r_free, c_free)

                if cells_free:
                    if (max_free_cells is not None) and (len(cells_free) > int(max_free_cells)):
                        cells_free = cells_free[:int(max_free_cells)]

                    for k, (rr, cc) in enumerate(cells_free[1::step_free]):
                        if not (0 <= rr < self.height and 0 <= cc < self.width):
                            continue

                        if self.enable_xiaomi_layers and (k % miss_accept_stride) != 0:
                            continue

                        for dr, dc in free_splat:
                            rrf = rr + dr
                            ccf = cc + dc
                            if not (0 <= rrf < self.height and 0 <= ccf < self.width):
                                continue

                            self.observed_mask[rrf, ccf] = True
                            dm = (add_miss * miss_mul) * miss_scale(rrf, ccf)

                            if self.enable_xiaomi_layers:
                                if self._temporal_accept(rrf, ccf, 0, dt_ms):
                                    self._clamp_add(static, rrf, ccf, dm, lo_min, lo_max)
                            else:
                                self._clamp_add(static, rrf, ccf, dm, lo_min, lo_max)

            # -------------------------
            # 2) HIT (ocupado)
            # -------------------------
            if hit:
                try:
                    x_hit, y_hit = self.tf.ray_end_world((x0, y0, th), float(ang_i), float(d))
                except Exception:
                    a = th + math.radians(float(ang_i))
                    x_hit = xL0 + float(d) * math.cos(a)
                    y_hit = yL0 + float(d) * math.sin(a)

                r1, c1 = self.tf.meters_to_cell(x_hit, y_hit)
                if 0 <= r1 < self.height and 0 <= c1 < self.width:
                    self.observed_mask[r1, c1] = True
                    for dr, dc in splat:
                        rr = r1 + dr
                        cc = c1 + dc
                        if 0 <= rr < self.height and 0 <= cc < self.width:
                            self.observed_mask[rr, cc] = True

                    # dynamic: sempre
                    if self.enable_xiaomi_layers and dyn is not None:
                        self._dynamic_dirty = True
                        dyn_lo_min = -float(self.dyn_max_abs_lo)
                        dyn_lo_max = +float(self.dyn_max_abs_lo)
                        dyn_gain = add_hit * float(self.dyn_hit_gain_scale) * float(moving_hit_scale)
                        for dr, dc in splat:
                            rr = r1 + dr
                            cc = c1 + dc
                            if 0 <= rr < self.height and 0 <= cc < self.width:
                                w = 1.0 if (dr == 0 and dc == 0) else 0.45
                                self._clamp_add(dyn, rr, cc, dyn_gain * w, dyn_lo_min, dyn_lo_max)

                    # static
                    self._static_dirty = True

                    if self.enable_xiaomi_layers:

                        if stationary:
                            if self._temporal_accept(r1, c1, 1, dt_ms):
                                self._clamp_add(static, r1, c1, add_hit, lo_min, lo_max)
                                if infl_offsets is not None:
                                    for dr, dc in infl_offsets:
                                        rr = r1 + dr
                                        cc = c1 + dc
                                        if 0 <= rr < self.height and 0 <= cc < self.width:
                                            self._clamp_add(static, rr, cc, add_infl, lo_min, lo_max)
                        else:
                            pre = 0.15 * add_hit
                            for dr, dc in splat:
                                rr = r1 + dr
                                cc = c1 + dc
                                if 0 <= rr < self.height and 0 <= cc < self.width:
                                    w = 1.0 if (dr == 0 and dc == 0) else 0.35
                                    self._clamp_add(static, rr, cc, pre * w, lo_min, lo_max)
                    else:
                        for dr, dc in splat:
                            rr = r1 + dr
                            cc = c1 + dc
                            if 0 <= rr < self.height and 0 <= cc < self.width:
                                w = 1.0 if (dr == 0 and dc == 0) else 0.45
                                self._clamp_add(static, rr, cc, add_hit * w, lo_min, lo_max)
                        if infl_offsets is not None:
                            for dr, dc in infl_offsets:
                                rr = r1 + dr
                                cc = c1 + dc
                                if 0 <= rr < self.height and 0 <= cc < self.width:
                                    self._clamp_add(static, rr, cc, add_infl, lo_min, lo_max)
        changed = False

        # sempre que alterar static ou dynamic:
        changed = True
        self._static_dirty = True
        self._dynamic_dirty = True
        if changed:
            self._rebuild_probability_and_occ_caches()
            
    # =========================================================================
    # Rendering (RGB)
    # =========================================================================
    def render_occupancy_rgb(
        self,
        unknown_is_free: bool = False,
        show_dynamic: bool = True,
        use_combined_for_base: bool = False,
    ) -> np.ndarray:
        occ_base = self.get_occupancy_grid(unknown_is_free=unknown_is_free, use_combined=use_combined_for_base)

        img = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        img[occ_base == 0] = (30, 144, 255)
        img[occ_base == 1] = (255, 64, 64)

        if show_dynamic and self.enable_xiaomi_layers and self.dynamic_grid is not None:
            p_dyn = self.get_probability_grid_dynamic()
            if p_dyn is not None:
                occ_dyn = np.full(p_dyn.shape, -1, dtype=np.int8)
                occ_dyn[p_dyn >= self.occupied_threshold] = 1
                occ_dyn[p_dyn <= self.free_threshold] = 0
                if unknown_is_free:
                    occ_dyn[occ_dyn == -1] = 0

                dyn_occ_color = (255, 140, 140)
                dyn_free_color = (120, 200, 255)

                img[occ_dyn == 1] = dyn_occ_color
                # img[occ_dyn == 0] = dyn_free_color

        return img

    def debug_render_occ_window(
        self,
        win_name="OCCUPANCY_DEBUG",
        scale=3,
        unknown_is_free=False,
        show_dynamic=True,
        use_combined_for_base=False
    ):
        img = self.render_occupancy_rgb(
            unknown_is_free=unknown_is_free,
            show_dynamic=show_dynamic,
            use_combined_for_base=use_combined_for_base
        )

        if scale != 1:
            img = cv2.resize(
                img,
                (img.shape[1] * scale, img.shape[0] * scale),
                interpolation=cv2.INTER_NEAREST
            )

        cv2.imshow(win_name, img)
        cv2.waitKey(1)

    def set_map_yaw_offset(self, yaw_or_theta_rad: float) -> None:
        self.map_yaw_offset_rad = wrap_pi(float(yaw_or_theta_rad))

    def imu_theta_to_map_theta(self, theta_imu_rad: float) -> float:
        return wrap_pi(float(theta_imu_rad) - float(self.map_yaw_offset_rad))

    # -----------------------------
    # Save/Load
    # -----------------------------
    def save_map(self, folder: str = "/home/pi/RaspBot_V1.1/maps", name: str = "map") -> str:
        out_dir = Path(folder)
        out_dir.mkdir(parents=True, exist_ok=True)

        npz_path = out_dir / f"{name}.npz"
        meta_path = out_dir / f"{name}.json"

        arr = {"grid": self.grid.astype(np.float32)}
        if self.enable_xiaomi_layers and self.dynamic_grid is not None:
            arr["dynamic_grid"] = self.dynamic_grid.astype(np.float32)

        np.savez_compressed(npz_path, **arr)

        meta = {
            "version": 1,
            "timestamp": time.time(),
            "grid_w": int(self.width),
            "grid_h": int(self.height),
            "grid_res_m": float(self.resolution),
            "map_yaw_offset_rad": float(getattr(self, "map_yaw_offset_rad", 0.0)),
            "occupied_threshold": float(self.occupied_threshold),
            "free_threshold": float(self.free_threshold),
            "min_log_odds": float(self.min_log_odds),
            "max_log_odds": float(self.max_log_odds),
            "lidar_x": float(getattr(self.tf, "lidar_x", 0.0)),
            "lidar_y": float(getattr(self.tf, "lidar_y", 0.0)),
        }
        meta_path.write_text(json.dumps(meta, indent=2))
        return str(npz_path)

    def load_map(self, folder: str = "/home/pi/RaspBot_V1.1/maps", name: str = "map") -> bool:
        in_dir = Path(folder)
        npz_path = in_dir / f"{name}.npz"
        meta_path = in_dir / f"{name}.json"
        if not npz_path.exists():
            return False

        data = np.load(npz_path, allow_pickle=False)
        grid = data.get("grid", None)
        if grid is None:
            return False

        grid = np.asarray(grid, dtype=np.float32)
        if grid.shape != (self.height, self.width):
            print(f"[MAP] shape mismatch file={grid.shape} expected={(self.height, self.width)}")
            return False

        self.grid[:, :] = grid

        if self.enable_xiaomi_layers and self.dynamic_grid is not None:
            dyn = data.get("dynamic_grid", None)
            if dyn is not None:
                dyn = np.asarray(dyn, dtype=np.float32)
                if dyn.shape == self.dynamic_grid.shape:
                    self.dynamic_grid[:, :] = dyn

        if meta_path.exists():
            try:
                meta = json.loads(meta_path.read_text())
                self.map_yaw_offset_rad = float(meta.get("map_yaw_offset_rad", 0.0))
            except Exception:
                pass

        print(f"[MAP] loaded {npz_path} yaw_offset_rad={getattr(self, 'map_yaw_offset_rad', 0.0):+.3f}")
        return True

    # =========================================================================
    # Stats (opcional)
    # =========================================================================
    def get_statistics(self) -> dict:
        occ = self.get_occupancy_grid()
        unknown = int(np.sum(occ == -1))
        free = int(np.sum(occ == 0))
        occupied = int(np.sum(occ == 1))
        total = int(occ.size)
        explored = total - unknown
        explored_pct = 100.0 * (explored / max(1, total))
        return {
            "update_count": int(self.update_count),
            "total_rays": int(self.total_rays),
            "explored_percentage": float(explored_pct),
            "unknown_cells": unknown,
            "free_cells": free,
            "occupied_cells": occupied,
            "scan_matching": bool(self.enable_scan_matching),
            "layers": ("static+dynamic" if self.enable_xiaomi_layers else "static"),
        }

    # =========================================================================
    # Calibration glue (mantido)
    # =========================================================================
    def calupdate(self, cfg_new):
        mapper_cfg = cfg_new.Mapper

        self.prob_hit = float(mapper_cfg.prob_hit)
        self.prob_miss = float(mapper_cfg.prob_miss)
        self.occupied_threshold = float(mapper_cfg.occupied_threshold)
        self.free_threshold = float(mapper_cfg.free_threshold)
        self.min_log_odds = float(mapper_cfg.min_log_odds)
        self.max_log_odds = float(mapper_cfg.max_log_odds)

        # log-odds incrementos
        self.log_odds_hit = float(np.log(self.prob_hit / (1.0 - self.prob_hit)))
        self.log_odds_miss = float(np.log(self.prob_miss / (1.0 - self.prob_miss)))

        self.lo_gain = float(mapper_cfg.lo_gain)
        self.miss_gain = float(mapper_cfg.miss_gain)

        self.enable_xiaomi_layers = bool(mapper_cfg.enable_xiaomi_layers)

        # reset stats (como era)
        self.update_count = 0
        self.total_rays = 0

        # temporal hysteresis config
        self.confirm_occ_ms = float(mapper_cfg.confirm_occ_ms)
        self.confirm_free_ms = float(mapper_cfg.confirm_free_ms)
        self.switch_free_to_occ_ms = float(mapper_cfg.switch_free_to_occ_ms)
        self.switch_occ_to_free_ms = float(mapper_cfg.switch_occ_to_free_ms)

        self.lo_occ_thr = float(mapper_cfg.lo_occ_thr_frac) * float(self.max_log_odds)
        self.lo_free_thr = float(mapper_cfg.lo_free_thr_frac) * float(self.max_log_odds)

        self.protect_static_occupied = bool(mapper_cfg.protect_static_occupied)

        # dynamic config
        self.dyn_hit_gain_scale = float(mapper_cfg.dyn_hit_gain_scale)
        self.dyn_decay_per_s = float(mapper_cfg.dyn_decay_per_s)
        self.dyn_max_abs_lo = float(mapper_cfg.dyn_max_abs_lo)

        # scan-matching config
        self.enable_scan_matching = bool(mapper_cfg.enable_scan_matching)
        self.sm_dx_m = float(mapper_cfg.sm_dx_m)
        self.sm_dy_m = float(mapper_cfg.sm_dy_m)
        self.sm_dtheta_deg = float(mapper_cfg.sm_dtheta_deg)
        self.sm_grid_step_m = float(cfg_new.SLAM2.grid_res_m)
        self.sm_step_deg = float(mapper_cfg.sm_step_deg)
        self.sm_max_points = int(mapper_cfg.sm_max_points)
        self.sm_hit_margin_m = float(mapper_cfg.sm_hit_margin_m)
        self.sm_min_lo_reward = float(mapper_cfg.sm_min_lo_reward)
        self.sm_every_n_updates = max(1, int(mapper_cfg.sm_every_n_updates))

        # garante buffers se layers habilitado
        if self.enable_xiaomi_layers:
            self._ensure_temporal_buffers()
            if self.dynamic_grid is None:
                self.dynamic_grid = np.zeros((self.height, self.width), dtype=np.float32)
        else:
            self.dynamic_grid = None
            self._temporal_ready = False
            self._occ_ms = None
            self._free_ms = None

    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new
        self.calupdate(cfg_new)
