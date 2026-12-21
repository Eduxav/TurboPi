#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
ModernMapLocalizer V4
---------------------

Objetivo:
- Raspberry Pi 5
- loop de pose ~10 Hz
- funcionar SEM IMU
- evitar drift parado
- yaw rápido por scan-to-scan
- x/y + correção angular lenta pelo mapa
- likelihood field atualizado fora do caminho crítico

Arquitetura:
    motion prior (pose_pred)
          |
          +--> detecção de repouso: comando + estabilidade do LiDAR
          |
          +--> yaw relativo scan-to-scan (rápido)
          |
          +--> busca local XY no likelihood field
          |
          +--> micro-correção absoluta de yaw pelo mapa somente em movimento
          |
          '--> recovery amplo somente quando perdido

A assinatura pública match_pose() permanece compatível.
"""

import math
import time
import threading
from typing import Tuple, Optional

import numpy as np

try:
    from scipy.ndimage import distance_transform_edt
except Exception:
    distance_transform_edt = None

try:
    from scipy.spatial import cKDTree
except Exception:
    cKDTree = None


def wrap_pi(a: float) -> float:
    return float(math.atan2(math.sin(float(a)), math.cos(float(a))))


class ModernMapLocalizer:
    def __init__(
        self,
        mapper,
        max_points: int = 180,
        min_range: float = 0.15,
        hit_margin_m: float = 0.15,
        match_max_range_m: float = 3.5,

        sigma_m: float = 0.10,
        unknown_weight: float = 0.18,
        free_weight: float = 0.55,

        # Mantidos por compatibilidade. O TRACK V4 não usa grade 3-DoF pesada.
        coarse_dx_m: float = 0.15,
        coarse_dy_m: float = 0.15,
        coarse_step_m: float = 0.10,
        mid_dx_m: float = 0.10,
        mid_dy_m: float = 0.10,
        mid_step_m: float = 0.05,
        fine_dx_m: float = 0.05,
        fine_dy_m: float = 0.05,
        fine_step_m: float = 0.025,
        theta_candidates_deg: float = 0.0,
        theta_step_deg: float = 0.5,
        allow_theta_correction_default: bool = True,
        lidar_yaw_scale=1.65,

        refine_iters: int = 3,

        q_min_apply: float = 0.1,
        max_corr_per_frame_m: float = 0.08,
        max_yaw_corr_deg: float = 20.0,

        min_axis_observability: float = 0.15,
        degenerate_axis_gain: float = 0.25,

        use_lidar_yaw_deg: bool = True,
        match_gain_fwd: float = 1.0,
        match_gain_lat: float = 1.0,
        match_gain_yaw: float = 1.0,

        debug: bool = False,
        debug_every: int = 1,

        # ---------------- V4 / PERFORMANCE ----------------
        field_refresh_period_s: float = 0.50,
        track_points: int = 96,
        recovery_points: int = 64,

        # ---------------- STATIONARY SEM IMU ----------------
        stationary_v_cmps: float = 0.6,
        stationary_w_rps: float = 0.1,
        stationary_scan_median_m: float = 0.012,
        stationary_scan_p90_m: float = 0.035,
        stationary_confirm_frames: int = 3,

        # ---------------- SCAN-TO-SCAN YAW ----------------
        yaw_track_window_deg: float = 15.0,
        yaw_track_step_deg: float = 1.0,
        yaw_fine_window_deg: float = 2.0,
        yaw_fine_step_deg: float = 0.2,
        yaw_nn_gate_m: float = 0.30,
        yaw_min_pairs: int = 40,
        yaw_conf_good_margin_m: float = 0.010,

        # ---------------- MAP TRACK ----------------
        xy_track_window_m: float = 0.05,
        xy_track_step_m: float = 0.025,
        xy_fine_window_m: float = 0.015,
        xy_fine_step_m: float = 0.015,

        map_yaw_window_deg: float = 1.0,
        map_yaw_step_deg: float = 0.5,
        map_yaw_gain: float = 0.2,

        # ---------------- RECOVERY ----------------
        recovery_q_threshold: float = 0.25,
        recovery_lost_frames: int = 3,
        recovery_period_s: float = 0.60,
        recovery_yaw_window_deg: float = 18.0,
        recovery_yaw_step_deg: float = 2.0,
        recovery_xy_window_m: float = 0.18,
        recovery_xy_step_m: float = 0.06,
    ):
        self.m = mapper

        self.max_points = int(max_points)
        self.min_range = float(min_range)
        self.hit_margin_m = float(hit_margin_m)
        self.match_max_range_m = float(match_max_range_m)

        self.sigma_m = float(sigma_m)
        self.unknown_weight = float(unknown_weight)
        self.free_weight = float(free_weight)

        self.coarse_dx_m = float(coarse_dx_m)
        self.coarse_dy_m = float(coarse_dy_m)
        self.coarse_step_m = float(coarse_step_m)
        self.mid_dx_m = float(mid_dx_m)
        self.mid_dy_m = float(mid_dy_m)
        self.mid_step_m = float(mid_step_m)
        self.fine_dx_m = float(fine_dx_m)
        self.fine_dy_m = float(fine_dy_m)
        self.fine_step_m = float(fine_step_m)
        self.theta_candidates_deg = float(theta_candidates_deg)
        self.theta_step_deg = float(theta_step_deg)

        self.allow_theta_correction_default = bool(allow_theta_correction_default)
        self.refine_iters = max(1, int(refine_iters))

        self.q_min_apply = float(q_min_apply)
        self.max_corr_per_frame_m = float(max_corr_per_frame_m)
        self.max_yaw_corr_deg = float(max_yaw_corr_deg)

        self.min_axis_observability = float(min_axis_observability)
        self.degenerate_axis_gain = float(degenerate_axis_gain)

        self.use_lidar_yaw_deg = bool(use_lidar_yaw_deg)
        self.match_gain_fwd = float(match_gain_fwd)
        self.match_gain_lat = float(match_gain_lat)
        self.match_gain_yaw = float(match_gain_yaw)
        self.lidar_yaw_scale = float(lidar_yaw_scale)

        self.debug = bool(debug)
        self.debug_every = max(1, int(debug_every))
        self._dbg_i = 0

        # performance / field
        self.field_refresh_period_s = max(0.20, float(field_refresh_period_s))
        self.track_points = max(48, int(track_points))
        self.recovery_points = max(36, int(recovery_points))

        # stationary
        self.stationary_v_cmps = float(stationary_v_cmps)
        self.stationary_w_rps = float(stationary_w_rps)
        self.stationary_scan_median_m = float(stationary_scan_median_m)
        self.stationary_scan_p90_m = float(stationary_scan_p90_m)
        self.stationary_confirm_frames = max(1, int(stationary_confirm_frames))

        # yaw scan-to-scan
        self.yaw_track_window_deg = float(yaw_track_window_deg)
        self.yaw_track_step_deg = max(0.25, float(yaw_track_step_deg))
        self.yaw_fine_window_deg = float(yaw_fine_window_deg)
        self.yaw_fine_step_deg = max(0.05, float(yaw_fine_step_deg))
        self.yaw_nn_gate_m = float(yaw_nn_gate_m)
        self.yaw_min_pairs = max(12, int(yaw_min_pairs))
        self.yaw_conf_good_margin_m = float(yaw_conf_good_margin_m)

        # map tracking
        self.xy_track_window_m = float(xy_track_window_m)
        self.xy_track_step_m = float(xy_track_step_m)
        self.xy_fine_window_m = float(xy_fine_window_m)
        self.xy_fine_step_m = float(xy_fine_step_m)

        self.map_yaw_window_deg = float(map_yaw_window_deg)
        self.map_yaw_step_deg = max(0.10, float(map_yaw_step_deg))
        self.map_yaw_gain = float(np.clip(map_yaw_gain, 0.0, 1.0))

        # recovery
        self.recovery_q_threshold = float(recovery_q_threshold)
        self.recovery_lost_frames = max(1, int(recovery_lost_frames))
        self.recovery_period_s = max(0.30, float(recovery_period_s))
        self.recovery_yaw_window_deg = float(recovery_yaw_window_deg)
        self.recovery_yaw_step_deg = max(0.5, float(recovery_yaw_step_deg))
        self.recovery_xy_window_m = float(recovery_xy_window_m)
        self.recovery_xy_step_m = float(recovery_xy_step_m)

        # motion hint: NÃO depende de IMU
        self._cmd_vx_cmps = 0.0
        self._cmd_vy_cmps = 0.0
        self._cmd_w_rps = 0.0

        # state
        self._prev_scan_xy = None
        self._prev_scan_tree = None
        self._prev_pose_out = None
        self._prev_match_t = None
        self._stationary_count = 0
        self._lost_count = 0
        self._last_recovery_t = -1e9

        # field cache compartilhado
        self._field_lock = threading.Lock()
        self._field_cache = None
        self._field_cache_seq = None
        self._field_build_ms = 0.0
        self._last_good_occ = None

        # worker de likelihood field
        self._stop_evt = threading.Event()
        self._field_thread = threading.Thread(
            target=self._field_worker,
            name="LocalizerField",
            daemon=True,
        )
        self._field_thread.start()

    # ==============================================================
    # Public API
    # ==============================================================

    def close(self):
        self._stop_evt.set()

    def set_motion_hint(
        self,
        vx_cmps: float = 0.0,
        vy_cmps: float = 0.0,
        w_rps: float = 0.0,
        **kwargs,
    ):
        """
        Somente comandos/modelo de movimento.
        NÃO recebe stationary da IMU.
        """
        self._cmd_vx_cmps = float(vx_cmps)
        self._cmd_vy_cmps = float(vy_cmps)
        self._cmd_w_rps = float(w_rps)

    # ==============================================================
    # Debug
    # ==============================================================

    def _should_debug(self) -> bool:
        if not self.debug:
            return False
        self._dbg_i += 1
        return (self._dbg_i % self.debug_every) == 0

    # ==============================================================
    # Map / field cache
    # ==============================================================
    def _relocalize_yaw_on_map(
        self,
        pose,
        ang_rad,
        rng,
        field_pack,
        window_deg=15.0,
    ):
        x, y, th = pose

        best_th = th
        best_score, _ = self._score_pose_fast(
            pose,
            ang_rad,
            rng,
            field_pack
        )

        # coarse
        for ddeg in np.arange(
            -window_deg,
            +window_deg + 0.001,
            1.0
        ):
            th_test = wrap_pi(
                th + math.radians(float(ddeg))
            )

            p = (
                x,
                y,
                th_test
            )

            score, _ = self._score_pose_fast(
                p,
                ang_rad,
                rng,
                field_pack
            )

            if score > best_score:
                best_score = score
                best_th = th_test

        # fine
        center = best_th

        best_th_fine = center
        best_score_fine = best_score

        for ddeg in np.arange(
            -1.0,
            +1.001,
            0.1
        ):
            th_test = wrap_pi(
                center + math.radians(float(ddeg))
            )

            p = (
                x,
                y,
                th_test
            )

            score, _ = self._score_pose_fast(
                p,
                ang_rad,
                rng,
                field_pack
            )

            if score > best_score_fine:
                best_score_fine = score
                best_th_fine = th_test

        return (
            best_th_fine,
            best_score_fine
        )
    def _get_grid_params(self):
        tf = self.m.tf
        res = float(getattr(tf, "grid_res_m", 0.05) or 0.05)
        W = int(getattr(tf, "grid_w", 0) or 0)
        H = int(getattr(tf, "grid_h", 0) or 0)
        return res, W, H

    def _meters_to_cell_float(self, x_m, y_m):
        res, W, H = self._get_grid_params()
        if W <= 0 or H <= 0:
            with self._field_lock:
                fc = self._field_cache
            if fc is not None:
                H, W = fc["occ"].shape
            else:
                return None, None

        c0 = W * 0.5
        r0 = H * 0.5
        c = c0 + np.asarray(x_m, dtype=np.float32) / res
        r = r0 - np.asarray(y_m, dtype=np.float32) / res
        return r, c

    def _get_occ_grid_worker(self):
        occ = self.m.get_occupancy_grid(
            unknown_is_free=False,
            use_combined=True,
        )
        occ = np.asarray(occ, dtype=np.int8)

        occ_cells = int(np.count_nonzero(occ == 1))
        if occ_cells <= 0 and self._last_good_occ is not None:
            return self._last_good_occ.copy()

        if occ_cells > 0:
            self._last_good_occ = occ.copy()

        return occ

    def _build_field_from_occ(self, occ):
        t0 = time.perf_counter()

        res, _, _ = self._get_grid_params()
        occ_mask = occ == 1
        free_mask = occ == 0
        unk_mask = occ < 0

        occ_count = int(np.count_nonzero(occ_mask))

        if occ_count <= 0:
            return None

        if distance_transform_edt is None:
            # fallback simples; sem scipy a qualidade cai bastante
            dist_m = np.full(occ.shape, 9.99, dtype=np.float32)
            dist_m[occ_mask] = 0.0
        else:
            dist_m = (
                distance_transform_edt(~occ_mask).astype(np.float32)
                * float(res)
            )

        sigma = max(0.03, self.sigma_m)
        likelihood = np.exp(
            -0.5 * (dist_m / sigma) ** 2
        ).astype(np.float32)

        weight = np.ones_like(likelihood, dtype=np.float32)
        weight[unk_mask] = self.unknown_weight
        weight[free_mask] = self.free_weight
        weight[occ_mask] = 1.0

        score_field = likelihood * weight

        build_ms = (time.perf_counter() - t0) * 1000.0

        return {
            "occ": occ,
            "score": score_field,
            "dist_m": dist_m,
            "occ_count": occ_count,
            "free_count": int(np.count_nonzero(free_mask)),
            "unk_count": int(np.count_nonzero(unk_mask)),
            "build_ms": build_ms,
        }

    def _field_worker(self):
        """
        Recalcula o likelihood field fora do PosLoop.

        map_update_seq é checado ANTES de chamar get_occupancy_grid().
        Mesmo que o mapa mude a 10 Hz, o field é limitado por
        field_refresh_period_s.
        """
        last_build_t = -1e9

        while not self._stop_evt.is_set():
            try:
                now = time.perf_counter()
                seq = int(getattr(self.m, "map_update_seq", 0))

                with self._field_lock:
                    cache_exists = self._field_cache is not None
                    old_seq = self._field_cache_seq

                need = (
                    not cache_exists
                    or (
                        seq != old_seq
                        and (now - last_build_t) >= self.field_refresh_period_s
                    )
                )

                if need:
                    occ = self._get_occ_grid_worker()
                    field = self._build_field_from_occ(occ)

                    if field is not None:
                        with self._field_lock:
                            self._field_cache = field
                            self._field_cache_seq = seq
                            self._field_build_ms = float(field["build_ms"])
                        last_build_t = now

            except Exception as e:
                if self.debug:
                    print("[LOC_FIELD_ERR]", repr(e))

            self._stop_evt.wait(0.05)

    def _field_snapshot(self):
        with self._field_lock:
            return self._field_cache, self._field_build_ms

    # ==============================================================
    # Scan preparation
    # ==============================================================

    def _prepare_scan(self, scan_corr, max_range):
        if scan_corr is None:
            return None, None

        a = np.asarray(scan_corr, dtype=np.float32)
        if a.ndim != 2 or a.shape[1] < 2 or a.shape[0] < 20:
            return None, None

        ang = a[:, 0]
        rng = a[:, 1]

        valid = np.isfinite(ang) & np.isfinite(rng)
        valid &= rng >= self.min_range
        valid &= rng <= float(max_range)

        ang = ang[valid]
        rng = rng[valid]

        if rng.size < 20:
            return None, None

        if self.match_max_range_m > 0:
            lim = min(float(max_range), self.match_max_range_m)
            m = rng <= lim
            if np.count_nonzero(m) >= 20:
                ang = ang[m]
                rng = rng[m]

        gate = float(max_range) - self.hit_margin_m
        m = rng < gate
        if np.count_nonzero(m) >= 20:
            ang = ang[m]
            rng = rng[m]

        # distribuição angular uniforme
        if rng.size > self.max_points:
            idx = np.linspace(
                0, rng.size - 1, self.max_points
            ).astype(np.int32)
            ang = ang[idx]
            rng = rng[idx]

        return np.mod(ang, 360.0).astype(np.float32), rng.astype(np.float32)

    def _scan_xy_body(self, ang_deg, rng, max_points):
        if rng.size > max_points:
            idx = np.linspace(
                0, rng.size - 1, max_points
            ).astype(np.int32)
            ang_deg = ang_deg[idx]
            rng = rng[idx]

        lyaw_deg = (
            float(getattr(self.m.tf, "lidar_yaw_deg", 0.0))
            if self.use_lidar_yaw_deg
            else 0.0
        )

        a = np.deg2rad(
            ang_deg.astype(np.float32) + np.float32(lyaw_deg)
        )

        x = rng * np.cos(a)
        y = rng * np.sin(a)

        return np.column_stack((x, y)).astype(np.float32)

    # ==============================================================
    # Stationary SEM IMU
    # ==============================================================

    def _command_idle(self):
        return (
            abs(self._cmd_vx_cmps) <= self.stationary_v_cmps
            and abs(self._cmd_vy_cmps) <= self.stationary_v_cmps
            and abs(self._cmd_w_rps) <= self.stationary_w_rps
        )

    def _scan_change_metric(self, cur_xy):
        """
        Distância nearest-neighbor entre scan atual e anterior.
        Usada APENAS para decidir repouso físico.

        Retorna median e p90 em metros.
        """
        if (
            self._prev_scan_xy is None
            or self._prev_scan_xy.shape[0] < 20
            or cur_xy.shape[0] < 20
        ):
            return 999.0, 999.0

        if cKDTree is not None:
            tree = self._prev_scan_tree
            if tree is None:
                tree = cKDTree(self._prev_scan_xy)

            dist, _ = tree.query(
                cur_xy,
                k=1,
                workers=1,
            )
            dist = np.asarray(dist, dtype=np.float32)

        else:
            # fallback numpy, poucos pontos
            d2 = np.sum(
                (cur_xy[:, None, :] - self._prev_scan_xy[None, :, :]) ** 2,
                axis=2,
            )
            dist = np.sqrt(np.min(d2, axis=1))

        finite = np.isfinite(dist)
        if np.count_nonzero(finite) < 20:
            return 999.0, 999.0

        d = dist[finite]
        return float(np.median(d)), float(np.percentile(d, 90))

    def _is_stationary_without_imu(self, scan_med, scan_p90):
        scan_stable = (
            scan_med <= self.stationary_scan_median_m
            and scan_p90 <= self.stationary_scan_p90_m
        )

        if self._command_idle() and scan_stable:
            self._stationary_count += 1
        else:
            self._stationary_count = 0

        return self._stationary_count >= self.stationary_confirm_frames

    # ==============================================================
    # Fast yaw scan-to-scan
    # ==============================================================

    @staticmethod
    def _rotate_xy(points, angle_rad):
        c = math.cos(float(angle_rad))
        s = math.sin(float(angle_rad))

        out = np.empty_like(points)
        out[:, 0] = c * points[:, 0] - s * points[:, 1]
        out[:, 1] = s * points[:, 0] + c * points[:, 1]
        return out

    def _yaw_candidate_cost(self, cur_xy, dtheta_rad):
        """
        Rotaciona scan atual para o frame do scan anterior.
        O menor custo indica o delta de yaw do robô.
        """
        if self._prev_scan_xy is None:
            return 999.0, 0

        rot = self._rotate_xy(cur_xy, dtheta_rad)

        if cKDTree is not None:
            tree = self._prev_scan_tree
            if tree is None:
                tree = cKDTree(self._prev_scan_xy)

            dist, _ = tree.query(rot, k=1, workers=1)
        else:
            d2 = np.sum(
                (rot[:, None, :] - self._prev_scan_xy[None, :, :]) ** 2,
                axis=2,
            )
            dist = np.sqrt(np.min(d2, axis=1))

        dist = np.asarray(dist, dtype=np.float32)
        good = np.isfinite(dist) & (dist <= self.yaw_nn_gate_m)

        n = int(np.count_nonzero(good))
        if n < self.yaw_min_pairs:
            return 999.0, n

        d = dist[good]

        # trimmed robust cost
        if d.size >= 20:
            hi = np.percentile(d, 80)
            d = d[d <= hi]

        if d.size < self.yaw_min_pairs:
            return 999.0, int(d.size)

        return float(np.mean(d)), int(d.size)

    def _estimate_scan_yaw(self, cur_xy, prior_delta_rad):
        """
        Busca 1D barata de yaw.
        O prior vem do pose_pred/comando; LiDAR corrige em torno dele.
        """
        if self._prev_scan_xy is None:
            return float(prior_delta_rad), 0.0, 999.0

        center_deg = math.degrees(float(prior_delta_rad))

        coarse = np.arange(
            center_deg - self.yaw_track_window_deg,
            center_deg + self.yaw_track_window_deg + 1e-6,
            self.yaw_track_step_deg,
            dtype=np.float32,
        )

        results = []
        for deg in coarse:
            cost, pairs = self._yaw_candidate_cost(
                cur_xy,
                math.radians(float(deg)),
            )
            results.append((cost, float(deg), pairs))

        results.sort(key=lambda z: z[0])
        best_cost, best_deg, best_pairs = results[0]

        # refine subgrau
        fine = np.arange(
            best_deg - self.yaw_fine_window_deg,
            best_deg + self.yaw_fine_window_deg + 1e-9,
            self.yaw_fine_step_deg,
            dtype=np.float32,
        )

        fine_results = []
        for deg in fine:
            cost, pairs = self._yaw_candidate_cost(
                cur_xy,
                math.radians(float(deg)),
            )
            fine_results.append((cost, float(deg), pairs))

        fine_results.sort(key=lambda z: z[0])
        best_cost, best_deg, best_pairs = fine_results[0]

        second_cost = (
            fine_results[1][0]
            if len(fine_results) > 1
            else best_cost
        )

        margin = max(0.0, float(second_cost - best_cost))

        # confiança baseada em contraste + quantidade de pares
        pair_factor = min(
            1.0,
            best_pairs / max(float(self.yaw_min_pairs * 2), 1.0)
        )
        margin_factor = min(
            1.0,
            margin / max(self.yaw_conf_good_margin_m, 1e-6)
        )

        # custo absoluto também importa
        cost_factor = float(
            np.clip((0.12 - best_cost) / 0.10, 0.0, 1.0)
        )

        conf = float(
            np.clip(
                0.45 * pair_factor
                + 0.30 * margin_factor
                + 0.25 * cost_factor,
                0.0,
                1.0,
            )
        )

        # ----------------------------------------------------------
        # Calibração da amplitude angular do scan matcher
        # ----------------------------------------------------------

        delta_from_center_deg = best_deg - center_deg

        best_deg_cal = (
            center_deg
            + self.lidar_yaw_scale * delta_from_center_deg
        )

        return (
            math.radians(best_deg_cal),
            conf,
            float(best_cost),
        )
    # ==============================================================
    # Map scoring
    # ==============================================================

    def _project_hits(self, pose, ang_rad, rng):
        x, y, th = map(float, pose)

        tf = self.m.tf
        lx = float(getattr(tf, "lidar_x", 0.0))
        ly = float(getattr(tf, "lidar_y", 0.0))

        lyaw_deg = (
            float(getattr(tf, "lidar_yaw_deg", 0.0))
            if self.use_lidar_yaw_deg
            else 0.0
        )
        lyaw = math.radians(lyaw_deg)

        cth = math.cos(th)
        sth = math.sin(th)

        xL = x + cth * lx - sth * ly
        yL = y + sth * lx + cth * ly

        a = ang_rad + np.float32(th + lyaw)
        xh = np.float32(xL) + rng * np.cos(a)
        yh = np.float32(yL) + rng * np.sin(a)

        rr, cc = self._meters_to_cell_float(xh, yh)
        return rr, cc

    @staticmethod
    def _bilinear_sample(field, rr, cc, default=0.0):
        if rr is None or cc is None:
            return None, None

        H, W = field.shape

        rr = np.asarray(rr, dtype=np.float32)
        cc = np.asarray(cc, dtype=np.float32)

        ok = (
            (rr >= 0.0)
            & (rr < H - 1)
            & (cc >= 0.0)
            & (cc < W - 1)
        )

        if np.count_nonzero(ok) <= 0:
            return np.full(rr.shape, default, np.float32), ok

        r0 = np.floor(rr).astype(np.int32)
        c0 = np.floor(cc).astype(np.int32)

        r0c = np.clip(r0, 0, H - 2)
        c0c = np.clip(c0, 0, W - 2)

        dr = rr - r0
        dc = cc - c0

        v00 = field[r0c, c0c]
        v01 = field[r0c, c0c + 1]
        v10 = field[r0c + 1, c0c]
        v11 = field[r0c + 1, c0c + 1]

        v = (
            v00 * (1.0 - dr) * (1.0 - dc)
            + v01 * (1.0 - dr) * dc
            + v10 * dr * (1.0 - dc)
            + v11 * dr * dc
        )

        return np.where(ok, v, default).astype(np.float32), ok

    def _score_pose_fast(self, pose, ang_rad, rng, field_pack):
        rr, cc = self._project_hits(
            pose,
            ang_rad,
            rng,
        )

        vals, ok = self._bilinear_sample(
            field_pack["score"],
            rr,
            cc,
            default=0.0,
        )

        if vals is None or np.count_nonzero(ok) < 20:
            return -1e9, 0.0

        v = vals[ok]
        mean_score = float(np.mean(v))

        # p25 ajuda a rejeitar match em que só poucos pontos casam muito bem
        p25 = float(np.percentile(v, 25))
        score = 0.75 * mean_score + 0.25 * p25

        return float(score), mean_score

    def _xy_search(self, center_pose, ang_rad, rng, field_pack):
        x, y, th = map(float, center_pose)

        best = center_pose
        best_score, best_mean = self._score_pose_fast(
            best, ang_rad, rng, field_pack
        )

        # coarse 5x5 normalmente
        vals = np.arange(
            -self.xy_track_window_m,
            self.xy_track_window_m + 1e-9,
            self.xy_track_step_m,
            dtype=np.float32,
        )

        for dy in vals:
            for dx in vals:
                if abs(float(dx)) < 1e-12 and abs(float(dy)) < 1e-12:
                    continue

                p = (
                    x + float(dx),
                    y + float(dy),
                    th,
                )

                s, m = self._score_pose_fast(
                    p, ang_rad, rng, field_pack
                )

                if s > best_score:
                    best = p
                    best_score = s
                    best_mean = m

        # fine 3x3
        bx, by, bth = best

        vals2 = np.array(
            [
                -self.xy_fine_window_m,
                0.0,
                self.xy_fine_window_m,
            ],
            dtype=np.float32,
        )

        for dy in vals2:
            for dx in vals2:
                p = (
                    bx + float(dx),
                    by + float(dy),
                    bth,
                )

                s, m = self._score_pose_fast(
                    p, ang_rad, rng, field_pack
                )

                if s > best_score:
                    best = p
                    best_score = s
                    best_mean = m

        return best, float(best_score), float(best_mean)

    def _map_yaw_micro_search(
        self,
        center_pose,
        ang_rad,
        rng,
        field_pack,
        allow_theta,
    ):
        if not allow_theta or self.map_yaw_window_deg <= 0:
            s, m = self._score_pose_fast(
                center_pose, ang_rad, rng, field_pack
            )
            return center_pose, s, m, 0.0

        x, y, th = map(float, center_pose)

        base_score, base_mean = self._score_pose_fast(
            center_pose, ang_rad, rng, field_pack
        )

        best_pose = center_pose
        best_score = base_score
        best_mean = base_mean
        best_dth = 0.0

        ds = np.arange(
            -self.map_yaw_window_deg,
            self.map_yaw_window_deg + 1e-9,
            self.map_yaw_step_deg,
            dtype=np.float32,
        )

        for ddeg in ds:
            if abs(float(ddeg)) < 1e-9:
                continue

            p = (
                x,
                y,
                wrap_pi(th + math.radians(float(ddeg))),
            )

            s, m = self._score_pose_fast(
                p, ang_rad, rng, field_pack
            )

            if s > best_score:
                best_pose = p
                best_score = s
                best_mean = m
                best_dth = math.radians(float(ddeg))

        # map yaw é correção LENTA, não autoridade total
        corrected = (
            x,
            y,
            wrap_pi(th + self.map_yaw_gain * best_dth),
        )

        return corrected, float(best_score), float(best_mean), float(best_dth)

    # ==============================================================
    # Recovery
    # ==============================================================

    def _recovery(
        self,
        pose_seed,
        ang_rad,
        rng,
        field_pack,
        allow_theta,
    ):
        x0, y0, th0 = map(float, pose_seed)

        best = pose_seed
        best_score, best_mean = self._score_pose_fast(
            best, ang_rad, rng, field_pack
        )

        # 1) yaw-only
        if allow_theta:
            dths = np.arange(
                -self.recovery_yaw_window_deg,
                self.recovery_yaw_window_deg + 1e-9,
                self.recovery_yaw_step_deg,
                dtype=np.float32,
            )

            for ddeg in dths:
                p = (
                    x0,
                    y0,
                    wrap_pi(th0 + math.radians(float(ddeg))),
                )

                s, m = self._score_pose_fast(
                    p, ang_rad, rng, field_pack
                )

                if s > best_score:
                    best = p
                    best_score = s
                    best_mean = m

        # 2) XY-only
        bx, by, bth = best

        vals = np.arange(
            -self.recovery_xy_window_m,
            self.recovery_xy_window_m + 1e-9,
            self.recovery_xy_step_m,
            dtype=np.float32,
        )

        for dy in vals:
            for dx in vals:
                p = (
                    bx + float(dx),
                    by + float(dy),
                    bth,
                )

                s, m = self._score_pose_fast(
                    p, ang_rad, rng, field_pack
                )

                if s > best_score:
                    best = p
                    best_score = s
                    best_mean = m

        return best, float(best_score), float(best_mean)

    # ==============================================================
    # Main
    # ==============================================================

    def match_pose(
        self,
        pose_pred: Tuple[float, float, float],
        scan_corr,
        max_range: float,
        allow_theta_correction: Optional[bool] = None,
    ) -> Tuple[Tuple[float, float, float], float]:

        t0 = time.perf_counter()
        dbg = self._should_debug()

        if allow_theta_correction is None:
            allow_theta_correction = self.allow_theta_correction_default
        allow_theta_correction = bool(allow_theta_correction)

        x_pred, y_pred, th_pred = map(float, pose_pred)
        th_pred = wrap_pi(th_pred)
        pose_pred = (x_pred, y_pred, th_pred)

        ang_deg, rng = self._prepare_scan(
            scan_corr,
            max_range,
        )

        if ang_deg is None or rng is None:
            return pose_pred, 0.0

        field_pack, field_build_ms = self._field_snapshot()

        # Primeiros ciclos podem acontecer antes do worker montar o field.
        if field_pack is None or int(field_pack.get("occ_count", 0)) < 80:
            return pose_pred, 0.0

        # scans reduzidos
        cur_xy = self._scan_xy_body(
            ang_deg,
            rng,
            self.track_points,
        )

        if rng.size > self.track_points:
            idx_track = np.linspace(
                0,
                rng.size - 1,
                self.track_points,
            ).astype(np.int32)
            ang_track = ang_deg[idx_track]
            rng_track = rng[idx_track]
        else:
            ang_track = ang_deg
            rng_track = rng

        ang_rad = np.deg2rad(
            ang_track
        ).astype(np.float32)

        # ----------------------------------------------------------
        # 1) estabilidade física do LiDAR
        # ----------------------------------------------------------
        scan_med, scan_p90 = self._scan_change_metric(cur_xy)

        hard_stationary = self._is_stationary_without_imu(
            scan_med,
            scan_p90,
        )

        # score de referência no prior
        _, q_pred = self._score_pose_fast(
            pose_pred,
            ang_rad,
            rng_track,
            field_pack,
        )
        q_pred = float(np.clip(q_pred, 0.0, 1.0))

        # ----------------------------------------------------------
        # 2) HARD HOLD
        # ----------------------------------------------------------
        if hard_stationary:

            pose_hold = (
                self._prev_pose_out
                if self._prev_pose_out is not None
                else pose_pred
            )

            # ------------------------------------------------
            # Corrige drift acumulado antes de congelar
            # ------------------------------------------------

            if field_pack is not None:

                th_snap, snap_score = (
                    self._relocalize_yaw_on_map(
                        pose_hold,
                        ang_rad,
                        rng_track,
                        field_pack,
                        window_deg=15.0,
                    )
                )

                # só aceita se houver melhora clara
                current_score, _ = self._score_pose_fast(
                    pose_hold,
                    ang_rad,
                    rng_track,
                    field_pack
                )

                if snap_score > current_score + 0.025:

                    pose_hold = (
                        pose_hold[0],
                        pose_hold[1],
                        th_snap,
                    )

            pose_out = pose_hold
            if self._prev_pose_out is not None:
                pose_out = tuple(self._prev_pose_out)
            else:
                pose_out = pose_pred

            self._lost_count = 0

            self._commit_prev(
                cur_xy,
                pose_out,
            )

            if dbg:
                dt_ms = (time.perf_counter() - t0) * 1000.0
                print(
                    "[LOC_HOLD] "
                    f"q={q_pred:.3f} "
                    f"scanMed={scan_med*1000:.1f}mm "
                    f"scanP90={scan_p90*1000:.1f}mm "
                    f"time={dt_ms:.1f}ms"
                )

            return pose_out, q_pred

        # ----------------------------------------------------------
        # 3) yaw relativo scan-to-scan
        # ----------------------------------------------------------
        if self._prev_pose_out is not None:
            prior_delta = wrap_pi(
                th_pred - float(self._prev_pose_out[2])
            )
        else:
            prior_delta = 0.0

        scan_dtheta, yaw_conf, yaw_cost = self._estimate_scan_yaw(
            cur_xy,
            prior_delta,
        )

        if self._prev_pose_out is not None:
            th_scan = wrap_pi(
                float(self._prev_pose_out[2]) + scan_dtheta
            )

            # mistura com prior: scan domina quando confiança boa
            scan_weight = float(
                np.clip(
                    0.25 + 0.75 * yaw_conf,
                    0.25,
                    1.0,
                )
            )

            yaw_err = wrap_pi(th_scan - th_pred)
            th_seed = wrap_pi(
                th_pred + scan_weight * yaw_err
            )

        else:
            th_seed = th_pred

        # limite físico contra salto absurdo por frame
        if self._prev_pose_out is not None and self.max_yaw_corr_deg > 0:
            th_prev = float(self._prev_pose_out[2])
            d = wrap_pi(th_seed - th_prev)
            lim = math.radians(self.max_yaw_corr_deg)
            d = float(np.clip(d, -lim, +lim))
            th_seed = wrap_pi(th_prev + d)

        seed = (
            x_pred,
            y_pred,
            th_seed,
        )

        # ----------------------------------------------------------
        # 4) XY map tracking
        # ----------------------------------------------------------
        pose_xy, score_xy, q_xy = self._xy_search(
            seed,
            ang_rad,
            rng_track,
            field_pack,
        )

        # ----------------------------------------------------------
        # 5) micro yaw absoluto pelo mapa
        #
        # Nunca roda quando hard stationary.
        # É pequeno e com ganho parcial para evitar drift.
        # ----------------------------------------------------------
        pose_map, score_map, q_map, map_dth = self._map_yaw_micro_search(
            pose_xy,
            ang_rad,
            rng_track,
            field_pack,
            allow_theta_correction,
        )

        q = float(
            np.clip(
                0.60 * q_map + 0.40 * yaw_conf,
                0.0,
                1.0,
            )
        )

        # ----------------------------------------------------------
        # 6) quality / recovery
        # ----------------------------------------------------------
        if q < self.recovery_q_threshold:
            self._lost_count += 1
        else:
            self._lost_count = 0

        now = time.perf_counter()
        did_recovery = False

        if (
            self._lost_count >= self.recovery_lost_frames
            and (now - self._last_recovery_t) >= self.recovery_period_s
        ):
            self._last_recovery_t = now

            # menos pontos no recovery
            if rng.size > self.recovery_points:
                idx_rec = np.linspace(
                    0,
                    rng.size - 1,
                    self.recovery_points,
                ).astype(np.int32)
                ang_rec = np.deg2rad(
                    ang_deg[idx_rec]
                ).astype(np.float32)
                rng_rec = rng[idx_rec]
            else:
                ang_rec = np.deg2rad(ang_deg).astype(np.float32)
                rng_rec = rng

            rec_pose, rec_score, rec_mean = self._recovery(
                pose_map,
                ang_rec,
                rng_rec,
                field_pack,
                allow_theta_correction,
            )

            if rec_score > score_map + 0.02:
                pose_map = rec_pose
                score_map = rec_score
                q_map = rec_mean
                q = float(np.clip(rec_mean, 0.0, 1.0))
                self._lost_count = 0
                did_recovery = True

        # ----------------------------------------------------------
        # 7) q mínimo
        # ----------------------------------------------------------
        if q < self.q_min_apply:
            # Não aceita mapa ruim, mas mantém yaw scan-to-scan se confiável.
            if yaw_conf >= 0.45:
                pose_out = (
                    x_pred,
                    y_pred,
                    th_seed,
                )
            else:
                pose_out = pose_pred
        else:
            pose_out = pose_map

        # ----------------------------------------------------------
        # 8) limite XY por frame relativo ao pose_pred
        # ----------------------------------------------------------
        dx = float(pose_out[0]) - x_pred
        dy = float(pose_out[1]) - y_pred
        dn = math.hypot(dx, dy)

        if self.max_corr_per_frame_m > 1e-9 and dn > self.max_corr_per_frame_m:
            k = self.max_corr_per_frame_m / dn
            pose_out = (
                x_pred + dx * k,
                y_pred + dy * k,
                pose_out[2],
            )

        # ----------------------------------------------------------
        # 9) ganho body fwd/lat, mantido por compatibilidade
        # ----------------------------------------------------------
        dxw = float(pose_out[0]) - x_pred
        dyw = float(pose_out[1]) - y_pred

        c = math.cos(th_pred)
        s = math.sin(th_pred)

        dxb = c * dxw + s * dyw
        dyb = -s * dxw + c * dyw

        dxb *= self.match_gain_fwd
        dyb *= self.match_gain_lat

        dxw2 = c * dxb - s * dyb
        dyw2 = s * dxb + c * dyb

        # yaw gain também mantido
        dth_out = wrap_pi(float(pose_out[2]) - th_pred)
        dth_out *= self.match_gain_yaw

        pose_out = (
            x_pred + dxw2,
            y_pred + dyw2,
            wrap_pi(th_pred + dth_out),
        )

        self._commit_prev(
            cur_xy,
            pose_out,
        )

        if dbg:
            dt_ms = (time.perf_counter() - t0) * 1000.0
            print(
                "[LOC_V4] "
                f"mode={'RECOVERY' if did_recovery else 'TRACK'} "
                f"q={q:.3f} "
                f"mapQ={q_map:.3f} "
                f"yawConf={yaw_conf:.2f} "
                f"yawCost={yaw_cost:.3f} "
                f"scanMed={scan_med*1000:.1f}mm "
                f"dYawScan={math.degrees(scan_dtheta):+.2f}deg "
                f"mapYaw={math.degrees(map_dth):+.2f}deg "
                f"out=({pose_out[0]:+.3f},"
                f"{pose_out[1]:+.3f},"
                f"{math.degrees(pose_out[2]):+.2f}deg) "
                f"lost={self._lost_count} "
                f"fieldBuild={field_build_ms:.1f}ms "
                f"match={dt_ms:.1f}ms"
            )

        return pose_out, q

    def _commit_prev(self, cur_xy, pose_out):
        self._prev_scan_xy = np.asarray(
            cur_xy,
            dtype=np.float32,
        ).copy()

        if cKDTree is not None and self._prev_scan_xy.shape[0] >= 20:
            try:
                self._prev_scan_tree = cKDTree(
                    self._prev_scan_xy
                )
            except Exception:
                self._prev_scan_tree = None
        else:
            self._prev_scan_tree = None

        self._prev_pose_out = tuple(
            map(float, pose_out)
        )
        self._prev_match_t = time.perf_counter()
