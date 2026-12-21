# SLAM2/DynamicObjectTracker.py

import math
import time
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import numpy as np


class LidarKalmanTrack:
    def __init__(self, track_id: int, x: float, y: float, now: float):
        self.id = track_id
        self.last_t = now

        # Estado: x, y, vx, vy
        self.x = np.array([[x], [y], [0.0], [0.0]], dtype=float)
        self.P = np.eye(4) * 0.5

        self.hits = 1
        self.misses = 0
        self.confirm = 0
        self.age = 1

        self.last_raw_x = x
        self.last_raw_y = y
        self.last_npts = 0

    def predict(self, now: float):
        dt = max(now - self.last_t, 0.05)
        dt = min(dt, 0.30)

        F = np.array([
            [1, 0, dt, 0],
            [0, 1, 0, dt],
            [0, 0, 1,  0],
            [0, 0, 0,  1],
        ], dtype=float)

        q = 0.8
        Q = np.array([
            [dt**4 / 4, 0,         dt**3 / 2, 0],
            [0,         dt**4 / 4, 0,         dt**3 / 2],
            [dt**3 / 2, 0,         dt**2,     0],
            [0,         dt**3 / 2, 0,         dt**2],
        ], dtype=float) * q

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

        self.last_t = now
        self.age += 1

    def update(self, mx: float, my: float, npts: int = 0):
        z = np.array([[mx], [my]], dtype=float)

        H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
        ], dtype=float)

        R = np.eye(2) * 0.035

        y = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ H) @ self.P

        self.last_raw_x = mx
        self.last_raw_y = my
        self.last_npts = int(npts)

        self.hits += 1
        self.misses = 0

    def mark_missed(self):
        self.misses += 1
        self.confirm = max(0, self.confirm - 1)

    @property
    def px(self):
        return float(self.x[0, 0])

    @property
    def py(self):
        return float(self.x[1, 0])

    @property
    def vx(self):
        return float(self.x[2, 0])

    @property
    def vy(self):
        return float(self.x[3, 0])

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


@dataclass
class DynamicObject:
    id: int
    x: float
    y: float
    vx: float
    vy: float
    speed: float
    label: str
    confidence: float
    last_seen: float
    source: str
    radius_m: float = 0.25

    bearing_rad: float = 0.0
    elevation_rad: float = 0.0
    pan_rad: float = 0.0
    tilt_rad: float = 0.0

    sonar_m: float = 0.0
    sonar_rate_mps: float = 0.0
    sonar_expected_rate_mps: float = 0.0
    sonar_residual_mps: float = 0.0
    motion_label: str = ""

    lidar_points: int = 0
    lidar_speed_mps: float = 0.0
    lidar_vx_mps: float = 0.0
    lidar_vy_mps: float = 0.0
    lidar_angle_deg: float = 0.0
    lidar_dist_m: float = 0.0
    lidar_confirm: int = 0
    lidar_track_id: int = -1


class DynamicObjectTracker:
    def __init__(self, cfg: Optional[Dict[str, Any]] = None):
        self.cfg = cfg or {}

        self.objects: Dict[int, DynamicObject] = {}
        self.next_id = 1

        self.max_match_dist_m = float(self.cfg.get("max_match_dist_m", 0.45))
        self.object_timeout_s = float(self.cfg.get("object_timeout_s", 2.0))
        self.min_speed_mps = float(self.cfg.get("min_speed_mps", 0.08))

        # Camera
        self.camera_height_m = float(self.cfg.get("camera_height_m", 0.3))
        self.camera_forward_m = float(self.cfg.get("camera_forward_m", 0.05))
        self.camera_hfov_deg = float(self.cfg.get("camera_hfov_deg", 50.0))
        self.camera_vfov_deg = float(self.cfg.get("camera_vfov_deg", 70.0))

        self.pan_center_pwm = int(self.cfg.get("pan_center_pwm", 1600))
        self.pan_min_pwm = int(self.cfg.get("pan_min_pwm", 900))
        self.pan_max_pwm = int(self.cfg.get("pan_max_pwm", 2300))
        self.pan_max_deg = float(self.cfg.get("pan_max_deg", 60.0))

        self.tilt_center_pwm = int(self.cfg.get("tilt_center_pwm", 1500))
        self.tilt_min_pwm = int(self.cfg.get("tilt_min_pwm", 800))
        self.tilt_max_pwm = int(self.cfg.get("tilt_max_pwm", 2200))
        self.tilt_up_max_deg = float(self.cfg.get("tilt_up_max_deg", 60.0))
        self.tilt_down_max_deg = float(self.cfg.get("tilt_down_max_deg", 60.0))

        # Sonar
        self.sonar_only_enabled = bool(self.cfg.get("sonar_only_enabled", True))
        self.sonar_min_m = float(self.cfg.get("sonar_min_m", 0.08))
        self.sonar_max_m = float(self.cfg.get("sonar_max_m", 2.2))
        self.sonar_dyn_rate_mps = float(self.cfg.get("sonar_dyn_rate_mps", 0.00))
        self.sonar_dyn_confirm = int(self.cfg.get("sonar_dyn_confirm", 4))
        self.sonar_dyn_debug = bool(self.cfg.get("sonar_dyn_debug", False))

        self._sonar_prev_m: Optional[float] = None
        self._sonar_prev_t: Optional[float] = None
        self._sonar_dyn_count = 0

        # LiDAR / mapa
        self.lidar_free_prob_thr = float(self.cfg.get("lidar_free_prob_thr", 0.65))

        self.lidar_dyn_min_range_m = float(self.cfg.get("lidar_dyn_min_range_m", 0.12))
        self.lidar_dyn_max_range_m = float(self.cfg.get("lidar_dyn_max_range_m", 3.5))
        self.lidar_dyn_accept_occ = bool(self.cfg.get("lidar_dyn_accept_occ", False))
        self.lidar_dyn_ignore_too_close = bool(self.cfg.get("lidar_dyn_ignore_too_close", False))
        self.lidar_dyn_too_close_m = float(self.cfg.get("lidar_dyn_too_close_m", 0.22))
        self.lidar_dyn_front_only = bool(self.cfg.get("lidar_dyn_front_only", False))
        self.lidar_dyn_front_fov_deg = float(self.cfg.get("lidar_dyn_front_fov_deg", 110.0))

        self.lidar_cluster_dist_m = float(self.cfg.get("lidar_cluster_dist_m", 0.14))
        self.lidar_cluster_min_pts = int(self.cfg.get("lidar_cluster_min_pts", 8))

        # Kalman LiDAR
        self.lidar_kf_tracks: Dict[int, LidarKalmanTrack] = {}
        self.lidar_kf_next_id = 1
        self.lidar_kf_match_max_m = float(self.cfg.get("lidar_kf_match_max_m", 0.3))
        self.lidar_kf_max_misses = int(self.cfg.get("lidar_kf_max_misses", 8))
        self.lidar_kf_min_hits = int(self.cfg.get("lidar_kf_min_hits", 6))

        self.lidar_dyn_min_speed_mps = float(self.cfg.get("lidar_dyn_min_speed_mps", 0.05))
        self.lidar_dyn_confirm_frames = int(self.cfg.get("lidar_dyn_confirm_frames", 10))
        self.lidar_dyn_debug_always = bool(self.cfg.get("lidar_dyn_debug_always", False))

    # --------------------------------------------------
    # PWM -> ângulo
    # --------------------------------------------------
    def pan_pwm_to_rad(self, pan_pwm: float) -> float:
        pan_pwm = float(pan_pwm)

        if pan_pwm >= self.pan_center_pwm:
            denom = max(1.0, self.pan_max_pwm - self.pan_center_pwm)
            ratio = (pan_pwm - self.pan_center_pwm) / denom
            deg = ratio * self.pan_max_deg
        else:
            denom = max(1.0, self.pan_center_pwm - self.pan_min_pwm)
            ratio = (self.pan_center_pwm - pan_pwm) / denom
            deg = -ratio * self.pan_max_deg

        deg = max(-self.pan_max_deg, min(self.pan_max_deg, deg))
        return math.radians(deg)

    def tilt_pwm_to_rad(self, tilt_pwm: float) -> float:
        tilt_pwm = float(tilt_pwm)

        if tilt_pwm >= self.tilt_center_pwm:
            denom = max(1.0, self.tilt_max_pwm - self.tilt_center_pwm)
            ratio = (tilt_pwm - self.tilt_center_pwm) / denom
            deg = -ratio * self.tilt_down_max_deg
        else:
            denom = max(1.0, self.tilt_center_pwm - self.tilt_min_pwm)
            ratio = (self.tilt_center_pwm - tilt_pwm) / denom
            deg = ratio * self.tilt_up_max_deg

        deg = max(-self.tilt_down_max_deg, min(self.tilt_up_max_deg, deg))
        return math.radians(deg)

    # --------------------------------------------------
    # Camera
    # --------------------------------------------------
    def camera_box_to_ray(
        self,
        box: Tuple[int, int, int, int],
        frame_w: int,
        frame_h: int,
        pan_pwm: float,
        tilt_pwm: float,
    ) -> Tuple[float, float, float, float]:

        x1, y1, x2, y2 = box

        cx = 0.5 * (x1 + x2)
        cy = 0.5 * (y1 + y2)

        nx = (cx - frame_w * 0.5) / max(1.0, frame_w * 0.5)
        ny = (cy - frame_h * 0.5) / max(1.0, frame_h * 0.5)

        box_bearing_rad = nx * math.radians(self.camera_hfov_deg * 0.5)
        box_elevation_rad = -ny * math.radians(self.camera_vfov_deg * 0.5)

        pan_rad = self.pan_pwm_to_rad(pan_pwm)
        tilt_rad = self.tilt_pwm_to_rad(tilt_pwm)

        bearing_rad = pan_rad + box_bearing_rad
        elevation_rad = tilt_rad + box_elevation_rad

        return bearing_rad, elevation_rad, pan_rad, tilt_rad

    def estimate_distance_from_box_height(
        self,
        box,
        frame_h: int,
        real_height_m: float = 1.65,
        min_dist_m: float = 0.40,
        max_dist_m: float = 4.0,
    ) -> Optional[float]:

        x1, y1, x2, y2 = box
        box_h = max(1.0, float(y2 - y1))

        vfov_rad = math.radians(self.camera_vfov_deg)
        focal_px = (frame_h * 0.5) / max(0.001, math.tan(vfov_rad * 0.5))

        dist = real_height_m * focal_px / box_h
        return max(min_dist_m, min(max_dist_m, dist))

    def _detect_from_camera(self, pose, det, now):
        box = det.get("box")
        frame_w = det.get("frame_w")
        frame_h = det.get("frame_h")
        pan_pwm = det.get("pan_pwm")
        tilt_pwm = det.get("tilt_pwm")

        if box is None or frame_w is None or frame_h is None:
            return None

        if pan_pwm is None or tilt_pwm is None:
            return None

        bearing_rad, elevation_rad, pan_rad, tilt_rad = self.camera_box_to_ray(
            box=box,
            frame_w=int(frame_w),
            frame_h=int(frame_h),
            pan_pwm=float(pan_pwm),
            tilt_pwm=float(tilt_pwm),
        )

        distance_m = det.get("distance_m")
        if distance_m is None:
            distance_m = self.estimate_distance_from_box_height(
                box=box,
                frame_h=int(frame_h),
                real_height_m=self.camera_height_m,
                min_dist_m=0.4,
                max_dist_m=2.0,
            )
        
        if distance_m is None:
            distance_m = float(det.get("fallback_distance_m", 1.2))

        rx, ry, rth = pose

        cam_x = rx + self.camera_forward_m * math.cos(rth)
        cam_y = ry + self.camera_forward_m * math.sin(rth)

        global_ang = rth + bearing_rad

        x = cam_x + float(distance_m) * math.cos(global_ang)
        y = cam_y + float(distance_m) * math.sin(global_ang)

        return {
            "x": x,
            "y": y,
            "label": det.get("label", "person"),
            "confidence": float(det.get("conf", 0.85)),
            "source": "camera_box",
            "time": now,
            "bearing_rad": bearing_rad,
            "elevation_rad": elevation_rad,
            "pan_rad": pan_rad,
            "tilt_rad": tilt_rad,
        }

    # --------------------------------------------------
    # Sonar dinâmico frontal
    # --------------------------------------------------
    def _reset_sonar_state(self):
        self._sonar_prev_m = None
        self._sonar_prev_t = None
        self._sonar_dyn_count = 0

    def _detect_dynamic_from_sonar(
        self,
        pose,
        sonar_m,
        now,
        robot_vx_body_mps=0.0,
    ):
        if not self.sonar_only_enabled:
            return None

        if sonar_m is None:
            return None

        sonar_m = float(sonar_m)

        if sonar_m < self.sonar_min_m or sonar_m > self.sonar_max_m:
            self._reset_sonar_state()
            return None

        if self._sonar_prev_m is None or self._sonar_prev_t is None:
            self._sonar_prev_m = sonar_m
            self._sonar_prev_t = now
            return None

        prev_m = self._sonar_prev_m
        prev_t = self._sonar_prev_t

        dt = max(now - prev_t, 0.03)
        measured_rate = (sonar_m - prev_m) / dt

        if abs(measured_rate) > 2.5:
            self._sonar_dyn_count = 0
            self._sonar_prev_m = sonar_m
            self._sonar_prev_t = now
            return None

        if abs(sonar_m - self._sonar_prev_m) > 0.5:
            self._sonar_prev_m = sonar_m
            self._sonar_prev_t = now
            self._sonar_dyn_count = 0
            return None

        expected_rate = -float(robot_vx_body_mps)
        residual_rate = measured_rate - expected_rate

        self._sonar_prev_m = sonar_m
        self._sonar_prev_t = now

        if self.sonar_dyn_debug:
            print(
                f"[SONAR_DYN_DBG] "
                f"sonar={sonar_m:.2f} "
                f"prev={prev_m:.2f} "
                f"dt={dt:.3f} "
                f"rate={measured_rate:.2f} "
                f"expected={expected_rate:.2f} "
                f"residual={residual_rate:.2f} "
                f"count={self._sonar_dyn_count}"
            )

        if abs(residual_rate) < self.sonar_dyn_rate_mps:
            self._sonar_dyn_count = 0
            self._clear_sonar_objects(now)
            return None
        self._sonar_dyn_count += 1

        if self._sonar_dyn_count < self.sonar_dyn_confirm:
            return None

        rx, ry, rth = pose

        x = rx + sonar_m * math.cos(rth)
        y = ry + sonar_m * math.sin(rth)

        motion_label = "approaching" if residual_rate < 0.0 else "receding"

        return {
            "x": x,
            "y": y,
            "label": "sonar_moving_object",
            "confidence": min(0.90, 0.45 + abs(residual_rate)),
            "source": "sonar_dynamic",
            "time": now,

            "bearing_rad": 0.0,
            "elevation_rad": 0.0,
            "pan_rad": 0.0,
            "tilt_rad": 0.0,

            "sonar_m": sonar_m,
            "sonar_rate_mps": measured_rate,
            "sonar_expected_rate_mps": expected_rate,
            "sonar_residual_mps": residual_rate,
            "motion_label": motion_label,
        }

    def _clear_sonar_objects(self, now):
        dead = []
        for obj_id, obj in self.objects.items():
            if obj.source == "sonar_dynamic":
                dead.append(obj_id)

        for obj_id in dead:
            del self.objects[obj_id]
    
    def _is_near_occupied_cell(self, wx, wy, occ_grid, map_tf, radius_cells=3):
        if occ_grid is None or map_tf is None:
            return False

        h, w = occ_grid.shape[:2]

        r, c = map_tf.meters_to_cell(float(wx), float(wy))

        r0 = max(0, r - radius_cells)
        r1 = min(h, r + radius_cells + 1)
        c0 = max(0, c - radius_cells)
        c1 = min(w, c + radius_cells + 1)

        patch = occ_grid[r0:r1, c0:c1]

        return bool(np.any(patch == 1))
    # --------------------------------------------------
    # LiDAR dinâmico com Kalman
    # --------------------------------------------------
    def _detect_dynamic_from_lidar(
        self,
        pose,
        lidar_points,
        now,
        occ_grid=None,
        map_tf=None,
    ):
        if occ_grid is None or map_tf is None:
            return []

        rx, ry, rth = pose

        dynamic_pts = []

        debug_total = 0
        debug_valid = 0
        debug_free = 0
        debug_occ = 0
        debug_unknown = 0
        debug_out = 0
        debug_rejected_occ = 0
        debug_rejected_close = 0
        debug_rejected_front = 0

        # 1) Pontos candidatos
        for ang_deg, dist_m in lidar_points:
            debug_total += 1

            try:
                ang_deg = float(ang_deg)
                dist_m = float(dist_m)
            except Exception:
                continue

            if not math.isfinite(ang_deg) or not math.isfinite(dist_m):
                continue

            if dist_m < self.lidar_dyn_min_range_m or dist_m > self.lidar_dyn_max_range_m:
                continue

            if self.lidar_dyn_front_only:
                if abs(ang_deg) > self.lidar_dyn_front_fov_deg * 0.5:
                    debug_rejected_front += 1
                    continue

            debug_valid += 1

            wx, wy = map_tf.ray_end_world(
                pose=pose,
                ang_deg=ang_deg,
                dist_m=dist_m,
            )

            if not math.isfinite(wx) or not math.isfinite(wy):
                continue

            dist_robot = math.hypot(wx - rx, wy - ry)

            if self.lidar_dyn_ignore_too_close and dist_robot < self.lidar_dyn_too_close_m:
                debug_rejected_close += 1
                continue

            ok, reason, val = self._is_free_cell_debug(
                wx=wx,
                wy=wy,
                occ_grid=occ_grid,
                map_tf=map_tf,
            )

            if reason == "out":
                debug_out += 1
                continue

            if reason == "unknown":
                debug_unknown += 1
                dynamic_pts.append((wx, wy))
                continue

            if ok:
                debug_free += 1
                dynamic_pts.append((wx, wy))
                continue

            debug_occ += 1

            if self.lidar_dyn_accept_occ:
                dynamic_pts.append((wx, wy))
            else:
                debug_rejected_occ += 1

        # 2) Clusterização
        clusters = self._cluster_points(
            dynamic_pts,
            dist_m=self.lidar_cluster_dist_m,
            min_pts=self.lidar_cluster_min_pts,
        )

        cluster_centers = []

        for cluster in clusters:
            npts = len(cluster)

            if npts < self.lidar_cluster_min_pts:
                continue

            cx = sum(p[0] for p in cluster) / npts
            cy = sum(p[1] for p in cluster) / npts
            # rejeita cluster colado em parede/obstáculo estático
            if self._is_near_occupied_cell(
                cx,
                cy,
                occ_grid,
                map_tf,
                radius_cells=3,
            ):
                continue
            cluster_centers.append((cx, cy, npts))

        # 3) Predição dos tracks
        for tr in self.lidar_kf_tracks.values():
            tr.predict(now)

        used_tracks = set()
        used_clusters = set()

        # 4) Associação cluster -> track
        for ci, (cx, cy, npts) in enumerate(cluster_centers):
            best_id = None
            best_d = 999.0

            for tid, tr in self.lidar_kf_tracks.items():
                if tid in used_tracks:
                    continue

                d = math.hypot(cx - tr.px, cy - tr.py)

                if d < best_d:
                    best_d = d
                    best_id = tid

            if best_id is not None and best_d <= self.lidar_kf_match_max_m:
                tr = self.lidar_kf_tracks[best_id]
                tr.update(cx, cy, npts=npts)

                used_tracks.add(best_id)
                used_clusters.add(ci)
            else:
                tid = self.lidar_kf_next_id
                self.lidar_kf_next_id += 1

                tr = LidarKalmanTrack(tid, cx, cy, now)
                tr.last_npts = npts

                self.lidar_kf_tracks[tid] = tr

                used_tracks.add(tid)
                used_clusters.add(ci)

        # 5) Tracks não vistos
        for tid, tr in list(self.lidar_kf_tracks.items()):
            if tid not in used_tracks:
                tr.mark_missed()

            if tr.misses > self.lidar_kf_max_misses:
                del self.lidar_kf_tracks[tid]

        # 6) Gera detecções
        detections = []
        cluster_debug = []

        for tid, tr in list(self.lidar_kf_tracks.items()):
            if tr.hits < self.lidar_kf_min_hits:
                continue

            speed = tr.speed

            if speed >= self.lidar_dyn_min_speed_mps and tr.misses == 0:
                tr.confirm += 1
            else:
                tr.confirm = max(0, tr.confirm - 1)

            dx = tr.px - rx
            dy = tr.py - ry

            c = math.cos(rth)
            s = math.sin(rth)

            x_b = c * dx + s * dy
            y_b = -s * dx + c * dy

            dist = math.hypot(x_b, y_b)
            ang = math.degrees(math.atan2(y_b, x_b))

            moving = tr.confirm >= self.lidar_dyn_confirm_frames

            cluster_debug.append(
                (
                    tid,
                    round(ang, 1),
                    round(dist, 2),
                    int(tr.last_npts),
                    round(speed, 2),
                    tr.hits,
                    tr.misses,
                    tr.confirm,
                    "MOV" if moving else "-"
                )
            )

            if moving:
                detections.append({
                    "x": tr.px,
                    "y": tr.py,
                    "label": "lidar_moving_object",
                    "confidence": min(0.90, 0.45 + speed),
                    "source": "lidar_dynamic",
                    "time": now,

                    "bearing_rad": math.radians(ang),
                    "elevation_rad": 0.0,
                    "pan_rad": 0.0,
                    "tilt_rad": 0.0,

                    "lidar_points": int(tr.last_npts),
                    "lidar_speed_mps": speed,
                    "lidar_vx_mps": tr.vx,
                    "lidar_vy_mps": tr.vy,
                    "lidar_angle_deg": ang,
                    "lidar_dist_m": dist,
                    "lidar_confirm": tr.confirm,
                    "lidar_track_id": tid,
                })

        if len(detections) > 10 or self.lidar_dyn_debug_always:
            print(
                f"[LIDAR_KF] total={debug_total} "
                f"valid={debug_valid} "
                f"free={debug_free} "
                f"unknown={debug_unknown} "
                f"occ={debug_occ} "
                f"occ_rej={debug_rejected_occ} "
                f"close_rej={debug_rejected_close} "
                f"front_rej={debug_rejected_front} "
                f"out={debug_out} "
                f"clusters={len(cluster_centers)} "
                f"tracks={len(self.lidar_kf_tracks)} "
                f"moving={len(detections)} "
                f"tracks_dbg={cluster_debug[:8]}"
            )

        return detections

    def _cluster_points(self, points, dist_m=0.20, min_pts=4):
        clusters = []
        used = set()
        dist2 = dist_m * dist_m

        for i, p in enumerate(points):
            if i in used:
                continue

            cluster = [p]
            used.add(i)

            changed = True
            while changed:
                changed = False

                for j, q in enumerate(points):
                    if j in used:
                        continue

                    for cp in cluster:
                        dx = q[0] - cp[0]
                        dy = q[1] - cp[1]

                        if dx * dx + dy * dy <= dist2:
                            cluster.append(q)
                            used.add(j)
                            changed = True
                            break

            if len(cluster) >= min_pts:
                clusters.append(cluster)

        return clusters

    def _is_free_cell_debug(self, wx, wy, occ_grid, map_tf):
        if occ_grid is None or map_tf is None:
            return False, "bad", None

        if not math.isfinite(float(wx)) or not math.isfinite(float(wy)):
            return False, "bad", None

        h, w = occ_grid.shape[:2]

        r, c = map_tf.meters_to_cell(float(wx), float(wy))

        if r < 0 or c < 0 or r >= h or c >= w:
            return False, "out", None

        v = float(occ_grid[r, c])

        # -1 = unknown, 0 = livre, 1 = ocupado
        if v < 0:
            return False, "unknown", v

        if v < self.lidar_free_prob_thr:
            return True, "free", v

        return False, "occ", v

    # --------------------------------------------------
    # Update principal
    # --------------------------------------------------
    def update(
        self,
        pose: Tuple[float, float, float],
        lidar_points: Optional[List[Tuple[float, float]]] = None,
        sonar_m: Optional[float] = None,
        camera_detection: Optional[Dict[str, Any]] = None,
        now: Optional[float] = None,
        robot_vx_body_mps: float = 0.0,
        occ_grid=None,
        map_tf=None,
    ) -> List[DynamicObject]:

        now = now or time.time()
        detections = []

        if camera_detection:
            camera_det = self._detect_from_camera(
                pose=pose,
                det=camera_detection,
                now=now,
            )
            if camera_det:
                detections.append(camera_det)

        if sonar_m is not None:
            sonar_dyn = self._detect_dynamic_from_sonar(
                pose=pose,
                sonar_m=sonar_m,
                now=now,
                robot_vx_body_mps=robot_vx_body_mps,
            )
            if sonar_dyn:
                detections.append(sonar_dyn)

        if lidar_points is not None and len(lidar_points) > 0:
            detections.extend(
                self._detect_dynamic_from_lidar(
                    pose=pose,
                    lidar_points=lidar_points,
                    now=now,
                    occ_grid=occ_grid,
                    map_tf=map_tf,
                )
            )

        self._associate_and_update(detections, now)
        self._remove_old(now)

        return self.get_objects()

    # --------------------------------------------------
    # Associação final multi-sensor
    # --------------------------------------------------
    def _associate_and_update(self, detections, now):
        for det in detections:
            best_id = None
            best_d = 999.0

            for obj_id, obj in self.objects.items():
                d = math.hypot(det["x"] - obj.x, det["y"] - obj.y)

                if d < best_d and d < self.max_match_dist_m:
                    best_d = d
                    best_id = obj_id

            if best_id is None:
                obj_id = self.next_id
                self.next_id += 1

                self.objects[obj_id] = DynamicObject(
                    id=obj_id,
                    x=det["x"],
                    y=det["y"],
                    vx=det.get("lidar_vx_mps", 0.0),
                    vy=det.get("lidar_vy_mps", 0.0),
                    speed=det.get("lidar_speed_mps", 0.0),
                    label=det["label"],
                    confidence=det["confidence"],
                    last_seen=now,
                    source=det["source"],

                    bearing_rad=det.get("bearing_rad", 0.0),
                    elevation_rad=det.get("elevation_rad", 0.0),
                    pan_rad=det.get("pan_rad", 0.0),
                    tilt_rad=det.get("tilt_rad", 0.0),

                    sonar_m=det.get("sonar_m", 0.0),
                    sonar_rate_mps=det.get("sonar_rate_mps", 0.0),
                    sonar_expected_rate_mps=det.get("sonar_expected_rate_mps", 0.0),
                    sonar_residual_mps=det.get("sonar_residual_mps", 0.0),
                    motion_label=det.get("motion_label", ""),

                    lidar_points=det.get("lidar_points", 0),
                    lidar_speed_mps=det.get("lidar_speed_mps", 0.0),
                    lidar_vx_mps=det.get("lidar_vx_mps", 0.0),
                    lidar_vy_mps=det.get("lidar_vy_mps", 0.0),
                    lidar_angle_deg=det.get("lidar_angle_deg", 0.0),
                    lidar_dist_m=det.get("lidar_dist_m", 0.0),
                    lidar_confirm=det.get("lidar_confirm", 0),
                    lidar_track_id=det.get("lidar_track_id", -1),
                )
                continue

            obj = self.objects[best_id]
            dt = max(now - obj.last_seen, 0.05)

            vx_meas = (det["x"] - obj.x) / dt
            vy_meas = (det["y"] - obj.y) / dt

            if det["source"] == "lidar_dynamic":
                vx_meas = det.get("lidar_vx_mps", vx_meas)
                vy_meas = det.get("lidar_vy_mps", vy_meas)

            alpha = 0.45

            obj.x = obj.x * (1.0 - alpha) + det["x"] * alpha
            obj.y = obj.y * (1.0 - alpha) + det["y"] * alpha
            obj.vx = obj.vx * 0.5 + vx_meas * 0.5
            obj.vy = obj.vy * 0.5 + vy_meas * 0.5
            obj.speed = math.hypot(obj.vx, obj.vy)
            obj.last_seen = now

            obj.bearing_rad = det.get("bearing_rad", obj.bearing_rad)
            obj.elevation_rad = det.get("elevation_rad", obj.elevation_rad)
            obj.pan_rad = det.get("pan_rad", obj.pan_rad)
            obj.tilt_rad = det.get("tilt_rad", obj.tilt_rad)

            obj.sonar_m = det.get("sonar_m", obj.sonar_m)
            obj.sonar_rate_mps = det.get("sonar_rate_mps", obj.sonar_rate_mps)
            obj.sonar_expected_rate_mps = det.get("sonar_expected_rate_mps", obj.sonar_expected_rate_mps)
            obj.sonar_residual_mps = det.get("sonar_residual_mps", obj.sonar_residual_mps)
            obj.motion_label = det.get("motion_label", obj.motion_label)

            obj.lidar_points = det.get("lidar_points", obj.lidar_points)
            obj.lidar_speed_mps = det.get("lidar_speed_mps", obj.lidar_speed_mps)
            obj.lidar_vx_mps = det.get("lidar_vx_mps", obj.lidar_vx_mps)
            obj.lidar_vy_mps = det.get("lidar_vy_mps", obj.lidar_vy_mps)
            obj.lidar_angle_deg = det.get("lidar_angle_deg", obj.lidar_angle_deg)
            obj.lidar_dist_m = det.get("lidar_dist_m", obj.lidar_dist_m)
            obj.lidar_confirm = det.get("lidar_confirm", obj.lidar_confirm)
            obj.lidar_track_id = det.get("lidar_track_id", obj.lidar_track_id)

            if det["confidence"] >= obj.confidence:
                obj.label = det["label"]
                obj.confidence = det["confidence"]

            obj.source = self._merge_source(obj.source, det["source"])

    def _merge_source(self, old, new):
        if old == new:
            return old
        return "fusion"

    def _remove_old(self, now):
        expired = [
            obj_id for obj_id, obj in self.objects.items()
            if now - obj.last_seen > self.object_timeout_s
        ]

        for obj_id in expired:
            del self.objects[obj_id]

    def get_objects(self):
        return list(self.objects.values())

    def get_map_layer(self):
        layer = []
        now = time.time()

        for obj in self.objects.values():
            is_sonar = obj.source == "sonar_dynamic"
            is_lidar = obj.source == "lidar_dynamic"

            if is_sonar:
                moving = abs(obj.sonar_residual_mps) >= self.sonar_dyn_rate_mps
            elif is_lidar:
                moving = obj.lidar_confirm >= self.lidar_dyn_confirm_frames
            else:
                moving = obj.speed >= self.min_speed_mps

            layer.append({
                "id": obj.id,
                "x": obj.x,
                "y": obj.y,
                "vx": obj.vx,
                "vy": obj.vy,
                "speed": obj.speed,
                "moving": moving,
                "label": obj.label,
                "confidence": obj.confidence,
                "source": obj.source,
                "radius_m": obj.radius_m,

                "bearing_deg": math.degrees(obj.bearing_rad),
                "elevation_deg": math.degrees(obj.elevation_rad),
                "pan_deg": math.degrees(obj.pan_rad),
                "tilt_deg": math.degrees(obj.tilt_rad),
                "age_s": max(0.0, now - obj.last_seen),

                "sonar_m": obj.sonar_m,
                "sonar_rate_mps": obj.sonar_rate_mps,
                "sonar_expected_rate_mps": obj.sonar_expected_rate_mps,
                "sonar_residual_mps": obj.sonar_residual_mps,
                "motion_label": obj.motion_label,

                "lidar_points": obj.lidar_points,
                "lidar_speed_mps": obj.lidar_speed_mps,
                "lidar_vx_mps": obj.lidar_vx_mps,
                "lidar_vy_mps": obj.lidar_vy_mps,
                "lidar_angle_deg": obj.lidar_angle_deg,
                "lidar_dist_m": obj.lidar_dist_m,
                "lidar_confirm": obj.lidar_confirm,
                "lidar_track_id": obj.lidar_track_id,
            })

        return layer
