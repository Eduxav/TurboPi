#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
pose_estimator.py - TurboPi Pose Estimator (ATUALIZADO: HOLD + reacquire + flags)
================================================================================

- API mantida: update_imu(yaw_deg|rad, gz_dps, ax_ms2, ay_ms2) e update(scan_rel, dt=None)
- set_mapper() compatível + auto-detect localizer
- _is_stationary_imu() preservado (usado p/ allow_mapper_update e gates)
- HOLD mode (on_hold_map): reset matcher/localizer e "reacquire-only" (mede qualidade, não move XY)
- Rejeição robusta de scan matching (score/jump/deadband)
- get_state_info() rico: lidar_ok, reject_reason, last step/dx/dy, stationary_imu, allow_mapper_update
- Logs com throttling
"""

import time
import math
import numpy as np
import logging
from typing import Optional, Tuple
from collections import deque

from SLAM2.map_localizer import ModernMapLocalizer
from app_config import calconfig

cfg = calconfig.load_config()

# =========================================================
# Logging
# =========================================================
logging.basicConfig(
    level=logging.INFO,
    format="[POSE] %(asctime)s | %(levelname)s | %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("PoseEstimator")


# =========================================================
# Helpers
# =========================================================
def wrap_pi(a: float) -> float:
    return float(np.arctan2(np.sin(a), np.cos(a)))


def deg2rad(d: float) -> float:
    return float(d) * math.pi / 180.0


def rad2deg(r: float) -> float:
    return float(r) * 180.0 / math.pi


# =========================================================
# Pose Estimator
# =========================================================
class TurboPiPoseEstimator:
    def __init__(self, mapper=None, tf=None):
        self.cfg = cfg.Pose

        try:
            calconfig.subscribe(self)
        except Exception:
            pass

        self.mapper = mapper
        self.tf = tf


        self.localizer = ModernMapLocalizer(
            mapper=self.mapper,
            sigma_m=self.cfg.sigma_m,
            q_min_apply=self.cfg.q_min_apply,
            max_corr_per_frame_m= self.cfg.max_translation_m,
            max_yaw_corr_deg = self.cfg.max_yaw_corr_deg,
            match_max_range_m = self.cfg.max_range_m,
            use_lidar_yaw_deg = self.cfg.use_lidar_yaw_deg,
            refine_iters = self.cfg.refine_iters,
            match_gain_fwd = 1.00,
            match_gain_lat = 1.00,
            match_gain_yaw = 1.00,
            debug= self.cfg.debug_logs,
            debug_every=5,
        )
        # garante que o localizer também tenha acesso
        if self.localizer is not None:
            if not hasattr(self.localizer, "mapper") or self.localizer.mapper is None:
                self.localizer.mapper = self.mapper
            if not hasattr(self.localizer, "tf") or self.localizer.tf is None:
                self.localizer.tf = self.tf

        print(
            "[PoseEstimator_INIT] "
            f"mapper={type(self.mapper).__name__ if self.mapper is not None else None} "
            f"tf={type(self.tf).__name__ if self.tf is not None else None} "
            f"localizer={type(self.localizer).__name__ if self.localizer is not None else None} "
            f"loc.mapper={type(getattr(self.localizer, 'mapper', None)).__name__ if self.localizer is not None and getattr(self.localizer, 'mapper', None) is not None else None} "
            f"loc.tf={type(getattr(self.localizer, 'tf', None)).__name__ if self.localizer is not None and getattr(self.localizer, 'tf', None) is not None else None}"
        )

        # estado principal
        self.pose = np.zeros(3, dtype=np.float32)  # x, y, theta(rad)
        self.last_time: Optional[float] = None

        # IMU yaw (rad)
        self.yaw_imu_rad: Optional[float] = None

        # score/histórico
        self.score_hist = deque(maxlen=2)

        # estado e diagnósticos
        self.last_state: str = "INIT"
        self.last_lidar_ok: bool = False
        self.last_score: float = 0.0
        self.last_reject_reason: str = ""

        # last dx/dy/step (debug)
        self.last_dx = 0.0
        self.last_dy = 0.0
        self.last_step = 0.0

        # velocidade (mundo/corpo)
        self.vx_world = 0.0
        self.vy_world = 0.0
        self.vx_body  = 0.0
        self.vy_body  = 0.0
        self._last_pose_for_vel = self.pose.copy()
        self._last_pose_time = time.time()

        # throttle (logs e scanmatch)
        self._last_log_time = 0.0
        self._last_match_t = 0.0
        self._match_period_s = float(getattr(self.cfg, "match_period_s", 0.10))  # 10 Hz default

        # IMU buffer p/ stationary detector
        self._imu_buf = deque(maxlen=10)  # ~0.6s se IMU ~50Hz
        self._stationary = False
        self._stationary_dbg = {"acc_rms": 0.0, "gz_mean": 0.0, "rate_hz": 0.0, "n": 0}

        # HOLD mode (controlado externamente pelo nav)
        self._hold_map = False
        self._hold_enter_t = 0.0
        self._hold_reset_done = False

        # contadores (úteis p/ debug)
        self._lidar_accept_cnt = 0
        self._lidar_reject_cnt = 0
        self._lidar_reacquire_ok_cnt = 0
        self._lidar_reacquire_fail_cnt = 0

        # cache EMA para suavizar dx/dy
        self._ema_dx = 0.0
        self._ema_dy = 0.0

        # placeholders IMU latest
        self.gz_dps = 0.0
        self.ax_ms2 = 0.0
        self.ay_ms2 = 0.0

        log.info("PoseEstimator inicializado")

    # -----------------------------------------------------
    # HOLD API (chamado pelo nav)
    # -----------------------------------------------------
    def on_hold_map(self, enable: bool):
        """
        enable=True: entra em HOLD (não aplica correção XY), mas continua medindo qualidade
        enable=False: sai do HOLD
        """
        enable = bool(enable)
        if enable and not self._hold_map:
            self._hold_map = True
            self._hold_enter_t = time.time()
            self._hold_reset_done = False  # vamos resetar "uma vez" na próxima oportunidade
            self.last_reject_reason = "hold_map_enter"
        elif (not enable) and self._hold_map:
            self._hold_map = False
            self._hold_reset_done = False
            self.last_reject_reason = "hold_map_exit"

    # -----------------------------------------------------
    # IMU
    # -----------------------------------------------------
    def update_imu(self, yaw: float, gz_dps: float = 0.0, ax_ms2: float = 0.0, ay_ms2: float = 0.0, speed_cmd: float = 0.0,strafe_cmd: float = 0.0,turn_cmd: float = 0.0):
        self.gz_dps = float(gz_dps)
        self.ax_ms2 = float(ax_ms2)
        self.ay_ms2 = float(ay_ms2)
        self.speed_cmd=speed_cmd
        self.strafe_cmd=strafe_cmd
        self.turn_cmd = turn_cmd

        self.yaw_imu_rad = wrap_pi(yaw)

        self._imu_buf.append((time.time(), self.gz_dps, self.ax_ms2, self.ay_ms2))

    # -----------------------------------------------------
    # Interno: stationary detector IMU
    # -----------------------------------------------------
    def _is_stationary_imu(self) -> bool:
        """
        Detecção IMU estacionária mais robusta.

        Melhorias:
        - Não fica resetando enquanto o buffer enche
        - Usa janela temporal, mas com fallback inteligente
        - Ignora amostras inválidas / NaN
        - Usa histerese + score acumulado
        - Só muda estado após algumas confirmações
        """

        import time
        import numpy as np

        buf = getattr(self, "_imu_buf", None)
        if not buf:
            self._stationary_dbg = {"reason": "empty_buf"}
            return bool(getattr(self, "_stationary", False))

        try:
            data = list(buf)
        except Exception:
            self._stationary_dbg = {"reason": "buf_copy_fail"}
            return bool(getattr(self, "_stationary", False))

        # -------------------------------------------------
        # Limpeza básica
        # esperado: (t, gz, ax, ay)
        # -------------------------------------------------
        clean = []
        for v in data:
            try:
                t, gz, ax, ay = float(v[0]), float(v[1]), float(v[2]), float(v[3])
                if np.isfinite(t) and np.isfinite(gz) and np.isfinite(ax) and np.isfinite(ay):
                    clean.append((t, gz, ax, ay))
            except Exception:
                continue

        if len(clean) < 5:
            self._stationary_dbg = {"reason": "few_clean", "n": len(clean)}
            return bool(getattr(self, "_stationary", False))

        # garante ordem temporal
        clean.sort(key=lambda x: x[0])

        t_now = clean[-1][0]

        # -------------------------------------------------
        # Janela inteligente
        # -------------------------------------------------
        win_s = float(getattr(self, "imu_stationary_win_s", 0.45))
        warmup_min_samples = int(getattr(self, "imu_stationary_warmup_min_samples", 5))
        max_win_samples = int(getattr(self, "imu_stationary_max_samples", 80))

        win = [v for v in clean if (t_now - v[0]) <= win_s]

        # Se a janela temporal ficou pequena por jitter, usa as últimas amostras.
        # Isso evita "resetar toda hora".
        if len(win) < warmup_min_samples:
            win = clean[-max(warmup_min_samples, min(len(clean), max_win_samples)):]
            
        if len(win) < warmup_min_samples:
            self._stationary_dbg = {
                "reason": "warming",
                "n": len(win),
                "need": warmup_min_samples,
                "stationary": bool(getattr(self, "_stationary", False)),
            }
            return bool(getattr(self, "_stationary", False))

        # limita custo
        if len(win) > max_win_samples:
            win = win[-max_win_samples:]

        t0 = win[0][0]
        t1 = win[-1][0]
        dt = max(1e-6, t1 - t0)
        rate_hz = (len(win) - 1) / dt if len(win) > 1 else 0.0

        gz = np.asarray([v[1] for v in win], dtype=np.float32)
        ax = np.asarray([v[2] for v in win], dtype=np.float32)
        ay = np.asarray([v[3] for v in win], dtype=np.float32)

        # -------------------------------------------------
        # Métricas robustas
        # -------------------------------------------------

        # Usa mediana em vez de média para reduzir efeito de pico
        gz_abs = np.abs(gz)
        gz_med = float(np.median(gz_abs))
        gz_p90 = float(np.percentile(gz_abs, 90))

        # Remove componente DC da aceleração lateral/frontal
        ax_hp = ax - float(np.median(ax))
        ay_hp = ay - float(np.median(ay))

        acc_rms = float(np.sqrt(np.mean(ax_hp * ax_hp + ay_hp * ay_hp)))
        acc_p90 = float(np.percentile(np.sqrt(ax_hp * ax_hp + ay_hp * ay_hp), 90))

        # -------------------------------------------------
        # Thresholds
        # Ajuste conforme unidade real do seu IMU
        # -------------------------------------------------
        enter_acc = float(getattr(self, "imu_stationary_enter_acc", 0.050))
        exit_acc  = float(getattr(self, "imu_stationary_exit_acc",  0.10))

        enter_gz = float(getattr(self, "imu_stationary_enter_gz", 0.3))
        exit_gz  = float(getattr(self, "imu_stationary_exit_gz",  0.5))

        hard_gz = float(getattr(self, "imu_stationary_hard_gz", 3.5))

        # -------------------------------------------------
        # Score acumulado
        # -------------------------------------------------
        score = int(getattr(self, "_stationary_score", 0))
        score_max = int(getattr(self, "imu_stationary_score_max", 10))
        enter_score = int(getattr(self, "imu_stationary_enter_score", 7))
        exit_score = int(getattr(self, "imu_stationary_exit_score", 2))

        stationary_prev = bool(getattr(self, "_stationary", False))

        # Movimento forte: derruba rápido
        if gz_p90 > hard_gz:
            score = 0
            stationary = False
            reason = "hard_gz"
        else:
            if stationary_prev:
                # Para sair do estacionário, usa threshold mais alto
                moving_now = (acc_rms > exit_acc) or (gz_med > exit_gz) or (acc_p90 > exit_acc * 1.8)

                if moving_now:
                    score -= 2
                    reason = "exit_candidate"
                else:
                    score += 1
                    reason = "hold_stationary"

                score = max(0, min(score_max, score))
                stationary = score >= exit_score

            else:
                # Para entrar no estacionário, exige condição mais rígida
                still_now = (acc_rms < enter_acc) and (gz_med < enter_gz) and (acc_p90 < enter_acc * 2.0)

                if still_now:
                    score += 1
                    reason = "enter_candidate"
                else:
                    score -= 1
                    reason = "still_false"

                score = max(0, min(score_max, score))
                stationary = score >= enter_score

        self._stationary_score = score
        self._stationary = bool(stationary)

        self._stationary_dbg = {
            "stationary": bool(stationary),
            "score": int(score),
            "reason": reason,
            "n": int(len(win)),
            "dt": float(dt),
            "rate_hz": float(rate_hz),
            "acc_rms": float(acc_rms),
            "acc_p90": float(acc_p90),
            "gz_med": float(gz_med),
            "gz_p90": float(gz_p90),
        }

        # Debug rate-limited
        now = time.monotonic()
        last_print = float(getattr(self, "_stationary_last_print", 0.0))
        if now - last_print > 0.5 and bool(getattr(self.cfg, "debug_logs", False)):
            self._stationary_last_print = now
            #print("[IMU_STILL]", self._stationary_dbg)

        return bool(self._stationary)

    def _update_cmd_stall_detector(self, dt, stationary: bool) -> bool:
        """
        Detecta: existe comando de movimento, mas o carro continua parado pelo IMU.
        Retorna True se parece travado / sem sair do lugar.
        """

        import time
        import math

        now = time.monotonic()

        speed_cmd = float(getattr(self, "speed_cmd", 0.0))      # frente/trás
        strafe_cmd = float(getattr(self, "strafe_cmd", 0.0))    # lateral, se existir
        turn_cmd = float(getattr(self, "turn_cmd", 0.0))        # giro, se existir

        # ajuste conforme sua escala real de comando
        cmd_move_thr = float(getattr(self.cfg, "imu_stall_cmd_thr", 3.0))
        stall_time_s = float(getattr(self.cfg, "imu_stall_time_s", 0.35))

        cmd_mag = max(abs(speed_cmd), abs(strafe_cmd), abs(turn_cmd))

        has_move_cmd = cmd_mag > cmd_move_thr

        if has_move_cmd and stationary:
            if not hasattr(self, "_stall_cmd_t0"):
                self._stall_cmd_t0 = now

            stall_dt = now - self._stall_cmd_t0
            stalled = stall_dt >= stall_time_s
        else:
            self._stall_cmd_t0 = now
            stall_dt = 0.0
            stalled = False

        self._cmd_stalled = bool(stalled)
        self._cmd_stall_dbg = {
            "stalled": bool(stalled),
            "stationary": bool(stationary),
            "has_move_cmd": bool(has_move_cmd),
            "cmd_mag": float(cmd_mag),
            "stall_dt": float(stall_dt),
            "speed_cmd": float(speed_cmd),
            "strafe_cmd": float(strafe_cmd),
            "turn_cmd": float(turn_cmd),
        }

        return bool(stalled)
    # -----------------------------------------------------
    # Interno: atualizar velocidades
    # -----------------------------------------------------
    def _update_velocity(self):
        now = time.time()
        dt = now - self._last_pose_time
        if dt <= 1e-3:
            return

        dx = float(self.pose[0] - self._last_pose_for_vel[0])
        dy = float(self.pose[1] - self._last_pose_for_vel[1])

        vx_w = dx / dt
        vy_w = dy / dt

        th = float(self.pose[2])
        c, s = math.cos(th), math.sin(th)

        vx_b =  c * vx_w + s * vy_w
        vy_b = -s * vx_w + c * vy_w

        self.vx_world = float(vx_w)
        self.vy_world = float(vy_w)
        self.vx_body  = float(vx_b)
        self.vy_body  = float(vy_b)

        self._last_pose_for_vel[:] = self.pose
        self._last_pose_time = now

    # -----------------------------------------------------
    # Interno: throttle de logs
    # -----------------------------------------------------
    def _can_log_now(self) -> bool:
        hz = float(getattr(self.cfg, "log_throttle_hz", 5.0))
        if hz <= 0:
            return True
        period = 1.0 / hz
        now = time.time()
        if (now - self._last_log_time) >= period:
            self._last_log_time = now
            return True
        return False

    # -----------------------------------------------------
    # API pública: estado para logs
    # -----------------------------------------------------
    def get_state_info(self) -> dict:
        lidar_q = float(np.mean(self.score_hist)) if len(self.score_hist) > 0 else 0.0
        stationary_imu = bool(self._is_stationary_imu())

        # regra recomendada: pode atualizar mapper se stationary_imu (ou você pode incluir ROTATE-IN-PLACE no loop externo)
        allow_mapper_update = bool(stationary_imu)

        return {
            "x": float(self.pose[0]),
            "y": float(self.pose[1]),
            "theta_rad": float(self.pose[2]),

            "vx_body": float(self.vx_body),
            "vy_body": float(self.vy_body),
            "vx_world": float(self.vx_world),
            "vy_world": float(self.vy_world),

            "state": str(self.last_state),
            "lidar_quality": float(lidar_q),

            "lidar_ok": bool(self.last_lidar_ok),
            "last_score": float(self.last_score),
            "reject_reason": str(self.last_reject_reason),

            "lidar_last_step": float(self.last_step),
            "lidar_last_dx": float(self.last_dx),
            "lidar_last_dy": float(self.last_dy),

            "hold_map": bool(self._hold_map),
            "stationary_imu": bool(stationary_imu),
            "allow_mapper_update": bool(allow_mapper_update),

            "imu_acc_rms": float(self._stationary_dbg.get("acc_rms", 0.0)),
            "imu_gz_mean": float(self._stationary_dbg.get("gz_mean", 0.0)),

            "lidar_accept_cnt": int(self._lidar_accept_cnt),
            "lidar_reject_cnt": int(self._lidar_reject_cnt),
            "lidar_reacquire_ok_cnt": int(self._lidar_reacquire_ok_cnt),
            "lidar_reacquire_fail_cnt": int(self._lidar_reacquire_fail_cnt),

        }

    # -----------------------------------------------------
    # Update principal
    # -----------------------------------------------------
    def update(
        self,
        scan_rel: Optional[np.ndarray],
        dt: Optional[float] = None
    ):
        """
        Versão simples para validação do SLAM.

        Responsabilidades:
          1. gerar pose_pred
          2. chamar localizer
          3. validar resultado
          4. publicar pose_corr

        O localizer é responsável pela correção LiDAR.

        NÃO há:
          - segunda fusão
          - quality_gain
          - integração XY de acelerômetro
          - stationary IMU
          - ganho angular duplicado
        """

        now = time.perf_counter()

        # ============================================================
        # 0. DT
        # ============================================================
        if self.last_time is None:
            self.last_time = now

            self._vwx = 0.0
            self._vwy = 0.0

            self.last_state = "INIT"

            self._update_velocity()

            return tuple(self.pose)

        if dt is None:
            dt = now - self.last_time

        self.last_time = now

        dt = float(
            np.clip(
                dt,
                0.001,
                0.50
            )
        )

        # ============================================================
        # 1. ESTADO ATUAL
        # ============================================================
        x0 = float(self.pose[0])
        y0 = float(self.pose[1])
        th0 = wrap_pi(
            float(self.pose[2])
        )

        # ============================================================
        # 2. COMANDOS
        # ============================================================
        speed_cmd_cmps = float(
            getattr(
                self,
                "speed_cmd",
                0.0
            )
        )

        strafe_cmd_cmps = float(
            getattr(
                self,
                "strafe_cmd",
                0.0
            )
        )

        turn_cmd = float(
            getattr(
                self,
                "turn_cmd",
                0.0
            )
        )

        # ============================================================
        # 3. PREDIÇÃO XY
        # ============================================================

        kx = float(
            getattr(
                self.cfg,
                "cmd_vel_gain_x",
                1.0
            )
        )

        ky = float(
            getattr(
                self.cfg,
                "cmd_vel_gain_y",
                1.0
            )
        )

        vx_body = (
            speed_cmd_cmps
            / 100.0
            * kx
        )

        vy_body = (
            strafe_cmd_cmps
            / 100.0
            * ky
        )

        # ============================================================
        # 4. PREDIÇÃO THETA
        # ============================================================
        use_imu = (
            bool(
                getattr(
                    self.cfg,
                    "use_imu",
                    False
                )
            )
            and self.yaw_imu_rad is not None
        )

        if use_imu:

            yaw_offset = math.radians(
                float(
                    getattr(
                        self.cfg,
                        "yaw_offset_deg",
                        0.0
                    )
                )
            )

            theta_pred = wrap_pi(
                float(self.yaw_imu_rad)
                + yaw_offset
            )

        else:

            # IMPORTANTE:
            #
            # turn_cmd provavelmente NÃO é rad/s real.
            #
            # Aplicamos um fator explicitamente calibrável.

            turn_gain = float(
                getattr(
                    self.cfg,
                    "turn_cmd_gain",
                    1.0
                )
            )

            omega_pred = (
                turn_cmd
                * turn_gain
            )

            theta_pred = wrap_pi(
                th0
                + omega_pred * dt
            )

        # ============================================================
        # 5. INTEGRAÇÃO XY
        # ============================================================

        # orientação média entre início/fim
        dth = wrap_pi(
            theta_pred - th0
        )

        theta_mid = wrap_pi(
            th0 + 0.5 * dth
        )

        c = math.cos(theta_mid)
        s = math.sin(theta_mid)

        vx_world = (
            vx_body * c
            - vy_body * s
        )

        vy_world = (
            vx_body * s
            + vy_body * c
        )

        pred_x = (
            x0
            + vx_world * dt
        )

        pred_y = (
            y0
            + vy_world * dt
        )

        pose_pred = (
            pred_x,
            pred_y,
            theta_pred
        )

        # ============================================================
        # 6. SEM LIDAR
        # ============================================================

        use_lidar = bool(
            getattr(
                self.cfg,
                "use_lidar",
                True
            )
        )

        if (
            not use_lidar
            or scan_rel is None
            or self.localizer is None
        ):

            self.pose[0] = pred_x
            self.pose[1] = pred_y
            self.pose[2] = theta_pred

            self.last_state = "PREDICTION_ONLY"

            self._update_velocity()

            return tuple(self.pose)

        # ============================================================
        # 7. VALIDA SCAN
        # ============================================================

        scan = np.asarray(
            scan_rel,
            dtype=np.float32
        )

        if (
            scan.ndim != 2
            or scan.shape[1] < 2
            or scan.shape[0] < 30
        ):

            self.pose[0] = pred_x
            self.pose[1] = pred_y
            self.pose[2] = theta_pred

            self.last_state = "SCAN_INVALID"

            self._update_velocity()

            return tuple(self.pose)

        # ============================================================
        # 8. INFORMA COMANDOS AO LOCALIZER
        # ============================================================

        self.localizer.set_motion_hint(
            vx_cmps=speed_cmd_cmps,
            vy_cmps=strafe_cmd_cmps,
            w_rps=turn_cmd,
        )

        # ============================================================
        # 9. LOCALIZAÇÃO LIDAR
        # ============================================================

        pose_corr, score = (
            self.localizer.match_pose(
                pose_pred=pose_pred,
                scan_corr=scan,
                max_range=float(
                    getattr(
                        self.cfg,
                        "max_range_m",
                        6.0
                    )
                ),
                allow_theta_correction=True,
            )
        )

        score = float(score)

        # ============================================================
        # 10. VALIDA RESULTADO
        # ============================================================

        if (
            pose_corr is None
            or len(pose_corr) < 3
        ):

            self.pose[:] = [
                pred_x,
                pred_y,
                theta_pred
            ]

            self.last_state = "LIDAR_INVALID"

            self._update_velocity()

            return tuple(self.pose)

        corr_x = float(
            pose_corr[0]
        )

        corr_y = float(
            pose_corr[1]
        )

        corr_th = wrap_pi(
            float(
                pose_corr[2]
            )
        )

        valid = (
            math.isfinite(corr_x)
            and math.isfinite(corr_y)
            and math.isfinite(corr_th)
            and math.isfinite(score)
        )

        if not valid:

            self.pose[:] = [
                pred_x,
                pred_y,
                theta_pred
            ]

            self.last_state = "LIDAR_NAN"

            self._update_velocity()

            return tuple(self.pose)

        # ============================================================
        # 11. SCORE MÍNIMO
        # ============================================================

        min_score = float(
            getattr(
                self.cfg,
                "min_score",
                0.20
            )
        )

        if score < min_score:

            self.pose[:] = [
                pred_x,
                pred_y,
                theta_pred
            ]

            self.last_state = "LIDAR_SCORE_LOW"

            self._update_velocity()

            return tuple(self.pose)

        # ============================================================
        # 12. GATING APENAS PARA ERROS ABSURDOS
        # ============================================================

        dx = corr_x - pred_x
        dy = corr_y - pred_y

        dxy = math.hypot(
            dx,
            dy
        )

        dtheta = wrap_pi(
            corr_th
            - theta_pred
        )

        max_translation = float(
            getattr(
                self.cfg,
                "max_translation_m",
                0.30
            )
        )

        max_yaw = math.radians(
            float(
                getattr(
                    self.cfg,
                    "max_yaw_correction_deg",
                    45.0
                )
            )
        )

        if (
            dxy > max_translation
            or abs(dtheta) > max_yaw
        ):

            self.pose[:] = [
                pred_x,
                pred_y,
                theta_pred
            ]

            self.last_state = "LIDAR_OUTLIER"

            self._update_velocity()

            return tuple(self.pose)

        # ============================================================
        # 13. ACEITA DIRETAMENTE A POSE DO LOCALIZER
        # ============================================================

        self.pose[0] = corr_x
        self.pose[1] = corr_y
        self.pose[2] = corr_th

        self.last_score = score
        self.score_hist.append(
            score
        )

        self.last_state = "LIDAR_ACCEPTED"

        # ============================================================
        # 14. VELOCIDADE
        # ============================================================

        self._update_velocity()

        # ============================================================
        # 15. DEBUG TEMPORÁRIO
        # ============================================================
        if self.cfg.debug_logs:
            print(
                "[POSE] "
                f"dt={dt*1000:.0f}ms "
                f"cmd=({speed_cmd_cmps:+.1f},"
                f"{strafe_cmd_cmps:+.1f},"
                f"{turn_cmd:+.3f}) "
                f"pred=("
                f"{pred_x:+.3f},"
                f"{pred_y:+.3f},"
                f"{math.degrees(theta_pred):+.2f}deg) "
                f"lidar=("
                f"{corr_x:+.3f},"
                f"{corr_y:+.3f},"
                f"{math.degrees(corr_th):+.2f}deg) "
                f"res=("
                f"{dx:+.3f},"
                f"{dy:+.3f},"
                f"{math.degrees(dtheta):+.2f}deg) "
                f"score={score:.3f}"
            )

        return tuple(self.pose)
    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new.Pose

        self.localizer.sigma_m=self.cfg.sigma_m
        self.localizer.q_min_apply=self.cfg.q_min_apply
        self.localizer.max_corr_per_frame_m= self.cfg.max_translation_m
        self.localizer.max_yaw_corr_deg = self.cfg.max_yaw_corr_deg
        self.localizer.match_max_range_m = self.cfg.max_range_m
        self.localizer.use_lidar_yaw_deg = self.cfg.use_lidar_yaw_deg
        self.localizer.refine_iters = self.cfg.refine_iters
        self.localizer.imu_ax_gaindebug= self.cfg.debug_logs,
