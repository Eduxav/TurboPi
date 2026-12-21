#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
BNO055 - Yaw Lite (IMU_PLUS / No-Mag) ✅ leve / ✅ robusto em lateral brusco

Melhorias incluídas (robustez):
1) Se perder gyro por alguns frames -> NÃO zera: faz HOLD do último yaw_rate válido por curto tempo.
2) Se perder por mais tempo -> DECAY suave do yaw_rate -> 0 (não "step" pra 0).
3) Se perda persistir por muito tempo -> tenta RECOVER: reinit do módulo (recria driver I2C + BNO).
4) Detecção de leitura "stuck" (valor idêntico por tempo demais) e outlier de dps.
5) Logs com rate-limit (sem spam que quebra timing).

OBS:
- "heading" continua existindo para compatibilidade, mas é yaw local (sem magnetômetro).
- Reinit é “best effort” (BNO055 às vezes trava no I2C; recriar objeto costuma resolver).
"""

import math
import time
import json
import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple, Any

import board
import busio
import adafruit_bno055

from app_config import calconfig
cfg = calconfig.load_config()


# ------------------------- helpers -------------------------

def wrap_360(x: float) -> float:
    return (float(x) + 360.0) % 360.0

def wrap_180(x: float) -> float:
    return (float(x) + 180.0) % 360.0 - 180.0

def _is_vec3(v: Any) -> bool:
    return (
        v is not None
        and isinstance(v, (tuple, list))
        and len(v) == 3
        and all(isinstance(x, (int, float)) and math.isfinite(float(x)) for x in v)
    )

def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else hi if x > hi else x

def cardinal_8(deg: float) -> str:
    dirs = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
    deg = wrap_360(deg)
    idx = int((deg + 22.5) // 45) % 8
    return dirs[idx]


# ------------------------- state snapshot -------------------------

@dataclass(frozen=True)
class IMUState:
    t: float
    yaw_int_deg: float
    yaw_zero_deg: float
    yaw_rate_dps: float
    gyro_bias_dps: float

    heading_deg: float
    heading_valid: bool
    calib: Tuple[int, int, int, int]

    lin_ax: float
    lin_ay: float
    lin_az: float
    lin_bx: float
    lin_by: float
    lin_bz: float

    # debug/robust extras (úteis pra logs)
    gyro_ok: bool
    gyro_age_s: float
    imu_resets: int


# ------------------------- class -------------------------

class BNO055:
    def __init__(
        self,
        # rates
        rate_hz: float = 200.0,

        # filtros/ganhos
        yaw_deadband_dps: float = 0.10,
        bias_tau_s: float = 0.2,
        bias_gate_dps: float = 2.0,

        # gates anti-“lateral brusco”
        accel_gate_ms2: float = 0.8,
        gyro_gate_dps: float = 35.0,

        # persistência simples (opcional)
        calibration_file: str = "bno055_calibration.json",
        auto_save: bool = True,
        save_period_s: float = 20.0,

        # I2C
        i2c_address: int = 0x29,
        i2c_freq: int = 400_000,
        i2c_timeout_s: float = 3.0,

        # linear accel bias
        accel_bias_enable: bool = True,
        accel_deadband_ms2: float = 0.02,
        accel_bias_tau_s: float = 3.0,
        accel_bias_max_abs_ms2: float = 0.8,

        # ---------------- robust parameters ----------------
        gyro_max_abs_dps: float = 800.0,        # sanity
        gyro_hold_sec: float = 0.20,            # segura último yaw_rate válido por até 200ms
        gyro_decay_sec: float = 0.10,           # depois decai pra 0 ao longo de 400ms
        gyro_stuck_sec: float = 0.04,           # valor idêntico por ~0.8s => considera travado
        gyro_ema_alpha: float = 1.00,            # suaviza yaw_rate (0..1)

        recover_after_sec: float = 1.50,        # se gyro ruim por > isso, tenta reinit
        recover_cooldown_sec: float = 2.0,      # evita reset em loop
        max_recover_per_min: int = 6,           # corta resets agressivos

        debug: bool = False,
    ):
        self.debug = bool(debug)
        self.cfg = cfg
        calconfig.subscribe(self)

        # montagem / cfg
        self.yaw_sign = 1.0 if float(self.cfg.IMU.yaw_sign) >= 0 else -1.0

        self.mag_declination_deg = float(getattr(self.cfg.IMU, "mag_declination_deg", 0.0))
        self.yaw_offset_auto_deg = float(getattr(self.cfg.IMU, "yaw_offset_auto_deg", 0.0))

        self.rate_hz = float(rate_hz)

        self.yaw_deadband_dps = float(yaw_deadband_dps)
        self.bias_tau_s = float(bias_tau_s)
        self.bias_gate_dps = float(bias_gate_dps)

        self.accel_gate_ms2 = float(accel_gate_ms2)
        self.gyro_gate_dps = float(gyro_gate_dps)

        self.calibration_file = Path("/home/pi/RaspBot_V1.1") / str(calibration_file)
        self._boot_mono = time.monotonic()
        self._autosave_min_uptime_s = 12.0
        self.save_period_s = float(save_period_s)
        self.auto_save = bool(auto_save)
        self._last_save_t = 0.0

        self.accel_bias_enable = bool(accel_bias_enable)
        self.accel_deadband_ms2 = float(accel_deadband_ms2)
        self.accel_bias_tau_s = float(accel_bias_tau_s)
        self.accel_bias_max_abs_ms2 = float(accel_bias_max_abs_ms2)

        # robust params
        self.gyro_max_abs_dps = float(gyro_max_abs_dps)
        self.gyro_hold_sec = float(gyro_hold_sec)
        self.gyro_decay_sec = float(gyro_decay_sec)
        self.gyro_stuck_sec = float(gyro_stuck_sec)
        self.gyro_ema_alpha = float(_clamp(gyro_ema_alpha, 0.0, 1.0))

        self.recover_after_sec = float(recover_after_sec)
        self.recover_cooldown_sec = float(recover_cooldown_sec)
        self.max_recover_per_min = int(max(1, max_recover_per_min))

        # ---- accel filter state ----
        self._ax_f = 0.0
        self._ay_f = 0.0
        self._az_f = 0.0
        self._a_norm_f = 0.0

        # opcional: tracking de outliers
        self._ax_prev = 0.0
        self._ay_prev = 0.0
        self._az_prev = 0.0
        
        # i2c config
        self.i2c_address = int(i2c_address)
        self.i2c_freq = int(i2c_freq)
        self.i2c_timeout_s = float(i2c_timeout_s)

        # internal recover stats
        self._last_recover_t = 0.0
        self._recover_times = []  # monotonic timestamps
        self._imu_resets = 0

        # ---------- init I2C + IMU ----------
        self.i2c = None
        self.imu = None
        self._init_hw()

        try:
            calconfig.subscribe(self)
        except Exception:
            pass

        now = time.perf_counter()
        self._state = IMUState(
            t=now,
            yaw_int_deg=0.0,
            yaw_zero_deg=0.0,
            yaw_rate_dps=0.0,
            gyro_bias_dps=0.0,
            heading_deg=0.0,
            heading_valid=False,
            calib=(-1, -1, -1, -1),
            lin_ax=0.0, lin_ay=0.0, lin_az=0.0,
            lin_bx=0.0, lin_by=0.0, lin_bz=0.0,
            gyro_ok=False,
            gyro_age_s=999.0,
            imu_resets=self._imu_resets,
        )

        self._running = False
        self._thread = None

        self._load_calibration()
        self.zero_yaw()
        self.start()

    # -------------------- HW init / recover --------------------

    def _init_i2c(self):
        # cria/recria bus I2C
        t0 = time.monotonic()
        i2c = busio.I2C(board.SCL, board.SDA, frequency=int(self.i2c_freq))
        while not i2c.try_lock():
            if time.monotonic() - t0 > float(self.i2c_timeout_s):
                break
            time.sleep(0.01)
        try:
            i2c.unlock()
        except Exception:
            pass
        return i2c

    def _init_hw(self):
        # best effort: recria i2c e bno
        try:
            self.i2c = self._init_i2c()
            self.imu = adafruit_bno055.BNO055_I2C(self.i2c, address=int(self.i2c_address))

            # IMU_PLUS mode (no mag)
            try:
                if hasattr(adafruit_bno055, "IMUPLUS_MODE"):
                    self.imu.mode = adafruit_bno055.IMUPLUS_MODE
                else:
                    self.imu.mode = adafruit_bno055.NDOF_MODE
                time.sleep(0.05)
            except Exception:
                pass

            # external crystal
            try:
                if hasattr(self.imu, "set_external_crystal"):
                    self.imu.set_external_crystal(True)
                    time.sleep(0.02)
            except Exception:
                pass

            if self.debug:
                print(f"[BNO055YawLite] HW init ok addr=0x{self.i2c_address:02X} freq={self.i2c_freq}")

        except Exception as e:
            self.imu = None
            if self.debug:
                print("[BNO055YawLite] HW init FAIL:", e)

    def _recover_hw(self, reason: str):
        now = time.monotonic()

        # cooldown
        if (now - float(self._last_recover_t)) < float(self.recover_cooldown_sec):
            return False

        # limit per minute
        self._recover_times = [t for t in self._recover_times if (now - t) < 60.0]
        if len(self._recover_times) >= self.max_recover_per_min:
            if self.debug:
                print(f"[BNO055YawLite] recover rate-limited ({len(self._recover_times)}/min) reason={reason}")
            self._last_recover_t = now
            return False

        self._last_recover_t = now
        self._recover_times.append(now)
        self._imu_resets += 1

        if self.debug:
            print(f"[BNO055YawLite] RECOVER #{self._imu_resets} reason={reason}")

        # tenta reiniciar (best effort)
        try:
            # tentativa de soft reset (nem sempre existe / funciona)
            try:
                if self.imu is not None and hasattr(self.imu, "mode"):
                    self.imu.mode = adafruit_bno055.CONFIG_MODE
                    time.sleep(0.03)
            except Exception:
                pass

            # recria hw
            self._init_hw()
            return self.imu is not None

        except Exception:
            return False

    # -------------------- cfg callback --------------------

    def on_calibration_update(self, cfg_new):
        imu_cfg = cfg_new.IMU
        self.yaw_sign = 1.0 if float(getattr(imu_cfg, "yaw_sign", self.yaw_sign)) >= 0 else -1.0
        self.mag_declination_deg = float(getattr(imu_cfg, "mag_declination_deg", self.mag_declination_deg))
        self.yaw_offset_auto_deg = float(getattr(imu_cfg, "yaw_offset_auto_deg", self.yaw_offset_auto_deg))
        self.cfg=cfg_new
    # -------------------- public api --------------------

    def start(self):
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        if self.debug:
            print(f"[BNO055YawLite] ON mode=IMU_PLUS rate={self.rate_hz:.1f}Hz")

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self.auto_save:
            self.save_calibration()
        if self.debug:
            print("[BNO055YawLite] OFF")

    def __del__(self):
        try:
            self.stop()
        except Exception:
            pass

    def zero_yaw(self):
        s = self._state
        self._state = IMUState(
            t=s.t,
            yaw_int_deg=s.yaw_int_deg,
            yaw_zero_deg=s.yaw_int_deg,
            yaw_rate_dps=s.yaw_rate_dps,
            gyro_bias_dps=s.gyro_bias_dps,
            heading_deg=s.heading_deg,
            heading_valid=False,
            calib=s.calib,
            lin_ax=float(s.lin_ax), lin_ay=float(s.lin_ay), lin_az=float(s.lin_az),
            lin_bx=float(s.lin_bx), lin_by=float(s.lin_by), lin_bz=float(s.lin_bz),
            gyro_ok=s.gyro_ok,
            gyro_age_s=s.gyro_age_s,
            imu_resets=self._imu_resets,
        )

    def get_yaw_relative_deg(self) -> float:
        s = self._state
        yaw = wrap_360(s.yaw_int_deg - s.yaw_zero_deg)
        return wrap_360(yaw + float(self.yaw_offset_auto_deg))

    def get_yaw_relative_deg_signed(self) -> float:
        return wrap_180(self.get_yaw_relative_deg())

    def get_calib_tuple(self) -> Tuple[int, int, int, int]:
        return self._state.calib

    def get_calib(self):
        return self.get_calib_tuple()

    def get_gyro_dps(self) -> Tuple[float, float, float]:
        return (0.0, 0.0, float(self._state.yaw_rate_dps))

    def get_linear_accel_ms2(self) -> Tuple[float, float, float]:
        s = self._state
        ax = float(s.lin_ax) - float(s.lin_bx)
        ay = float(s.lin_ay) - float(s.lin_by)
        az = float(s.lin_az) - float(s.lin_bz)
        db = float(self.accel_deadband_ms2)
        ax = 0.0 if abs(ax) < db else ax
        ay = 0.0 if abs(ay) < db else ay
        az = 0.0 if abs(az) < db else az
        return (ax, ay, az)

    def is_motion_calm(self) -> bool:
        ax, ay, az = self.get_linear_accel_ms2()
        a_norm = math.sqrt(ax*ax + ay*ay + az*az)
        gz = float(self._state.yaw_rate_dps)
        return (a_norm <= float(self.accel_gate_ms2)) and (abs(gz) <= float(self.gyro_gate_dps))

    def heading_is_valid(self) -> bool:
        return False

    def get_heading_deg(self) -> float:
        return float(self.get_yaw_relative_deg())

    def get_heading_cardinal(self) -> str:
        return cardinal_8(self.get_heading_deg())

    # -------------------- persistence --------------------

    def _load_calibration(self):
        if not self.calibration_file.exists():
            if self.debug:
                print(f"[CAL] file not found: {self.calibration_file}")
            return

        try:
            data = json.loads(self.calibration_file.read_text())

            gb = data.get("gyro_bias_dps", None)
            if not isinstance(gb, (int, float)) or not math.isfinite(float(gb)):
                gb = 0.0

            lab = data.get("lin_acc_bias", None)
            if isinstance(lab, (list, tuple)) and len(lab) == 3:
                bx, by, bz = float(lab[0]), float(lab[1]), float(lab[2])
                if not (math.isfinite(bx) and math.isfinite(by) and math.isfinite(bz)):
                    bx = by = bz = 0.0
            else:
                bx = by = bz = 0.0

            s = self._state
            self._state = IMUState(
                t=s.t,
                yaw_int_deg=s.yaw_int_deg,
                yaw_zero_deg=s.yaw_zero_deg,
                yaw_rate_dps=s.yaw_rate_dps,
                gyro_bias_dps=float(gb),
                heading_deg=s.heading_deg,
                heading_valid=False,
                calib=s.calib,
                lin_ax=s.lin_ax, lin_ay=s.lin_ay, lin_az=s.lin_az,
                lin_bx=float(bx), lin_by=float(by), lin_bz=float(bz),
                gyro_ok=s.gyro_ok,
                gyro_age_s=s.gyro_age_s,
                imu_resets=self._imu_resets,
            )

            print(
                f"[CAL] loaded gyro_bias={float(gb):+.4f} "
                f"yaw_offset_auto={self.yaw_offset_auto_deg:+.2f} "
                f"lin_bias=({bx:+.4f},{by:+.4f},{bz:+.4f}) from {self.calibration_file}"
            )

        except Exception as e:
            print(f"[CAL] ERRO load: {e}")

    def save_calibration(self):
        try:
            s = self._state
            data = {
                "timestamp": time.time(),
                "version": 4,
                "mode": "IMU_PLUS",
                "gyro_bias_dps": float(s.gyro_bias_dps),
                "lin_acc_bias": [float(s.lin_bx), float(s.lin_by), float(s.lin_bz)],
            }

            tmp = self.calibration_file.with_suffix(self.calibration_file.suffix + ".tmp")
            tmp.write_text(json.dumps(data, indent=2))
            tmp.replace(self.calibration_file)

            if self.debug:
                print(f"[CAL] saved {self.calibration_file}")

        except Exception as e:
            print(f"[CAL] ERRO save: {e}")

    # -------------------- internals --------------------

    def _safe_get(self, attr: str):
        try:
            if self.imu is None:
                return None
            return getattr(self.imu, attr, None)
        except Exception:
            return None

    def _read_calib(self) -> Tuple[int, int, int, int]:
        c = self._safe_get("calibration_status")
        if not (isinstance(c, (tuple, list)) and len(c) == 4):
            return (-1, -1, -1, -1)
        try:
            return (int(c[0]), int(c[1]), int(c[2]), int(c[3]))
        except Exception:
            return (-1, -1, -1, -1)

    def _loop(self):
        dt_target = 1.0 / max(20.0, float(self.rate_hz))
        t_next = time.perf_counter()
        t_prev = t_next

        # robust state
        last_good_rate = 0.0
        last_good_t = t_prev
        yaw_rate_f = 0.0
        bad_count = 0

        # stuck detection
        last_raw = None
        same_raw_count = 0
        stuck_n = int(max(10, self.rate_hz * float(self.gyro_stuck_sec)))

        # log limiter
        last_log_t = 0.0
        log_period_s = 0.5

        while self._running:
            now = time.perf_counter()
            if now < t_next:
                time.sleep(min(0.002, t_next - now))
                continue

            # agenda próximo tick (reduz drift)
            t_next += dt_target
            if now - t_next > 0.25:
                t_next = now + dt_target

            dt_real = now - t_prev
            t_prev = now
            if dt_real <= 0.0:
                dt_real = dt_target
            if dt_real > 0.05:
                dt_real = 0.05

            # ---------------- gyro robust read ----------------
            gyro = self._safe_get("gyro")  # rad/s
            good = False
            yaw_rate_raw_dps = None

            if _is_vec3(gyro):
                try:
                    _, _, gz_rs = map(float, gyro)
                    raw_dps = self.yaw_sign * math.degrees(gz_rs)

                    # stuck
                    if last_raw is not None and raw_dps == last_raw:
                        same_raw_count += 1
                    else:
                        same_raw_count = 0
                    last_raw = raw_dps

                    # sanity / stuck
                    if abs(raw_dps) <= float(self.gyro_max_abs_dps) and same_raw_count < stuck_n:
                        yaw_rate_raw_dps = raw_dps
                        good = True
                except Exception:
                    good = False

            if good:
                bad_count = 0
                last_good_rate = float(yaw_rate_raw_dps)
                last_good_t = now

                # deadband no raw
                if abs(last_good_rate) < float(self.yaw_deadband_dps):
                    last_good_rate = 0.0

                # suaviza (EMA)
                a = float(self.gyro_ema_alpha)
                yaw_rate_f = (1.0 - a) * yaw_rate_f + a * last_good_rate

            else:
                bad_count += 1
                age = now - last_good_t

                # HOLD -> DECAY -> 0 (nunca step pra 0)
                if age <= float(self.gyro_hold_sec):
                    yaw_rate_f = last_good_rate
                elif age <= (float(self.gyro_hold_sec) + float(self.gyro_decay_sec)):
                    k = 1.0 - (age - float(self.gyro_hold_sec)) / float(self.gyro_decay_sec)
                    k = _clamp(k, 0.0, 1.0)
                    yaw_rate_f = last_good_rate * k
                else:
                    yaw_rate_f = 0.0

                # log rate-limited
                if self.debug and (now - last_log_t) >= log_period_s:
                    last_log_t = now
                    print(f"[IMU] gyro bad age={age:.3f}s cnt={bad_count} gyro={gyro}")

                # recover se longo
                if age > float(self.recover_after_sec):
                    self._recover_hw(reason=f"gyro_age={age:.2f}s")
                    # dá um respiro após tentar recover
                    last_good_t = now

            gyro_age_s = now - last_good_t
            gyro_ok = (gyro_age_s <= float(self.gyro_hold_sec))

            # ---------------- linear accel ----------------
            lin = self._safe_get("linear_acceleration")
            ax = ay = az = 0.0
            a_norm = 0.0
            if _is_vec3(lin):
                ax, ay, az = map(float, lin)
                ax = ax ; ay = -1*ay
                a_norm = math.sqrt(ax*ax + ay*ay + az*az)

            # ---- params ----
            tau_a   = float(getattr(self.cfg.IMU, "accel_lpf_tau_s", 0.18))
            tau_n   = float(getattr(self.cfg.IMU, "accel_norm_lpf_tau_s", 0.30))
            dead_a  = float(getattr(self.cfg.IMU, "accel_dead_ms2", 0.05))
            amax    = float(getattr(self.cfg.IMU, "accel_abs_max_ms2", 20.0))
            dv_max  = float(getattr(self.cfg.IMU, "accel_spike_max_dv_ms2", 6.0))

            # ---- init filter states once ----
            if not hasattr(self, "_ax_f"):
                self._ax_f = 0.0
                self._ay_f = 0.0
                self._az_f = 0.0
                self._a_norm_f = 0.0
                self._ax_prev = 0.0
                self._ay_prev = 0.0
                self._az_prev = 0.0

            # ---- clamp absolute (protege leitura absurda) ----
            ax = _clamp(ax, -amax, amax)
            ay = _clamp(ay, -amax, amax)
            az = _clamp(az, -amax, amax)

            # ---- spike clamp por frame (protege picos de vibração/leituras) ----
            # escala dv_max com dt (se dt menor, dv permitido menor)
            dt_s = float(dt_real)
            dv_lim = dv_max * max(0.5, min(2.0, dt_s / (1.0/33.0)))  # referência ~50Hz
            ax = _clamp(ax, self._ax_prev - dv_lim, self._ax_prev + dv_lim)
            ay = _clamp(ay, self._ay_prev - dv_lim, self._ay_prev + dv_lim)
            az = _clamp(az, self._az_prev - dv_lim, self._az_prev + dv_lim)
            self._ax_prev, self._ay_prev, self._az_prev = ax, ay, az

            # ---- EMA com tau (independente da taxa) ----
            # k = 1 - exp(-dt/tau)
            tau_a = max(0.02, tau_a)
            k_a = 1.0 - math.exp(-dt_s / tau_a)
            self._ax_f = (1.0 - k_a) * self._ax_f + k_a * ax
            self._ay_f = (1.0 - k_a) * self._ay_f + k_a * ay
            self._az_f = (1.0 - k_a) * self._az_f + k_a * az

            # ---- deadzone (depois do LPF) ----
            if abs(self._ax_f) < dead_a: self._ax_f = 0.0
            if abs(self._ay_f) < dead_a: self._ay_f = 0.0
            if abs(self._az_f) < dead_a: self._az_f = 0.0

            # ---- norma filtrada (mais lenta p/ gates) ----
            a_norm_f_raw = math.sqrt(self._ax_f*self._ax_f + self._ay_f*self._ay_f + self._az_f*self._az_f)
            tau_n = max(0.05, tau_n)
            k_n = 1.0 - math.exp(-dt_s / tau_n)
            self._a_norm_f = (1.0 - k_n) * self._a_norm_f + k_n * a_norm_f_raw

            # exporta (use estes no resto do código)
            ax_f, ay_f, az_f = self._ax_f, self._ay_f, self._az_f
            a_norm_f = self._a_norm_f
            s = self._state
            lin_bx, lin_by, lin_bz = float(s.lin_bx), float(s.lin_by), float(s.lin_bz)

            if self.accel_bias_enable and (a_norm_f <= float(self.accel_gate_ms2)) and (abs(yaw_rate_f) <= float(self.gyro_gate_dps)):
                tau = max(0.5, float(self.accel_bias_tau_s))
                k = 1.0 - math.exp(-dt_real / tau)
                lin_bx = (1.0 - k) * lin_bx + k * ax_f
                lin_by = (1.0 - k) * lin_by + k * ay_f
                lin_bz = (1.0 - k) * lin_bz + k * az_f
                m = float(self.accel_bias_max_abs_ms2)
                lin_bx = _clamp(lin_bx, -m, m)
                lin_by = _clamp(lin_by, -m, m)
                lin_bz = _clamp(lin_bz, -m, m)

            # aprende bias do gyro quando calmo
            bias = float(s.gyro_bias_dps)
            if (a_norm <= float(self.accel_gate_ms2)) and (abs(yaw_rate_f) <= float(self.bias_gate_dps)):
                tau = max(0.3, float(self.bias_tau_s))
                k = 1.0 - math.exp(-dt_real / tau)
                bias = (1.0 - k) * bias + k * float(yaw_rate_f)

            # integra yaw com yaw_rate robusto
            yaw_corr_dps = float(yaw_rate_f) - float(bias)
            yaw_int = wrap_360(float(s.yaw_int_deg) + yaw_corr_dps * dt_real)

            calib = self._read_calib()

            # snapshot atômico
            self._state = IMUState(
                t=now,
                yaw_int_deg=float(yaw_int),
                yaw_zero_deg=float(s.yaw_zero_deg),
                yaw_rate_dps=float(yaw_corr_dps),
                gyro_bias_dps=float(bias),

                heading_deg=float(yaw_int),
                heading_valid=False,
                calib=calib,

                lin_ax=float(ax_f), lin_ay=float(ay_f), lin_az=float(az_f),
                lin_bx=float(lin_bx), lin_by=float(lin_by), lin_bz=float(lin_bz),

                gyro_ok=bool(good),
                gyro_age_s=float(gyro_age_s),
                imu_resets=int(self._imu_resets),
            )

            # autosave leve
            if self.auto_save:
                up = time.monotonic() - self._boot_mono
                if up >= self._autosave_min_uptime_s:
                    if (time.time() - self._last_save_t) >= float(self.save_period_s):
                        self._last_save_t = time.time()
                        if self.is_motion_calm():
                            self.save_calibration()


    # ------------------------- test main -------------------------

def main():
    import argparse
    parser = argparse.ArgumentParser(description="Teste BNO055YawLite IMU_PLUS (robusto) - TurboPi")
    parser.add_argument("--addr", type=lambda x: int(x, 0), default=0x29)
    parser.add_argument("--rate", type=float, default=200.0)
    parser.add_argument("--debug", action="store_true")
    args = parser.parse_args()

    imu = None
    stop = False

    def kb_thread():
        nonlocal stop, imu
        print("\nComandos: [z]=zero yaw  [s]=save calib  [q]=quit\n")
        while not stop:
            try:
                c = input().strip().lower()
            except EOFError:
                c = "q"
            if c == "z" and imu is not None:
                imu.zero_yaw()
                print("✅ zero_yaw()")
            elif c == "s" and imu is not None:
                imu.save_calibration()
                print("✅ save_calibration()")
            elif c == "q":
                stop = True
                return

    try:
        imu = BNO055(
            i2c_address=args.addr,
            rate_hz=args.rate,
            debug=args.debug,
        )

        t0 = time.time()
        last = 0.0
        threading.Thread(target=kb_thread, daemon=True).start()

        while not stop:
            now = time.time()
            if now - last < 0.10:
                time.sleep(0.01)
                continue
            last = now

            yaw = imu.get_yaw_relative_deg()
            yaw_s = imu.get_yaw_relative_deg_signed()
            card = imu.get_heading_cardinal()
            calib = imu.get_calib_tuple()
            gz = imu.get_gyro_dps()
            ax, ay, az = imu.get_linear_accel_ms2()
            calm = imu.is_motion_calm()
            s = imu._state

            print(
                f"t={now - t0:6.1f}s  "
                f"yaw_rel={yaw:6.1f}° (signed {yaw_s:+6.1f}°) {card:>2}  "
                f"gz={gz[2]:+7.2f} dps  "
                f"lin=({ax:+.2f},{ay:+.2f},{az:+.2f}) m/s²  "
                f"calm={int(calm)}  "
                f"gyro_age={s.gyro_age_s:.2f}s ok={int(s.gyro_ok)}  "
                f"resets={s.imu_resets}  "
                f"calib={calib}"
            )

    except KeyboardInterrupt:
        stop = True
    except Exception as e:
        print("[TEST] ERRO:", e)
    finally:
        stop = True
        try:
            if imu is not None:
                imu.stop()
        except Exception:
            pass
        print("bye.")


if __name__ == "__main__":
    main()
