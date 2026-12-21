#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from smbus2 import SMBus
import time
from typing import Optional, Tuple, List
from app_config import calconfig

cfg = calconfig.load_config()


class BatteryINA226:
    # INA226 registers
    REG_CONFIG      = 0x00
    REG_SHUNT_V     = 0x01
    REG_VBUS        = 0x02
    REG_POWER       = 0x03
    REG_CURRENT     = 0x04
    REG_CALIBRATION = 0x05
    REG_MASK_ENABLE = 0x06
    REG_ALERT_LIMIT = 0x07
    REG_MANUF_ID    = 0xFE
    REG_DIE_ID      = 0xFF

    # INA226 scales
    VBUS_LSB_V  = 1.25e-3      # 1.25 mV/LSB
    SHUNT_LSB_V = 2.5e-6       # 2.5 uV/LSB

    def __init__(
        self,
        i2c_bus: int = 1,
        address: int = 0x40,
        shunt_ohms: float = 0.1,
        current_lsb_a: float = 100e-6,
    ):
        self.cfg = cfg
        calconfig.subscribe(self)

        self.bus_id = i2c_bus
        self.address = address
        self.bus = SMBus(i2c_bus)

        # INA226 específico
        self.shunt_ohms = float(shunt_ohms)          # R100 = 0.1 ohm
        self.CURRENT_LSB_A = float(current_lsb_a)    # 100 uA/LSB
        self.POWER_LSB_W = 25.0 * self.CURRENT_LSB_A

        # Calibration register = 0.00512 / (Current_LSB * Rshunt)
        self.calibration = int(0.00512 / (self.CURRENT_LSB_A * self.shunt_ohms))

        self._configure_ina226()

        # filtros
        self.v_f: Optional[float] = None
        self.i_f: Optional[float] = None
        self._last_t: Optional[float] = None

        # SOC / status
        self.soc: Optional[int] = 0
        self.status: str = "unknown"
        self.countdesconnect = 1

        # sag opcional por corrente
        self.sag_k_i_base = float(getattr(self.cfg.battery, "sag_k_i_base", 0.00))
        self.sag_k_i_extra = float(getattr(self.cfg.battery, "sag_k_i_extra", 0.00))

        # SOC híbrido
        self.soc_energy: Optional[float] = None
        self.soc_ocv_last: Optional[float] = None
        self._last_soc_t: Optional[float] = None

        # pack 2S
        self.capacity_ah = float(getattr(self.cfg.battery, "capacity_ah", 3.0))
        self.v_nom = float(getattr(self.cfg.battery, "v_nom", 7.4))
        self.capacity_wh = self.v_nom * self.capacity_ah

        # eficiências
        self.eta_charge = float(getattr(self.cfg.battery.soc_fusion, "eta_charge", 0.92))
        self.eta_discharge = float(getattr(self.cfg.battery.soc_fusion, "eta_discharge", 1.00))

        # thresholds para fusão
        sf = self.cfg.battery.soc_fusion
        self.i_idle_a = float(getattr(sf, "i_idle_a", 0.12))
        self.ocv_snap_a = float(getattr(sf, "ocv_snap_a", 0.08))
        self.k_drift = float(getattr(sf, "k_drift", 0.03))

        self.w_ocv_charge = float(getattr(sf, "w_ocv_charge", 0.10))
        self.w_ocv_discharge = float(getattr(sf, "w_ocv_discharge", 0.65))
        self.w_ocv_idle = float(getattr(sf, "w_ocv_idle", 0.85))

        self.i_ocv_ok = float(getattr(sf, "i_ocv_ok", 0.12))
        self.i_ocv_fade = float(getattr(sf, "i_ocv_fade", 0.80))

        self.k_drift_charge = float(getattr(sf, "k_drift_charge", 0.02))
        self.k_drift_discharge = float(getattr(sf, "k_drift_discharge", 0.06))
        self.k_drift_idle = float(getattr(sf, "k_drift_idle", 0.12))

    # -------------------------
    # INA226 config
    # -------------------------
    def _configure_ina226(self):
        """
        Configuração típica:
        - averaging: 16 samples
        - VBUS conversion: 1.1 ms
        - VSHUNT conversion: 1.1 ms
        - mode: shunt + bus continuous
        """
        config = 0x4527
        self._write_u16_be(self.REG_CONFIG, config)
        time.sleep(0.01)
        self._write_u16_be(self.REG_CALIBRATION, self.calibration)

    def reset(self):
        self._write_u16_be(self.REG_CONFIG, 0x8000)
        time.sleep(0.01)
        self._configure_ina226()

    # -------------------------
    # I2C helpers
    # -------------------------
    def _read_u16_be(self, reg: int) -> int:
        data = self.bus.read_i2c_block_data(self.address, reg, 2)
        return (data[0] << 8) | data[1]

    def _write_u16_be(self, reg: int, value: int):
        value = int(value) & 0xFFFF
        self.bus.write_i2c_block_data(
            self.address,
            reg,
            [(value >> 8) & 0xFF, value & 0xFF]
        )

    @staticmethod
    def _to_signed_16(x: int) -> int:
        return x - 65536 if x & 0x8000 else x

    # -------------------------
    # Leituras INA226
    # -------------------------
    def read_bus_voltage(self) -> float:
        raw = self._read_u16_be(self.REG_VBUS)
        return raw * self.VBUS_LSB_V

    def read_shunt_voltage(self) -> float:
        raw = self._to_signed_16(self._read_u16_be(self.REG_SHUNT_V))
        return raw * self.SHUNT_LSB_V

    def read_voltage(self) -> float:
        return self.read_bus_voltage()

    def read_current(self) -> float:
        # O INA226 perde calibração após reset/power cycle
        self._write_u16_be(self.REG_CALIBRATION, self.calibration)

        raw = self._to_signed_16(self._read_u16_be(self.REG_CURRENT))
        return raw * self.CURRENT_LSB_A

    def read_current_from_shunt(self) -> float:
        """
        Corrente calculada diretamente pelo Vshunt.
        Útil para debug caso REG_CURRENT pareça estranho.
        """
        return self.read_shunt_voltage() / self.shunt_ohms

    def read_power(self) -> float:
        raw = self._read_u16_be(self.REG_POWER)
        return raw * self.POWER_LSB_W

    def read_ids(self) -> dict:
        try:
            return {
                "manufacturer_id": self._read_u16_be(self.REG_MANUF_ID),
                "die_id": self._read_u16_be(self.REG_DIE_ID),
            }
        except Exception:
            return {
                "manufacturer_id": None,
                "die_id": None,
            }

    # -------------------------
    # Helpers SOC
    # -------------------------
    @staticmethod
    def _clamp(x: float, lo: float, hi: float) -> float:
        return lo if x < lo else hi if x > hi else x

    @staticmethod
    def _lerp(a: float, b: float, t: float) -> float:
        return a + (b - a) * t

    @staticmethod
    def _interp_soc(v: float, pts: List[Tuple[float, int]]) -> int:
        v = float(v)
        if v <= pts[0][0]:
            return 0
        if v >= pts[-1][0]:
            return 100
        for (v0, p0), (v1, p1) in zip(pts, pts[1:]):
            if v0 <= v <= v1:
                t = (v - v0) / (v1 - v0)
                return int(round(p0 + t * (p1 - p0)))
        return 0

    def _estimate_sag(self, v_ocv_ref: float, motors_on: bool, i_abs: float) -> Tuple[float, float]:
        sc = self.cfg.battery.sag_calibration

        v_hi = float(sc.v_hi)
        v_lo = float(sc.v_lo)
        base_hi = float(sc.base_hi)
        base_lo = float(sc.base_lo)
        extra_hi = float(sc.extra_hi)
        extra_lo = float(sc.extra_lo)

        t = (v_hi - v_ocv_ref) / (v_hi - v_lo)
        t = self._clamp(t, 0.0, 1.0)

        sag_base = self._lerp(base_hi, base_lo, t)
        sag_extra = self._lerp(extra_hi, extra_lo, t)

        sag_base += self.sag_k_i_base * i_abs

        if motors_on:
            sag_extra += self.sag_k_i_extra * i_abs
        else:
            sag_extra = 0.0

        return sag_base, sag_extra

    def soc_2s_calibrated(self, v_pack_measured: float, motors_on: bool, current_a: float = 0.0) -> int:
        if v_pack_measured is None:
            return int(self.soc) if self.soc is not None else 0

        v_meas = float(v_pack_measured)
        i_abs = abs(float(current_a)) if current_a is not None else 0.0

        v_ocv_est = v_meas + (0.30 + (0.17 if motors_on else 0.0))

        iterations = int(self.cfg.battery.sag_calibration.iterations)

        for _ in range(iterations):
            sag_base, sag_extra = self._estimate_sag(v_ocv_est, motors_on, i_abs)
            v_ocv_est = v_meas + sag_base + sag_extra

        ocv = list(self.cfg.battery.soc_ocv.ocv_2s)
        soc = list(self.cfg.battery.soc_ocv.soc_2s)

        if len(ocv) != len(soc):
            raise ValueError("ocv_2s e soc_2s precisam ter o mesmo tamanho")

        pts = list(zip([float(x) for x in ocv], [int(x) for x in soc]))
        return self._interp_soc(v_ocv_est, pts)

    # -------------------------
    # SOC por energia
    # -------------------------
    def _soc_energy_step(self, v: float, i: float, dt: float) -> float:
        # Convenção:
        # i > 0 = descarregando
        # i < 0 = carregando
        p = float(v) * float(i)
        dwh = p * float(dt) / 3600.0

        if self.soc_energy is None:
            self.soc_energy = float(self.soc_ocv_last) if self.soc_ocv_last is not None else 50.0

        if dwh > 0:
            d_soc = -(dwh / self.capacity_wh) * 100.0 * self.eta_discharge
        else:
            d_soc = -(dwh / self.capacity_wh) * 100.0 * self.eta_charge

        self.soc_energy = max(0.0, min(100.0, self.soc_energy + d_soc))
        return self.soc_energy

    # -------------------------
    # Fusão SOC
    # -------------------------
    def _fade_ocv_weight(self, w_base: float, i_abs: float) -> float:
        i0 = self.i_ocv_ok
        i1 = self.i_ocv_fade

        if i_abs <= i0:
            return w_base

        if i_abs >= i1:
            return min(0.08, w_base)

        t = (i_abs - i0) / (i1 - i0)
        return (1.0 - t) * w_base + t * min(0.08, w_base)

    def _soc_fuse_mode(
        self,
        soc_ocv: float,
        soc_energy: float,
        soc_charge_ibat: float,
        current_a: float
    ) -> float:
        i = float(current_a)
        i_abs = abs(i)

        if i <= -self.i_idle_a:
            w_ocv = self.w_ocv_charge
            k_drift = self.k_drift_charge
            soc_ocv = soc_charge_ibat

        elif i >= self.i_idle_a:
            w_ocv = self.w_ocv_discharge
            k_drift = self.k_drift_discharge

        else:
            w_ocv = self.w_ocv_idle
            k_drift = self.k_drift_idle

        w_ocv = self._fade_ocv_weight(w_ocv, i_abs)

        soc = w_ocv * float(soc_ocv) + (1.0 - w_ocv) * float(soc_energy)
        soc = max(0.0, min(100.0, soc))

        self.soc_energy = soc_energy + k_drift * (float(soc_ocv) - float(soc_energy))
        self.soc_energy = max(0.0, min(100.0, self.soc_energy))

        return soc

    def _soc_charge_ibat(self, i_a: float, idle_snap_mul: float = 1.0) -> float:
        icfg = self.cfg.battery.state_estimator

        i_full_a = icfg.i_full_a
        i_mid_a = icfg.i_mid_a
        i_idle_a = icfg.i_idle_a

        if i_a >= 0.0:
            return 100.0

        i_full = float(i_full_a)
        i_mid = float(i_mid_a)
        i_idle = -abs(float(i_idle_a))

        if not (i_full < i_mid < i_idle < 0.0):
            i_full, i_mid, i_idle = -3.0, -1.5, -0.12

        i_snap = -abs(i_idle_a) * float(idle_snap_mul)

        if i_a >= i_snap:
            return 100.0

        if i_a <= i_full:
            return 0.0

        if i_a <= i_mid:
            t = (i_a - i_full) / (i_mid - i_full)
            return max(0.0, min(100.0, 50.0 * t))

        if i_a < i_idle:
            t = (i_a - i_mid) / (i_idle - i_mid)
            return max(0.0, min(100.0, 50.0 + 50.0 * t))

        return 100.0

    # -------------------------
    # Estado da bateria
    # -------------------------
    def update_battery_status(self, vbat: float, current_a: float) -> str:
        cfg = self.cfg.battery.state_estimator

        i_charge_on_a = float(cfg.i_charge_on_a)
        i_charge_off_a = i_charge_on_a * 0.7

        i_discharge_on_a = float(cfg.i_discharge_on_a)
        i_discharge_off_a = i_discharge_on_a * 0.7

        i_idle_a = float(cfg.i_idle_a)

        prev = self.status

        if prev == "no battery":
            if abs(current_a) > 0.003:
                self.status = "unknown"
                self.countdesconnect = 0
            else:
                self.status = "no battery"
            return self.status

        if vbat > 8.1 and abs(current_a) < 0.003:
            self.countdesconnect += 1
        else:
            self.countdesconnect = 0

        if self.countdesconnect > 5:
            self.status = "no battery"
            return self.status

        if prev == "full":
            if abs(current_a) > abs(i_idle_a):
                self.status = "unknown"
            else:
                self.status = "full"
            return self.status

        if (self.soc > 97 or self.soc == 0) and abs(current_a) <= abs(i_idle_a):
            self.status = "full"
            return self.status

        if prev == "charging":
            if current_a > i_charge_off_a:
                self.status = "unknown"
            else:
                self.status = "charging"
            return self.status

        if (current_a <= i_charge_on_a) or ((self.soc < 99) and (current_a < i_discharge_on_a)):
            self.status = "charging"
            return self.status

        if prev == "discharging":
            if current_a < i_discharge_off_a:
                self.status = "unknown"
            else:
                self.status = "discharging"
            return self.status

        if current_a >= i_discharge_on_a:
            self.status = "discharging"
            return self.status

        self.status = "idle"
        return self.status

    # -------------------------
    # Sample principal
    # -------------------------
    def sample(self, motors_on: bool = False) -> dict:
        now = time.time()

        if self._last_t is None:
            self._last_t = now

        dt = max(1e-3, now - self._last_t)
        self._last_t = now

        try:
            v = self.read_voltage()
            i = self.read_current()
            p = self.read_power()
            vshunt = self.read_shunt_voltage()

        except Exception as e:
            return {
                "ok": False,
                "err": f"ina226_read_failed: {type(e).__name__}: {e}",
                "voltage_V": self.v_f,
                "current_A": self.i_f,
                "power_W": None,
                "status": self.status,
                "soc": self.soc,
            }

        if v is None or not (0.0 < float(v) < 20.0):
            return {
                "ok": False,
                "err": "invalid_voltage",
                "voltage_V": self.v_f,
                "current_A": self.i_f,
                "power_W": p,
                "status": self.status,
                "soc": self.soc,
            }

        # EMA tensão
        if self.v_f is None:
            self.v_f = float(v)
        else:
            a = float(self.cfg.battery.filter.ema_alpha_v)
            self.v_f = (1.0 - a) * self.v_f + a * float(v)

        # EMA corrente
        if self.i_f is None:
            self.i_f = float(i) if i is not None else 0.0
        else:
            a = float(self.cfg.battery.filter.ema_alpha_i)
            ii = float(i) if i is not None else 0.0
            self.i_f = (1.0 - a) * self.i_f + a * ii

        self.update_battery_status(self.v_f, self.i_f)

        now2 = time.time()

        if self._last_soc_t is None:
            self._last_soc_t = now2

        dt_soc = max(1e-3, now2 - self._last_soc_t)
        self._last_soc_t = now2

        soc_ocv = float(self.soc_2s_calibrated(
            self.v_f,
            motors_on=False,
            current_a=self.i_f
        ))

        soc_charge_ibat = self._soc_charge_ibat(i) * max(
            min((1.0 - (7.95 - self.v_f) / 0.4), 1.0),
            0.5
        )

        if self.status != "no battery":
            if self.i_f >= 0:
                self.soc_ocv_last = soc_ocv
            else:
                self.soc_ocv_last = soc_charge_ibat

            soc_energy = float(self._soc_energy_step(self.v_f, self.i_f, dt_soc))

            soc_final = float(self._soc_fuse_mode(
                soc_ocv,
                soc_energy,
                soc_charge_ibat,
                self.i_f
            ))

            self.soc = int(round(soc_final))

        else:
            self.soc = 0
            soc_ocv = 0
            soc_energy = 0

        return {
            "ok": True,
            "chip": "INA226",
            "voltage_V": float(v),
            "current_A": float(i),
            "power_W": float(p),
            "shunt_voltage_V": float(vshunt),
            "voltage_f_V": self.v_f,
            "current_f_A": self.i_f,
            "status": self.status,
            "soc": self.soc,
            "soc_ocv": soc_ocv,
            "soc_energy": soc_energy,
            "shunt_ohms": self.shunt_ohms,
            "current_lsb_A": self.CURRENT_LSB_A,
            "calibration": self.calibration,
        }

    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new

    def close(self):
        self.bus.close()
