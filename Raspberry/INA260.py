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

    VBUS_LSB_V = 1.25e-3       # 1.25 mV/LSB
    SHUNT_LSB_V = 2.5e-6       # 2.5 uV/LSB
    # INA260 scales
    CURRENT_LSB_A = 1.25e-3   # 1.25 mA/LSB
    VBUS_LSB_V    = 1.25e-3   # 1.25 mV/LSB
    POWER_LSB_W   = 10e-3     # 10 mW/LSB
    def __init__(self, i2c_bus: int = 1, address: int = 0x44):
        self.cfg = cfg
        calconfig.subscribe(self)

        self.bus_id = i2c_bus
        self.address = address
        self.bus = SMBus(i2c_bus)

        # Para R100 = 0.1 ohm
        self.shunt_ohms = 0.01

        # Escolha do LSB de corrente
        # 100 uA/bit dá boa resolução
        self.CURRENT_LSB_A = 100e-6
        self.POWER_LSB_W = 25 * self.CURRENT_LSB_A

        self.calibration = int(0.00512 / (self.CURRENT_LSB_A * self.shunt_ohms))

        self._write_u16_be(self.REG_CALIBRATION, self.calibration)

        # filtros
        self.v_f = None
        self.i_f = None
        self._last_t = None


        # SOC / status
        self.soc: Optional[int] = 0
        self.status: str = "unknown"

        # sag opcional por corrente (V/A)
        self.sag_k_i_base = float(getattr(self.cfg.battery, "sag_k_i_base", 0.00))
        self.sag_k_i_extra = float(getattr(self.cfg.battery, "sag_k_i_extra", 0.00))

        # SOC híbrido (energia + OCV)
        self.soc_energy: Optional[float] = None
        self.soc_ocv_last: Optional[float] = None
        self._last_soc_t: Optional[float] = None

        # pack
        self.capacity_ah = float(getattr(self.cfg.battery, "capacity_ah", 3.0))
        self.v_nom = float(getattr(self.cfg.battery, "v_nom", 7.4))
        self.capacity_wh = self.v_nom * self.capacity_ah  # ~22.2 Wh

        # eficiências
        self.eta_charge = float(getattr(self.cfg.battery.soc_fusion, "eta_charge", 0.92))
        self.eta_discharge = float(getattr(self.cfg.battery.soc_fusion, "eta_discharge", 1.00))

        # thresholds para fusão
        sf = self.cfg.battery.soc_fusion
        self.i_idle_a = float(getattr(sf, "i_idle_a", 0.12))
        self.ocv_snap_a = float(getattr(sf, "ocv_snap_a", 0.08))
        self.k_drift = float(getattr(sf, "k_drift", 0.03))
        self.countdesconnect = 1
        # PESOS POR MODO (calibração proposta)
        # - charging: energia domina
        # - discharging: tensão domina mais
        # - idle: OCV domina
        self.w_ocv_charge = float(getattr(sf, "w_ocv_charge", 0.10))
        self.w_ocv_discharge = float(getattr(sf, "w_ocv_discharge", 0.65))
        self.w_ocv_idle = float(getattr(sf, "w_ocv_idle", 0.85))

        # "fade" de OCV conforme corrente aumenta (mesmo em discharge)
        self.i_ocv_ok = float(getattr(sf, "i_ocv_ok", 0.12))       # até aqui OCV é confiável
        self.i_ocv_fade = float(getattr(sf, "i_ocv_fade", 0.80))   # acima daqui OCV quase não pesa

        # drift por modo (puxar integrador p/ OCV)
        self.k_drift_charge = float(getattr(sf, "k_drift_charge", 0.02))
        self.k_drift_discharge = float(getattr(sf, "k_drift_discharge", 0.06))
        self.k_drift_idle = float(getattr(sf, "k_drift_idle", 0.12))

    # -------------------------
    # I2C helpers
    # -------------------------
    def _read_u16_be(self, reg: int) -> int:
        data = self.bus.read_i2c_block_data(self.address, reg, 2)
        return (data[0] << 8) | data[1]

    @staticmethod
    def _to_signed_16(x: int) -> int:
        return x - 65536 if x & 0x8000 else x
    def read_voltage(self) -> float:
        raw = self._read_u16_be(self.REG_VBUS)
        return raw * self.VBUS_LSB_V

    def read_current(self) -> float:
        # importante regravar calibração antes da leitura, caso o INA226 tenha resetado
        self._write_u16_be(self.REG_CALIBRATION, self.calibration)

        raw = self._to_signed_16(self._read_u16_be(self.REG_CURRENT))
        return raw * self.CURRENT_LSB_A

    def read_power(self) -> float:
        raw = self._read_u16_be(self.REG_POWER)
        return raw * self.POWER_LSB_W


    # -------------------------
    # SOC por OCV (seu método)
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

        # t=0 no alto (v_hi), t=1 no baixo (v_lo)
        t = (v_hi - v_ocv_ref) / (v_hi - v_lo)
        t = self._clamp(t, 0.0, 1.0)

        sag_base = self._lerp(base_hi, base_lo, t)
        sag_extra = self._lerp(extra_hi, extra_lo, t)

        # opcional: sag proporcional à corrente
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

        # chute inicial: sag de bateria cheia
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
    # SOC por energia (Wh)
    # -------------------------
    def _soc_energy_step(self, v: float, i: float, dt: float) -> float:
        # p = v*i (W). positivo = consumindo, negativo = carregando
        p = float(v) * float(i)
        dwh = p * float(dt) / 3600.0

        if self.soc_energy is None:
            # inicializa pelo último OCV (se tiver) ou 50%
            self.soc_energy = float(self.soc_ocv_last) if self.soc_ocv_last is not None else 50.0

        if dwh > 0:
            d_soc = -(dwh / self.capacity_wh) * 100.0 * self.eta_discharge
        else:
            d_soc = -(dwh / self.capacity_wh) * 100.0 * self.eta_charge

        self.soc_energy = max(0.0, min(100.0, self.soc_energy + d_soc))
        return self.soc_energy

    # -------------------------
    # Fusão com pesos por modo (como você pediu)
    # -------------------------
    def _fade_ocv_weight(self, w_base: float, i_abs: float) -> float:
        """
        Reduz confiança em OCV conforme corrente aumenta.
        """
        i0 = self.i_ocv_ok
        i1 = self.i_ocv_fade
        if i_abs <= i0:
            return w_base
        if i_abs >= i1:
            return min(0.08, w_base)
        t = (i_abs - i0) / (i1 - i0)
        return (1.0 - t) * w_base + t * min(0.08, w_base)

    def _soc_fuse_mode(self, soc_ocv: float, soc_energy: float, soc_charge_ibat: float, current_a: float) -> float:
        i = float(current_a)
        i_abs = abs(i)

        # define modo e pesos base
        if i <= -self.i_idle_a:
            # CHARGING: energia domina
            w_ocv = self.w_ocv_charge
            k_drift = self.k_drift_charge
            soc_ocv = soc_charge_ibat
        elif i >= self.i_idle_a:
            # DISCHARGING: quer pesar mais tensão
            w_ocv = self.w_ocv_discharge
            k_drift = self.k_drift_discharge

        else:
            # IDLE: OCV domina
            w_ocv = self.w_ocv_idle
            k_drift = self.k_drift_idle


        # fade por corrente (mesmo no discharge)
        w_ocv = self._fade_ocv_weight(w_ocv, i_abs)

        soc = w_ocv * float(soc_ocv) + (1.0 - w_ocv) * float(soc_energy)
        soc = max(0.0, min(100.0, soc))
        
        # anti-drift: puxa o integrador para o OCV
        self.soc_energy = soc_energy + k_drift * (float(soc_ocv) - float(soc_energy))
        self.soc_energy = max(0.0, min(100.0, self.soc_energy))
        return soc
        
    def _soc_charge_ibat(self,
                        i_a: float,
                        idle_snap_mul: float = 1.0) -> float:
        """
        Estima SOC "de carga" baseado apenas na corrente da bateria (A).

        Convenção:
          - i_a < 0  => carregando
          - i_a > 0  => descarregando

        Calibração desejada:
          -3.0 A  -> 0%
          -1.5 A  -> 50%
          ~-i_idle -> 100%

        Parâmetros:
          i_full_a: corrente de carga forte (negativa) que corresponde a 0%
          i_mid_a:  corrente intermediária (negativa) que corresponde a 50%
          i_idle_a: magnitude de corrente "quase OCV" (positiva, ex: 0.12 A)
          idle_snap_mul: quão perto do idle para "cravar" 100% (ex: 1.25x)

        Retorna:
          SOC em 0..100
        """
        icfg = self.cfg.battery.state_estimator
        i_full_a = icfg.i_full_a
        i_mid_a = icfg.i_mid_a
        i_idle_a = icfg.i_idle_a

        # Se não está carregando, esta função não faz sentido como "SOC de carga".
        # Você pode decidir retornar 100, 0 ou None; aqui retorno 100 por segurança.
        if i_a >= 0.0:
            return 100.0

        # Alvos negativos
        i_full = float(i_full_a)          # ex: -3.0
        i_mid  = float(i_mid_a)           # ex: -1.5
        i_idle = -abs(float(i_idle_a))    # ex: -0.12

        # Proteções de ordem (precisa: i_full < i_mid < i_idle < 0)
        if not (i_full < i_mid < i_idle < 0.0):
            # fallback conservador
            i_full, i_mid, i_idle = -3.0, -1.5, -0.12

        # Snap para 100% se estiver muito perto do idle (corrente bem baixa)
        # Ex: se i_idle=-0.12 e idle_snap_mul=1.25 => snap quando i_a >= -0.15
        i_snap = -abs(i_idle_a) * float(idle_snap_mul)
        if i_a >= i_snap:
            return 100.0

        # Clamp inferior: mais negativo que i_full => 0%
        if i_a <= i_full:
            return 0.0

        # Região 1: de i_full (-3.0) até i_mid (-1.5) => 0..50
        if i_a <= i_mid:
            t = (i_a - i_full) / (i_mid - i_full)   # 0..1
            soc = 0.0 + 50.0 * t
            return max(0.0, min(100.0, soc))

        # Região 2: de i_mid (-1.5) até i_idle (~-0.12) => 50..100
        if i_a < i_idle:
            t = (i_a - i_mid) / (i_idle - i_mid)    # 0..1
            soc = 50.0 + 50.0 * t
            return max(0.0, min(100.0, soc))

        # i_a >= i_idle (muito perto de zero): 100
        return 100.0

    # -------------------------
    # Estado (tensão + corrente)
    # -------------------------
    def update_battery_status(self, vbat: float, current_a: float) -> str:
        cfg = self.cfg.battery.state_estimator


        i_charge_on_a = float(cfg.i_charge_on_a)
        i_charge_off_a= i_charge_on_a*0.7
        i_discharge_on_a= float(cfg.i_discharge_on_a)
        i_discharge_off_a= i_discharge_on_a*0.7
        i_idle_a = float(cfg.i_idle_a)
        prev = self.status

        if prev == "no battery":
            if abs(current_a)>0.003:
                 self.status = "unknown"
                 self.countdesconnect =0
            else:
                self.status = "no battery"
            return self.status
        else:
            if vbat> 8.1 and  abs(current_a)<0.003:
                self.countdesconnect += 1
            else:
                self.countdesconnect = 0
            if self.countdesconnect>5:
                self.status = "no battery"
                return self.status
            
        if prev == "full":
            if abs(current_a) >  abs(i_idle_a):
                self.status = "unknown"
            else:
                self.status = "full"
            return self.status
        else:
            if (self.soc > 97  or self.soc ==0)  and  abs(current_a)  <=  abs(i_idle_a):
                self.status = "full"
                return self.status

         
        if prev == "charging":
            if current_a > i_charge_off_a:
                self.status = "unknown"
            else:
                self.status = "charging"
            return self.status
        else:
            if (current_a <= i_charge_on_a) or (self.soc < 99) and (current_a < i_discharge_on_a)  :
                self.status = "charging"
                return self.status
        if prev == "discharging":
            if current_a < i_discharge_off_a:
                self.status = "unknown"
            else:
                self.status = "discharging"
            return self.status
        else:
            if (current_a >= i_discharge_on_a) :
                self.status = "discharging"
                return self.status

    # -------------------------
    # Sample
    # -------------------------
    def sample(self, motors_on: bool = False) -> dict:
        now = time.time()
        if self._last_t is None:
            self._last_t = now
        dt = max(1e-3, now - self._last_t)
        self._last_t = now

        # leitura I2C robusta
        try:
            v = self.read_voltage()
            i = self.read_current()
            p = self.read_power()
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

        # EMA
        if self.v_f is None:
            self.v_f = float(v)
        else:
            a = float(self.cfg.battery.filter.ema_alpha_v)
            self.v_f = (1 - a) * self.v_f + a * float(v)

        if self.i_f is None:
            self.i_f = float(i) if i is not None else 0.0
        else:
            a = float(self.cfg.battery.filter.ema_alpha_i)
            ii = float(i) if i is not None else 0.0
            self.i_f = (1 - a) * self.i_f + a * ii

        # status
        self.update_battery_status(self.v_f, self.i_f)

        # dt SOC (separado do dt de filtro)
        now2 = time.time()
        if self._last_soc_t is None:
            self._last_soc_t = now2
        dt_soc = max(1e-3, now2 - self._last_soc_t)
        self._last_soc_t = now2

        # SOC por OCV (sempre calculado; fusão/fade decide peso)
        # IMPORTANTE: em charging, motors_on=False para evitar "extra sag" e ficar menos sensível
        soc_ocv = float(self.soc_2s_calibrated(self.v_f, motors_on=False, current_a=self.i_f))
        soc_charge_ibat =  self._soc_charge_ibat(i)*max(min((1-(7.95 - self.v_f)/0.4),1),0.5)
        if self.status != "no battery":
            
            if self.i_f >= 0:
                self.soc_ocv_last = soc_ocv
            else:
                self.soc_ocv_last = soc_charge_ibat
            # SOC por energia
            soc_energy = float(self._soc_energy_step(self.v_f, self.i_f, dt_soc))
            # fusão modo dependente
            #print("SOC",soc_ocv,soc_energy,soc_charge_ibat)
            soc_final = float(self._soc_fuse_mode(soc_ocv, soc_energy, soc_charge_ibat, self.i_f))
            self.soc = int(round(soc_final))
        else:
            self.soc = 0;soc_ocv = 0 ; soc_energy = 0;
        return {
            "ok": True,
            "voltage_V": float(v),
            "current_A": float(i) if i is not None else 0.0,
            "power_W": float(p) if p is not None else float(v) * (float(i) if i is not None else 0.0),
            "voltage_f_V": self.v_f,
            "current_f_A": self.i_f,
            "status": self.status,
            "soc": self.soc,
            "soc_ocv": soc_ocv,
            "soc_energy": soc_energy,
        }

    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new

    def close(self):
        self.bus.close()
