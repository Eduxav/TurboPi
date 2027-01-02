"""Fase 4.9.6: read-only public telemetry from the existing ESP32 bridge."""
import math

def num(p, k):
    value = p.get(k)
    return float(value) if type(value) in (int, float) and math.isfinite(value) else None

def energy_telemetry(s):
    p = s.get('energy') or {}
    age = num(s, 'energy_age_s')
    ms, ems = p.get('ms'), p.get('energy_ms')
    dt = ((ms-ems+2**31) % 2**32)-2**31 if type(ms) is int and type(ems) is int else None
    fresh = (s.get('connected') is True and s.get('energy_fresh') is True
             and age is not None and age >= 0 and dt is not None
             and -5 <= dt and age+max(0,dt)/1000 <= .5
             and p.get('ina_ok') is True)
    calibrated = fresh and p.get('shunt_calibrated') is True
    nonsat = p.get('shunt_saturated') is False
    def value(k, flag, condition=True, lo=None, hi=None):
        v = num(p, k)
        if not(fresh and condition and p.get(flag) is True and v is not None):
            return None
        if (lo is not None and v < lo) or (hi is not None and v > hi):
            return None
        return v
    voltage = value('voltage', 'voltage_valid', lo=0)
    current = value('current', 'current_valid', nonsat)
    power = value('power', 'power_valid', nonsat and voltage is not None and current is not None)
    soc = value('soc', 'soc_valid', calibrated, 0, 100)
    soe = value('soe', 'soe_valid', calibrated, 0, 100)
    mode = 'unknown'
    if calibrated and current is not None and p.get('charger_status_valid') is True:
        modes = [k for k in ('charging','discharging','full','idle') if p.get(k) is True]
        if len(modes) == 1: mode = modes[0]
    return dict(schema=1, source='ESP32/INA226', fresh=bool(fresh),
                session_id=s.get('session_id'), energy_seq=p.get('energy_seq') if fresh else None,
                age_s=age if fresh else None, calibrated=bool(calibrated),
                voltage_v=voltage, current_a=current, power_w=power,
                soc_pct=soc, soe_pct=soe,
                confidence=num(p,'soc_confidence') if soc is not None else None,
                remaining_wh=value('energy_remaining_wh','soe_valid',calibrated and soe is not None,0),
                autonomy_min=value('time_to_empty_min','autonomy_valid',calibrated and soe is not None and mode=='discharging',0),
                charge_min=value('time_to_full_min','charge_time_valid',calibrated and soe is not None and mode=='charging',0),
                mode=mode, saturated=p.get('shunt_saturated') if fresh else None,
                bridge_stop=s.get('stop_requested') is not False,
                rearm_required=s.get('rearm_required') is not False)
