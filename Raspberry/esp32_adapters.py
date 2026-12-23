"""Read-only sensor adapters. No motor control, automatic ACK or odometry."""
import math
from dataclasses import dataclass

def number(p,k):
    v=p.get(k)
    return float(v) if type(v) in (int,float) and math.isfinite(v) else None

def fresh(s,t,clock,limit):
    p=s.get(t) or {}; a=s.get(t+'_age_s'); m=p.get('ms'); n=p.get(clock)
    if not s.get(t+'_fresh') or type(m) is not int or type(n) is not int or a is None: return False
    dt=((m-n+2**31)%2**32)-2**31
    return -5<=dt and a+max(0,dt)/1000<=limit

class ESP32IMU:
    def __init__(self,bridge):
        self.bridge=bridge; self.reference=None; self.session=None
    def sample(self):
        s=self.bridge.snapshot(); p=s.get('fast') or {}
        keys=('yaw','pitch','roll','gyro_x','gyro_y','gyro_z','acc_x','acc_y','acc_z')
        v={k:number(p,k) for k in keys}
        ok=fresh(s,'fast','imu_ms',.2) and all(p.get(k) is True for k in ('imu_valid','imu_orientation_valid','imu_gyro_valid','imu_acc_valid')) and all(x is not None for x in v.values())
        if s['session_id']!=self.session or not ok:
            self.reference=None; self.session=s['session_id']
        return dict(v if ok else dict.fromkeys(keys),valid=ok,session_id=self.session,reference_valid=ok and self.reference is not None,yaw_relative_deg=(v['yaw']-self.reference)%360 if ok and self.reference is not None else None,calibrated=p.get('imu_calibrated') is True,accuracy=p.get('imu_accuracy'))
    def zero_yaw(self):
        s=self.sample()
        if not s['valid']: return False
        self.reference=s['yaw']; return True
    def _require(self,k):
        s=self.sample()
        if not s['valid'] or not s['reference_valid']: raise RuntimeError('IMU/reference unavailable')
        return s[k]
    def get_yaw_relative_deg(self): return self._require('yaw_relative_deg')
    def get_yaw_relative_deg_signed(self): return (self.get_yaw_relative_deg()+180)%360-180
    def get_gyro_dps(self):
        s=self.sample()
        if not s['valid']: raise RuntimeError('IMU unavailable')
        return tuple(s[k] for k in ('gyro_x','gyro_y','gyro_z'))
    def get_linear_accel_ms2(self):
        s=self.sample()
        if not s['valid']: raise RuntimeError('IMU unavailable')
        return tuple(s[k] for k in ('acc_x','acc_y','acc_z'))
    def heading_is_valid(self): return False
    def stop(self): pass # bridge owned by caller

class ESP32Battery:
    def __init__(self,bridge): self.bridge=bridge
    def sample(self,motors_on=False):
        s=self.bridge.snapshot(); p=s.get('energy') or {}
        live=fresh(s,'energy','energy_ms',.5) and p.get('ina_ok') is True
        def val(k,flag): return number(p,k) if live and p.get(flag) is True else None
        v=val('voltage','voltage_valid'); i=val('current','current_valid'); w=val('power','power_valid')
        if p.get('shunt_saturated') is not False: i=w=None
        calibrated=live and p.get('shunt_calibrated') is True
        soc=val('soc','soc_valid') if calibrated else None
        if soc is not None and not 0<=soc<=100: soc=None
        status='unknown'
        if calibrated and i is not None and p.get('charger_status_valid') is True:
            states=[k for k in ('charging','discharging','full','idle') if p.get(k) is True]
            if len(states)==1: status=states[0]
        return dict(ok=all(x is not None for x in (v,i,w)),err=None if all(x is not None for x in (v,i,w)) else 'energy unavailable or invalid',chip='INA226',voltage_V=v,current_A=i,power_W=w,voltage_f_V=val('voltage_f','voltage_valid') if v is not None else None,current_f_A=val('current_f','current_valid') if i is not None else None,shunt_voltage_V=number(p,'shunt_mv')/1000 if live and number(p,'shunt_mv') is not None else None,status=status,soc=soc,shunt_calibrated=calibrated,shunt_saturated=p.get('shunt_saturated') if live else None,session_id=s['session_id'])
    def close(self): pass

@dataclass
class BumperState:
    front_right: object
    front_left: object
    valid: bool
    collision_latched: object
    event_id: object
    stop_requested: bool
    session_id: object
    rear_center: bool=False
    rear_present: bool=False
    @property
    def any_front(self): return self.front_right is True or self.front_left is True
    @property
    def any(self): return self.any_front

class ESP32Bumpers:
    def __init__(self,bridge): self.bridge=bridge
    def update(self):
        s=self.bridge.snapshot(); p=s.get('fast') or {}
        ok=fresh(s,'fast','safety_ms',.2) and p.get('safety_valid') is True and all(type(p.get(k)) is int and p[k] in (0,1) for k in ('sw_l','sw_r'))
        return BumperState(bool(p['sw_r']) if ok else None,bool(p['sw_l']) if ok else None,ok,p.get('collision_latched') if ok else None,p.get('collision_event_id') if ok else None,s['stop_requested'] or not ok,s['session_id'])
    def request_ack(self,session_id,event_id,*,motors_stopped=False):
        return self.bridge.request_ack(session_id,event_id,motors_stopped=motors_stopped)

class ESP32Encoders:
    def __init__(self,bridge): self.bridge=bridge; self.reference=None; self.session=None
    def sample(self):
        s=self.bridge.snapshot(); p=s.get('fast') or {}
        ok=fresh(s,'fast','enc_ms',.2) and all(p.get(k) is True for k in ('enc_valid','enc_valid_l','enc_valid_r')) and all(type(p.get(k)) is int for k in ('enc_l','enc_r'))
        if self.session!=s['session_id'] or not ok: self.reference=None; self.session=s['session_id']
        out=dict(valid=ok,session_id=self.session,calibrated=p.get('enc_calibrated') is True,reference_valid=ok and self.reference is not None,odometry_enabled=False)
        for side,j in [('l',0),('r',1)]:
            out['enc_'+side]=p['enc_'+side] if ok else None
            out['relative_'+side]=p['enc_'+side]-self.reference[j] if out['reference_valid'] else None
            for k in ('rpm','vel','total_dist'): out[k+'_'+side]=number(p,k+'_'+side) if ok else None
        return out
    def zero_reference(self):
        s=self.sample()
        if not s['valid']: return False
        self.reference=(s['enc_l'],s['enc_r']); return True
