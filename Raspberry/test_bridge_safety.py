import json
from esp32_bridge import ESP32Bridge
b=ESP32Bridge(); b.connected=True
f=dict(safety_valid=True,rasp_connected=True,comm_timeout=False,stop_requested=False,collision_active=False,collision_latched=False,raw_sw_l=False,raw_sw_r=False,sw_l=0,sw_r=0,collision_event_id=2)
d=dict(critical_fault=False,system_ready=True)
def feed(sid=1):
    for t,p in [('fast',f),('energy',{}),('diagnostics',d)]:
        b._accept(json.dumps(dict(p,type=t,session_id=sid,ms=100,protocol=1,firmware='TurboPi_V1.3')))
feed(); assert b.snapshot()['stop_requested']; assert not b.rearm(1); assert b.rearm(1,motors_stopped=True); assert not b.snapshot()['stop_requested']
f.update(collision_latched=True,stop_requested=True); feed(); assert b.snapshot()['stop_requested']; assert not b.request_ack(1,1,motors_stopped=True); assert b.request_ack(1,2,motors_stopped=True)
f.update(collision_latched=False,stop_requested=False); feed(); assert b.snapshot()['stop_requested']; assert b.rearm(1,motors_stopped=True)
feed(2); assert b.snapshot()['stop_requested']; assert not b.rearm(1,motors_stopped=True); assert b.rearm(2,motors_stopped=True)
b.connected=False; assert b.snapshot()['stop_requested']; print('SAFETY OFFLINE OK')
