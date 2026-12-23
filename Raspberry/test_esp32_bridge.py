import argparse
import time
from esp32_bridge import ESP32Bridge
from esp32_config import PORT

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=60)
    ap.add_argument('--port', default=PORT)
    args = ap.parse_args()
    b = ESP32Bridge(args.port)
    start = time.monotonic(); prev = start; counts = {}
    b.start()
    try:
        while time.monotonic()-start < args.seconds:
            time.sleep(1)
            s = b.snapshot(); f=s['fast'] or {}; e=s['energy'] or {}; d=s['diagnostics'] or {}; c=s['stats']; now=time.monotonic()
            rates = ' '.join(f'{k}={(c.get(k,0)-counts.get(k,0))/(now-prev):.1f}Hz' for k in ('fast','energy','diagnostics'))
            print(f'{now-start:.1f}s USB={s["connected"]} session={s["session_id"]} {rates} HB={f.get("rasp_connected")} STOP={s["stop_requested"]} fresh={s["fast_fresh"]}/{s["energy_fresh"]}/{s["diagnostics_fresh"]} invalid={c.get("invalid",0)}', flush=True)
            print(f'  ENC={f.get("enc_l")}/{f.get("enc_r")} SW={f.get("sw_l")}/{f.get("sw_r")} latch={f.get("collision_latched")} event={f.get("collision_event_id")} IMU={f.get("imu_valid")} yaw={f.get("yaw")} gyro={f.get("gyro_z")} acc={f.get("acc_x")}/{f.get("acc_y")}/{f.get("acc_z")}', flush=True)
            print(f'  V={e.get("voltage")} I={e.get("current")} P={e.get("power")} INA={e.get("ina_ok")} SOC={e.get("soc")} DTC={d.get("active_dtc")} dropped={d.get("dropped_packets")} error={s["error"]}', flush=True)
            counts=c; prev=now
    except KeyboardInterrupt: pass
    finally:
        b.stop(); print('FINAL:', b.snapshot()['stats'], 'STOP:', b.snapshot()['stop_requested'])
if __name__ == '__main__': main()
