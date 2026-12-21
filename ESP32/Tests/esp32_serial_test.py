#!/usr/bin/env python3
"""TurboPi V1.2: inspect native USB telemetry. Does not command motors."""
import argparse
from collections import Counter
import json
import time

MAX_LINE = 4096

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="COM8 or /dev/serial/by-id/...")
    parser.add_argument("--duration", type=float, default=30)
    parser.add_argument("--ack-collisions", action="store_true",
                        help="Test bench only: ACK latched events after release")
    args = parser.parse_args()
    if args.duration <= 0:
        parser.error("--duration must be positive")
    import serial
    counts = Counter()
    latest = {}
    invalid = gaps = restarts = 0
    previous_id = session = None
    last_ack = None
    buf = bytearray()
    discard = False
    fast_received_at = None
    started = time.monotonic()
    next_hb = next_print = started
    serial_link = serial.Serial(port=None, baudrate=115200, timeout=0.025,
                                write_timeout=0.1)
    serial_link.port = args.port
    serial_link.dtr = False
    serial_link.rts = False
    try:
        serial_link.open()
        print("Port opened. Motors must remain disabled. Waiting for telemetry...")
        while time.monotonic() - started < args.duration:
            now = time.monotonic()
            if now >= next_hb:
                serial_link.write(b"HB\n")
                next_hb = now + 0.1
            chunk = serial_link.read(min(4096, serial_link.in_waiting or 1))
            for byte in chunk:
                if byte != 10:
                    if not discard:
                        buf.append(byte)
                        if len(buf) > MAX_LINE:
                            discard = True
                            buf.clear()
                    continue
                if discard:
                    invalid += 1
                    discard = False
                    continue
                line = bytes(buf)
                buf.clear()
                if not line.strip():
                    continue
                try:
                    packet = json.loads(line)
                    assert isinstance(packet, dict)
                    assert packet.get("firmware") == "TurboPi_V1.2"
                    assert packet.get("protocol") == 1
                    typ = packet["type"]
                    assert typ in ("fast", "energy", "diagnostics")
                    sid, pid = packet["session_id"], packet["id"]
                    assert isinstance(sid, int) and isinstance(pid, int)
                    assert 0 < sid <= 0xffffffff and 0 <= pid <= 0xffffffff
                except (ValueError, UnicodeError, AssertionError, KeyError, TypeError):
                    invalid += 1
                    continue
                if session != sid:
                    restarts += int(session is not None)
                    session, previous_id = sid, None
                    latest.clear()
                    last_ack = None
                    fast_received_at = None
                if previous_id is not None:
                    diff = (pid - previous_id) & 0xffffffff
                    if 0 < diff < 0x80000000:
                        gaps += diff - 1
                previous_id = pid
                counts[typ] += 1
                latest[typ] = (packet, time.monotonic())
                if typ == "fast":
                    fast_received_at = time.monotonic()
                    if args.ack_collisions and packet.get("safety_valid") and packet.get("rasp_connected"):
                        eid = packet.get("collision_event_id")
                        # Acknowledge only after physical release and a current frame.
                        if (packet.get("collision_latched") and not packet.get("collision_active")
                                and not packet.get("raw_sw_l") and not packet.get("raw_sw_r")
                                and eid and last_ack != (sid, eid)):
                            serial_link.write(f"ACK:{sid}:{eid}\n".encode("ascii"))
                            last_ack = (sid, eid)
            now = time.monotonic()
            if now >= next_print:
                next_print = now + 1
                f, f_at = latest.get("fast", ({}, 0))
                e, e_at = latest.get("energy", ({}, 0))
                d, _ = latest.get("diagnostics", ({}, 0))
                fresh = fast_received_at is not None and now - f_at <= 0.25
                efresh = now - e_at <= 0.5
                print(f"fast={counts['fast']} energy={counts['energy']} diag={counts['diagnostics']} "
                      f"bad={invalid} gaps={gaps} restarts={restarts} fresh={fresh}")
                if fresh:
                    print(f"  enc L={f.get('enc_l')} R={f.get('enc_r')} "
                          f"SW L={f.get('sw_l')} R={f.get('sw_r')} "
                          f"hit L={f.get('hit_l')} R={f.get('hit_r')} "
                          f"HB={f.get('rasp_connected')} stop={f.get('stop_requested')}")
                if efresh:
                    print(f"  INA={e.get('ina_ok')} V={e.get('voltage')} A={e.get('current')} "
                          f"W={e.get('power')} shunt={e.get('shunt_mv')}mV "
                          f"saturated={e.get('shunt_saturated')} calibrated={e.get('shunt_calibrated')} "
                          f"SOC={e.get('soc')} valid={e.get('soc_valid')}")
                if d:
                    print(f"  active_dtc={d.get('active_dtc')} task_timeout_mask={d.get('task_timeout_mask')} "
                          f"tx_errors={d.get('tx_errors')} dropped={d.get('dropped_packets')}")
        print("Summary:", dict(counts), "invalid lines:", invalid, "id gaps:", gaps,
              "session changes:", restarts)
        if not all(counts[x] for x in ("fast", "energy", "diagnostics")):
            print("FAIL: one or more packet types missing. Check firmware, cable and port.")
            return 2
        return 0
    except (serial.SerialException, OSError) as exc:
        print("Serial error:", exc)
        return 2
    finally:
        serial_link.close()

if __name__ == "__main__":
    raise SystemExit(main())
