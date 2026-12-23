"""Single-owner USB telemetry bridge. No motor control or automatic ACK."""
import json
import threading
import time
from collections import Counter
from copy import deepcopy
from esp32_config import PORT, BAUD, HEARTBEAT, MAX_AGE

class ESP32Bridge:
    def __init__(self, port=PORT):
        self.port = port
        self.lock = threading.RLock()
        self.inhibited = True
        self.pending_ack = None
        self.quit = threading.Event()
        self.thread = None
        self.cache = {}
        self.stats = Counter()
        self.session = None
        self.connected = False
        self.error = None
        self.last_ms = None
        self.anchor = None

    def start(self):
        if self.thread and self.thread.is_alive():
            raise RuntimeError('Bridge already running')
        self.quit.clear()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self):
        self.quit.set()
        if self.thread:
            self.thread.join(3)
            if self.thread.is_alive():
                raise RuntimeError('Bridge thread did not stop')

    def _clear(self):
        self.inhibited = True
        self.pending_ack = None
        self.cache.clear()
        self.session = self.last_ms = self.anchor = None

    def _accept(self, line):
        now = time.monotonic()
        try:
            p = json.loads(line, parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))
            if not isinstance(p, dict): raise ValueError('object expected')
            t = p['type']; sid = p['session_id']; ms = p['ms']
            if t not in MAX_AGE or p['protocol'] != 1 or p['firmware'] != 'TurboPi_V1.3': raise ValueError('protocol')
            if type(sid) is not int or type(ms) is not int or not 0 <= ms <= 0xffffffff: raise ValueError('header')
        except (ValueError, KeyError, TypeError, UnicodeError):
            with self.lock: self.stats['invalid'] += 1
            return
        with self.lock:
            if sid != self.session:
                self._clear(); self.session = sid; self.stats['sessions'] += 1
            if self.last_ms is not None and ms < self.last_ms:
                # Conservative invalidation on clock rollover or backwards timestamp.
                self.inhibited = True
                self.pending_ack = None
                self.cache.clear(); self.anchor = None
            self.last_ms = ms
            offset = now - ms / 1000
            self.anchor = offset if self.anchor is None else min(self.anchor, offset)
            self.cache[t] = (p, now, max(0., offset-self.anchor))
            self.stats[t] += 1
            self.snapshot()

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            out = {'connected': self.connected, 'session_id': self.session, 'error': self.error, 'stats': dict(self.stats)}
            for t, limit in MAX_AGE.items():
                p, ts, lag = self.cache.get(t, (None, 0, 0))
                age = now-ts+lag if p is not None else None
                out[t] = deepcopy(p)
                out[t+'_age_s'] = age
                out[t+'_fresh'] = bool(self.connected and age is not None and age <= limit)
            f = out['fast'] or {}; d = out['diagnostics'] or {}
            out['firmware_stop'] = not (out['fast_fresh'] and out['diagnostics_fresh'] and f.get('safety_valid') is True and f.get('rasp_connected') is True and f.get('comm_timeout') is False and f.get('stop_requested') is False and f.get('collision_active') is False and f.get('collision_latched') is False and d.get('critical_fault') is False and d.get('system_ready') is True)
            if out['firmware_stop'] or not out['energy_fresh']:
                self.inhibited = True
            out['rearm_required'] = self.inhibited
            out['stop_requested'] = self.inhibited or out['firmware_stop']
            return out

    def rearm(self, session_id, *, motors_stopped=False):
        with self.lock:
            s = self.snapshot()
            if motors_stopped is not True or session_id != s['session_id'] or s['firmware_stop'] or not s['energy_fresh']:
                return False
            self.inhibited = False
            return True

    def _ack_safe(self, session_id, event_id):
        s = self.snapshot(); f = s['fast'] or {}; d = s['diagnostics'] or {}
        return (s['connected'] and s['fast_fresh'] and s['diagnostics_fresh'] and s['energy_fresh']
                and type(session_id) is int and type(event_id) is int
                and s['session_id'] == session_id and f.get('collision_event_id') == event_id
                and f.get('collision_latched') is True and f.get('collision_active') is False
                and f.get('raw_sw_l') is False and f.get('raw_sw_r') is False
                and f.get('sw_l') == 0 and f.get('sw_r') == 0
                and f.get('safety_valid') is True and f.get('rasp_connected') is True
                and f.get('comm_timeout') is False and d.get('critical_fault') is False
                and d.get('system_ready') is True)

    def request_ack(self, session_id, event_id, *, motors_stopped=False):
        with self.lock:
            if motors_stopped is not True or not self._ack_safe(session_id, event_id):
                return False
            self.inhibited = True
            self.pending_ack = (session_id, event_id, time.monotonic() + 0.2)
            return True  # queued, not confirmed by firmware

    def _run(self):
        import serial
        while not self.quit.is_set():
            try:
                with serial.Serial(self.port, BAUD, timeout=0.02, write_timeout=0.05, exclusive=True) as s:
                    s.reset_input_buffer()
                    with self.lock:
                        self._clear(); self.connected = True; self.error = None; self.stats['opens'] += 1
                    buf = bytearray(); discard = False; due = time.monotonic()
                    while not self.quit.is_set():
                        now = time.monotonic()
                        if now >= due:
                            if s.write(b'HB\n') != 3: raise OSError('short heartbeat')
                            with self.lock: self.stats['heartbeat'] += 1
                            due = now + HEARTBEAT
                        with self.lock:
                            self.snapshot()
                            if self.pending_ack is not None:
                                sid, eid, expiry = self.pending_ack
                                self.pending_ack = None
                                if time.monotonic() <= expiry and self._ack_safe(sid, eid):
                                    cmd = f'ACK:{sid}:{eid}\n'.encode('ascii')
                                    if s.write(cmd) != len(cmd): raise OSError('short ACK')
                                    self.stats['ack_sent'] += 1
                        chunk = s.read(min(4096, max(1, s.in_waiting)))
                        for b in chunk:
                            if b == 10:
                                if not discard and buf.strip(): self._accept(bytes(buf))
                                buf.clear(); discard = False
                            elif not discard:
                                buf.append(b)
                                if len(buf) > 8192:
                                    buf.clear(); discard = True
                                    with self.lock: self.stats['invalid'] += 1
            except (OSError, serial.SerialException) as e:
                with self.lock: self.error = str(e); self.stats['disconnects'] += 1
            finally:
                with self.lock: self.connected = False; self._clear()
            self.quit.wait(0.5)
