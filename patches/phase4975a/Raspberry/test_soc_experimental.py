#!/usr/bin/env python3
"""TurboPi 4.9.3: read-only experimental Coulomb/energy counting.

An optional test anchor is arbitrary, never a measured battery SOC.
No official flags, firmware, motor controls, ACK or NVS are changed.
"""
import argparse
import csv
import math
import time
from collections import Counter

UINT32 = 0xFFFFFFFF
MAX_GAP_MS = 500
CAPACITY_MAH = 3000.0  # Nominal spec, not measured capacity.
ENERGY_WH = 22.2


def numeric(row, key):
    value = row.get(key)
    if isinstance(value, bool) or value is None:
        return None
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    return result if math.isfinite(result) else None


def u32(row, key):
    value = row.get(key)
    if type(value) is int:
        result = value
    elif isinstance(value, str) and value.isascii() and value.isdigit():
        result = int(value)
    else:
        return None
    return result if 0 <= result <= UINT32 else None


def flag(row, key, expected=True):
    value = row.get(key)
    return value is expected or (type(value) is str and
                                  value == str(expected))


def split_area(a, b, hours):
    """Positive/negative areas of the linearly interpolated segment."""
    if a >= 0 and b >= 0:
        return (a+b)*hours/2, 0.0
    if a <= 0 and b <= 0:
        return 0.0, -(a+b)*hours/2
    fraction = abs(a)/(abs(a)+abs(b))
    first = abs(a)*hours*fraction/2
    second = abs(b)*hours*(1-fraction)/2
    return (first, second) if a > 0 else (second, first)


class ExperimentalSOC:
    def __init__(self, test_anchor=None):
        if test_anchor is not None and (not math.isfinite(test_anchor)
                                       or not 0 <= test_anchor <= 100):
            raise ValueError("Test anchor must be 0..100")
        self.test_anchor = test_anchor
        self.anchor_active = False
        self.anchor_spent = False
        self.anchor_lost = False
        self.session = None
        self.last_seq = None
        self.prev = None
        self.config = None
        self.q_out = self.q_in = self.wh_out = self.wh_in = 0.0
        self.covered_s = 0.0
        self.coverage_incomplete = False
        self.counts = Counter()
        self.discharge_s = self.discharge_ah = 0.0
        self.status = 'SEM_AMOSTRA'

    def invalidate(self, reason):
        self.counts[reason] += 1
        if self.anchor_active:
            self.anchor_active = False
            self.anchor_lost = True
        self.coverage_incomplete = True
        self.prev = None
        self.discharge_s = self.discharge_ah = 0.0
        self.status = reason

    def observation(self, row):
        sid, seq, ms = (u32(row, k) for k in
                        ('session_id', 'energy_seq', 'energy_ms'))
        if None in (sid, seq, ms):
            self.invalidate('HEADER_INVALIDO')
            return False
        if self.session is None:
            self.session = sid
        elif self.session != sid:
            self.invalidate('SESSAO_ALTERADA')
            raise RuntimeError('Nova sessao ESP32: encerrado sem misturar dados.')
        if self.last_seq is not None:
            advance = (seq-self.last_seq) & UINT32
            if advance == 0:
                self.counts['duplicadas'] += 1
                return False
            if advance > UINT32//2:
                self.invalidate('SEQ_FORA_ORDEM')
                return False
        else:
            advance = 1
        self.last_seq = seq
        self.counts['observadas'] += 1
        v, i, p = (numeric(row, k) for k in ('voltage', 'current', 'power'))
        config = tuple(numeric(row, k) for k in (
            'r_shunt_ohm', 'current_offset_a', 'voltage_offset_v',
            'current_direction'))
        valid = (
            all(flag(row, k) for k in (
                'ina_ok', 'ina_raw_valid', 'ina_identified',
                'ina_configuration_valid', 'voltage_valid',
                'current_valid', 'power_valid')) and
            flag(row, 'shunt_saturated', False) and
            None not in (v, i, p) and v > 0 and
            None not in config and config[0] > 0 and
            config[3] in (-1, 1) and abs(v*i-p) <= 0.02
        )
        if not valid:
            self.invalidate('AMOSTRA_INVALIDA')
            return True
        if self.config is None:
            self.config = config
        elif self.config != config:
            self.invalidate('CONFIG_ALTERADA')
            raise RuntimeError('Calibracao/configuracao alterada durante o teste.')
        self.counts['validas'] += 1
        if self.prev is not None:
            old_ms, old_i, old_p = self.prev
            dt = (ms-old_ms) & UINT32
            if dt == 0 or dt > MAX_GAP_MS:
                self.invalidate('GAP_TIMESTAMP')
            else:
                if advance > 1:
                    self.counts['amostras_nao_observadas'] += advance-1
                    self.counts['intervalos_interpolados'] += 1
                h = dt/3600000.0
                out, inc = split_area(old_i, i, h)
                wo, wi = split_area(old_p, p, h)
                self.q_out += out*1000
                self.q_in += inc*1000
                self.wh_out += wo
                self.wh_in += wi
                self.covered_s += dt/1000.0
                self.counts['intervalos_integrados'] += 1
                if i > 0.05 and old_i > 0.05:
                    self.discharge_s += dt/1000.0
                    self.discharge_ah += out
                else:
                    self.discharge_s = self.discharge_ah = 0.0
        if not self.anchor_spent and self.test_anchor is not None:
            self.anchor_active = self.anchor_spent = True
            self.anchor_q = self.q_in-self.q_out
        self.prev = (ms, i, p)
        self.status = 'ANCORA_TESTE' if self.anchor_active else (
            'ANCORA_PERDIDA' if self.anchor_lost else 'SEM_ANCORA')
        # Check bounds at every valid sample, not only when printing.
        if self.anchor_active and not 0 <= self.test_soc() <= 100:
            self.anchor_active = False
            self.anchor_lost = True
            self.counts['FORA_MODELO_NOMINAL'] += 1
            self.status = 'FORA_MODELO_NOMINAL'
        return True

    def test_soc(self):
        return self.test_anchor + (
            self.q_in-self.q_out-self.anchor_q)*100/CAPACITY_MAH

    def result(self):
        soc = self.test_soc() if self.anchor_active else None
        state = self.status
        remaining_mah = CAPACITY_MAH*soc/100 if soc is not None else None
        remaining_wh_nominal = ENERGY_WH*soc/100 if soc is not None else None
        runtime_min = None
        if remaining_mah is not None and self.discharge_s >= 10:
            average_a = self.discharge_ah*3600/self.discharge_s
            if average_a > 0.05:
                runtime_min = remaining_mah/1000/average_a*60
        return {
            'state': state, 'session_id': self.session,
            'soc_test_pct': soc, 'remaining_mah_test': remaining_mah,
            'remaining_wh_nominal_test': remaining_wh_nominal,
            'runtime_min_test': runtime_min,
            'q_out_mah': self.q_out, 'q_in_mah': self.q_in,
            'wh_out': self.wh_out, 'wh_in': self.wh_in,
            'covered_s': self.covered_s,
            'coverage_incomplete': self.coverage_incomplete,
            'official_soc_valid': False, # This tool can never certify SOC.
        }


def fmt(value, places=3):
    return '-' if value is None else f'{value:.{places}f}'


def show(est, row=None, source_s=None):
    r = est.result()
    prefix = f'{source_s:7.1f}s ' if source_s is not None else ''
    vi = (f'V={fmt(numeric(row, "voltage"))} I={fmt(numeric(row, "current"))} '
          if row else '')
    print(prefix + vi + f'{r["state"]} '
          f'SOC_TESTE={fmt(r["soc_test_pct"])}% '
          f'Qout={r["q_out_mah"]:.3f}mAh Qin={r["q_in_mah"]:.3f}mAh '
          f'Eout={r["wh_out"]:.4f}Wh Ein={r["wh_in"]:.4f}Wh '
          f'AUT_TESTE={fmt(r["runtime_min_test"], 1)}min', flush=True)


def summary(est):
    r = est.result()
    print('\n=== RESUMO EXPERIMENTAL (NAO CALIBRADO) ===')
    print('Sessao:', est.session, '| Estado:', r['state'])
    print('Amostras:', dict(est.counts))
    print(f'Tempo integrado: {r["covered_s"]:.3f}s')
    print('Cobertura incompleta por falha/lacuna:', r['coverage_incomplete'])
    print(f'Carga consumida: {r["q_out_mah"]:.5f} mAh')
    print(f'Carga recebida: {r["q_in_mah"]:.5f} mAh')
    print(f'Balanco liquido: {r["q_in_mah"]-r["q_out_mah"]:+.5f} mAh')
    print(f'Energia consumida: {r["wh_out"]:.6f} Wh')
    print(f'Energia recebida: {r["wh_in"]:.6f} Wh')
    print(f'Delta SOC teorico (capacidade nominal): '
          f'{(r["q_in_mah"]-r["q_out_mah"])*100/CAPACITY_MAH:+.5f} pp')
    print(f'SOC_TESTE: {fmt(r["soc_test_pct"])} %')
    print(f'SOE nominal de teste: {fmt(r["remaining_wh_nominal_test"])} Wh')
    print(f'Autonomia de teste: {fmt(r["runtime_min_test"],1)} min')
    print('SOC/SOE/autonomia oficiais: NAO ALTERADOS; sem certificacao.')
    if est.test_anchor is not None:
        print('Ancora arbitraria para demonstracao:', est.test_anchor, '%; NAO e SOC real.')


def replay(path, est):
    required = {'session_id', 'energy_seq', 'energy_ms', 'voltage', 'current',
                'power', 'ina_raw_valid', 'r_shunt_ohm', 'current_offset_a',
                'voltage_offset_v', 'current_direction', 'ina_ok',
                'ina_identified', 'ina_configuration_valid', 'voltage_valid',
                'current_valid', 'power_valid', 'shunt_saturated'}
    with open(path, newline='', encoding='utf-8-sig') as handle:
        reader = csv.DictReader(handle)
        missing = required.difference(reader.fieldnames or ())
        if missing:
            raise ValueError('CSV incompativel; faltam: '+', '.join(sorted(missing)))
        last = -5.0
        for row in reader:
            changed = est.observation(row)
            elapsed = numeric(row, 'elapsed_s')
            t = elapsed if elapsed is not None else est.covered_s
            if changed and t-last >= 5:
                show(est, row, t)
                last = t


def live(seconds, port, est):
    from esp32_bridge import ESP32Bridge
    from esp32_config import PORT
    b = ESP32Bridge(port or PORT)
    started = time.monotonic()
    last_print = -5.0
    stale = False
    try:
        b.start()
        while time.monotonic()-started < seconds:
            snap = b.snapshot()
            if snap.get('stop_requested') is not True:
                est.invalidate('STOP_NAO_ATIVO')
                raise RuntimeError('Bridge STOP nao esta ativo; teste encerrado.')
            packet = snap.get('energy') or {}
            if not snap.get('connected') or not snap.get('energy_fresh') or not packet:
                if est.session is not None and not stale:
                    est.invalidate('LINK_OU_AMOSTRA_EXPIRADA')
                stale = True
                time.sleep(.025)
                continue
            stale = False
            if 'ina_raw_valid' not in packet:
                raise RuntimeError('Firmware sem campos da Fase 4.8.1.')
            if (u32(packet, 'energy_seq') != est.last_seq or
                    u32(packet, 'session_id') != est.session):
                elapsed = time.monotonic()-started
                if est.observation(packet) and elapsed-last_print >= 5:
                    show(est, packet, elapsed)
                    last_print = elapsed
            time.sleep(.025)
    finally:
        b.stop()
        print('Bridge:', b.snapshot().get('stats'), 'STOP FINAL:', b.snapshot().get('stop_requested'))


def self_test():
    def sample(seq, ms, i, sid=1, valid=True):
        return dict(session_id=sid, energy_seq=seq & UINT32, energy_ms=ms & UINT32,
                    voltage=7.4, current=i, power=7.4*i,
                    ina_ok=True, ina_raw_valid=valid, ina_identified=True,
                    ina_configuration_valid=True, voltage_valid=True,
                    current_valid=True, power_valid=True, shunt_saturated=False,
                    r_shunt_ohm=.005, current_offset_a=.000675,
                    voltage_offset_v=0., current_direction=1)
    def close(a, b):
        assert math.isclose(a, b, abs_tol=1e-7), (a, b)
    e = ExperimentalSOC(50)
    for n in range(601):
        e.observation(sample(n, n*100, 1.422861))
    close(e.q_out, 23.71435)
    close(e.result()['soc_test_pct'], 49.20952166666667)
    assert e.result()['runtime_min_test'] is not None
    old = e.q_out
    e.observation(sample(600, 60000, 1.422861))
    close(e.q_out, old)
    e.observation(sample(601, 61000, 1.422861))
    assert e.result()['soc_test_pct'] is None and e.anchor_lost
    close(e.q_out, old)
    e.observation(sample(602, 61100, 1.422861))
    assert e.q_out > old and e.result()['soc_test_pct'] is None
    try:
        e.observation(sample(1, 100, 1, sid=2))
        raise AssertionError('Expected session rejection')
    except RuntimeError:
        pass
    c = ExperimentalSOC(50)
    for n in range(601):
        c.observation(sample(n, n*100, -1.0))
    close(c.q_in, 1000/60)
    close(c.result()['soc_test_pct'], 50+100/180)
    assert c.result()['runtime_min_test'] is None
    a = ExperimentalSOC(50)
    a.observation(sample(1, 100, 1))
    a.observation(sample(2, 200, -1))
    close(a.q_out, 1000*.025/3600)
    close(a.q_in, 1000*.025/3600)
    a.observation(sample(3, 300, -1, valid=False))
    assert a.result()['soc_test_pct'] is None
    b = ExperimentalSOC()
    b.observation(sample(UINT32, UINT32-49, 1))
    b.observation(sample(0, 50, 1))
    close(b.covered_s, .1)
    assert b.result()['soc_test_pct'] is None
    assert b.result()['official_soc_valid'] is False
    print('SELF TEST OK: descarga, carga, cruzamento de zero, duplicata, lacuna, falha, sessao, wrap uint32, sem ancora.')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--self-test', action='store_true')
    mode.add_argument('--replay', metavar='CSV')
    mode.add_argument('--live', action='store_true')
    ap.add_argument('--test-anchor', type=float, metavar='PCT',
                    help='Arbitrary demo anchor, NEVER real battery SOC')
    ap.add_argument('--seconds', type=float, default=60)
    ap.add_argument('--port')
    args = ap.parse_args()
    if args.self_test:
        self_test()
        return 0
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        ap.error('--seconds must be finite and positive')
    try:
        est = ExperimentalSOC(args.test_anchor)
    except ValueError as exc:
        ap.error(str(exc))
    print('=== TURBOPI FASE 4.9.3 | EXPERIMENTAL, NAO CALIBRADO ===')
    rc = 0
    try:
        if args.replay:
            replay(args.replay, est)
        else:
            live(args.seconds, args.port, est)
    except (RuntimeError, ValueError, OSError) as exc:
        print('ERRO:', exc)
        rc = 1
    except KeyboardInterrupt:
        print('Interrompido pelo usuario.')
    summary(est)
    if est.counts['validas'] == 0:
        print('Nenhuma amostra valida.')
        rc = 1
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
