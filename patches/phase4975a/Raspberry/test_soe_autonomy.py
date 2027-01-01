#!/usr/bin/env python3
"""TurboPi 4.9.4: independent experimental SOE and power-based runtime.

Offline replay only; depends on the validated Phase 4.9.3 module.
All anchors are hypothetical; no official firmware values are changed.
"""
import argparse
import csv
import math
from collections import deque

from test_soc_experimental import (
    ExperimentalSOC, ENERGY_WH, UINT32, numeric, self_test as soc_self_test,
)

POWER_MIN_W = 0.5
CURRENT_MIN_A = 0.05
REQUIRED = {
    'session_id', 'energy_seq', 'energy_ms', 'voltage', 'current', 'power',
    'ina_raw_valid', 'r_shunt_ohm', 'current_offset_a', 'voltage_offset_v',
    'current_direction', 'ina_ok', 'ina_identified',
    'ina_configuration_valid', 'voltage_valid', 'current_valid',
    'power_valid', 'shunt_saturated',
}


def direction(i, p):
    if i > CURRENT_MIN_A and p >= POWER_MIN_W:
        return 'DESCARGA'
    if i < -CURRENT_MIN_A and p <= -POWER_MIN_W:
        return 'CARGA'
    return 'REPOUSO'


class PowerWindow:
    """Time-weighted trailing mean; exact for linearly interpolated segments."""
    def __init__(self, seconds):
        if not math.isfinite(seconds) or not 1 <= seconds <= 600:
            raise ValueError('Window must be between 1 and 600 seconds')
        self.window = seconds
        self.reset()

    def reset(self, mode='SEM_AMOSTRA'):
        self.mode = mode
        self.segments = deque()
        self.duration = 0.0
        self.area = 0.0  # watt-seconds

    def add(self, mode, old_p, new_p, dt):
        if mode != self.mode:
            self.reset(mode)
        if mode not in ('DESCARGA', 'CARGA'):
            return
        a, b = abs(old_p), abs(new_p)
        self.segments.append((dt, a, b))
        self.duration += dt
        self.area += dt*(a+b)/2
        # Trim the oldest segment, including partial segments.
        excess = self.duration - self.window
        while excess > 1e-9 and self.segments:
            length, left, right = self.segments.popleft()
            trim = min(excess, length)
            boundary = left + (right-left)*trim/length
            self.area -= trim*(left+boundary)/2
            self.duration -= trim
            excess -= trim
            if length-trim > 1e-9:
                self.segments.appendleft((length-trim, boundary, right))
        if abs(self.duration-self.window) <= 1e-9:
            self.duration = self.window

    @property
    def average(self):
        if self.duration <= 0:
            return None
        return max(0.0, self.area/self.duration)

    @property
    def ready(self):
        return self.duration >= self.window - 1e-8


class ExperimentalSOE(ExperimentalSOC):
    def __init__(self, soc_anchor=None, soe_anchor=None, window=10.0):
        super().__init__(soc_anchor)
        if soe_anchor is not None and (not math.isfinite(soe_anchor)
                                       or not 0 <= soe_anchor <= 100):
            raise ValueError('SOE test anchor must be 0..100')
        self.soe_anchor = soe_anchor
        self.soe_active = False
        self.soe_spent = False
        self.soe_lost = False
        self.soe_base_net_wh = 0.0
        self.soe_status = 'SEM_ANCORA_SOE'
        self.power_window = PowerWindow(window)

    def invalidate(self, reason):
        super().invalidate(reason)
        if self.soe_active:
            self.soe_active = False
            self.soe_lost = True
        self.soe_status = reason
        self.power_window.reset()

    def remaining_wh(self):
        if not self.soe_active:
            return None
        return ENERGY_WH*self.soe_anchor/100 + (
            self.wh_in-self.wh_out-self.soe_base_net_wh
        )

    def observation(self, row):
        old = self.prev
        intervals = self.counts['intervalos_integrados']
        changed = super().observation(row)
        if not changed or self.prev is None:
            return changed
        ms, i, p = self.prev
        mode = direction(i, p)
        # A filter interval is added only if the base estimator actually
        # integrated it, and both endpoints are in the same power direction.
        if (old is not None and self.counts['intervalos_integrados'] > intervals
                and direction(old[1], old[2]) == mode
                and mode in ('DESCARGA', 'CARGA')):
            dt = ((ms-old[0]) & UINT32)/1000.0
            self.power_window.add(mode, old[2], p, dt)
        else:
            self.power_window.reset(mode)

        # Independent energy anchor: never derived from SOC.
        if not self.soe_spent and self.soe_anchor is not None:
            self.soe_active = self.soe_spent = True
            self.soe_base_net_wh = self.wh_in-self.wh_out
        self.soe_status = 'ANCORA_TESTE_SOE' if self.soe_active else (
            'ANCORA_SOE_PERDIDA' if self.soe_lost else 'SEM_ANCORA_SOE')
        remaining = self.remaining_wh()
        if remaining is not None and not 0 <= remaining <= ENERGY_WH:
            self.soe_active = False
            self.soe_lost = True
            self.soe_status = 'SOE_FORA_MODELO_NOMINAL'
            self.counts['SOE_FORA_MODELO_NOMINAL'] += 1
        return changed

    def result(self):
        r = super().result()
        energy = self.remaining_wh()
        window = self.power_window
        average = window.average
        runtime = charging = None
        if energy is not None and window.ready and average is not None and average >= POWER_MIN_W:
            if window.mode == 'DESCARGA':
                runtime = 60*energy/average
            elif window.mode == 'CARGA':
                charging = 60*(ENERGY_WH-energy)/average
        r.update(
            soe_status=self.soe_status,
            soe_test_pct=100*energy/ENERGY_WH if energy is not None else None,
            energy_remaining_test_wh=energy,
            power_mode=window.mode, power_filter_w=average,
            filter_covered_s=window.duration, filter_ready=window.ready,
            power_runtime_test_min=runtime,
            linear_charge_time_test_min=charging,
            official_soe_valid=False, official_autonomy_valid=False,
        )
        return r


def fmt(v, places=3):
    return '-' if v is None else f'{v:.{places}f}'


def show(est, row, elapsed):
    r = est.result()
    print(
        f'{elapsed:7.1f}s V={fmt(numeric(row, "voltage"))} '
        f'I={fmt(numeric(row, "current"))} {r["power_mode"]} '
        f'SOC_TESTE={fmt(r["soc_test_pct"])}% '
        f'SOE_TESTE={fmt(r["soe_test_pct"])}% '
        f'E_TESTE={fmt(r["energy_remaining_test_wh"])}Wh '
        f'P_FILT={fmt(r["power_filter_w"])}W '
        f'JANELA={r["filter_covered_s"]:.1f}s '
        f'READY={r["filter_ready"]} '
        f'AUT_WH_TESTE={fmt(r["power_runtime_test_min"], 1)}min '
        f'T_CARGA_LIN_TESTE={fmt(r["linear_charge_time_test_min"], 1)}min',
        flush=True,
    )


def summary(est):
    r = est.result()
    print('\n=== RESUMO FASE 4.9.4 (EXPERIMENTAL, NAO CALIBRADO) ===')
    print('Sessao:', est.session, '| SOC:', r['state'], '| SOE:', r['soe_status'])
    print('Amostras:', dict(est.counts), '| Tempo integrado:', f'{r["covered_s"]:.3f}s')
    print('Cobertura incompleta por falha/lacuna:', r['coverage_incomplete'])
    print(f'Qout/Qin: {r["q_out_mah"]:.6f} / {r["q_in_mah"]:.6f} mAh')
    print(f'Eout/Ein: {r["wh_out"]:.6f} / {r["wh_in"]:.6f} Wh')
    print(f'Balanco energia: {r["wh_in"]-r["wh_out"]:+.6f} Wh')
    print(f'Delta SOE teorico nominal: {(r["wh_in"]-r["wh_out"])*100/ENERGY_WH:+.6f} pp')
    print(f'SOC_TESTE: {fmt(r["soc_test_pct"])} %')
    print(f'SOE_TESTE INDEPENDENTE: {fmt(r["soe_test_pct"])} %')
    print(f'ENERGIA_TESTE RESTANTE: {fmt(r["energy_remaining_test_wh"])} Wh')
    print(f'MODO: {r["power_mode"]} P_FILT={fmt(r["power_filter_w"])} W '
          f'JANELA={r["filter_covered_s"]:.3f}s READY={r["filter_ready"]}')
    print(f'AUTONOMIA_WH_TESTE: {fmt(r["power_runtime_test_min"], 1)} min')
    print(f'TEMPO_CARGA_LINEAR_TESTE: {fmt(r["linear_charge_time_test_min"], 1)} min')
    print('Ancora SOC/SOE (arbitrarias):', est.test_anchor, '/', est.soe_anchor)
    print('SOC/SOE/autonomia oficiais: INALTERADOS, sem certificacao.')
    print('Tempo de carga linear NAO considera a fase CV, BMS ou perdas.')


def replay(path, est):
    with open(path, newline='', encoding='utf-8-sig') as handle:
        reader = csv.DictReader(handle)
        missing = REQUIRED.difference(reader.fieldnames or ())
        if missing:
            raise ValueError('CSV incompativel; faltam: '+', '.join(sorted(missing)))
        last = -1.0
        for row in reader:
            changed = est.observation(row)
            t = numeric(row, 'elapsed_s')
            if t is None:
                t = est.covered_s
            if changed and (last < 0 or t-last >= 5):
                show(est, row, t)
                last = t


def self_test():
    soc_self_test()
    def sample(seq, ms, i, v=7.4, valid=True, session=1):
        return dict(
            session_id=session, energy_seq=seq & UINT32, energy_ms=ms & UINT32,
            voltage=v, current=i, power=v*i,
            ina_ok=True, ina_raw_valid=valid, ina_identified=True,
            ina_configuration_valid=True, voltage_valid=True,
            current_valid=True, power_valid=True, shunt_saturated=False,
            r_shunt_ohm=.005, current_offset_a=.000675,
            voltage_offset_v=0., current_direction=1,
        )

    def close(a, b):
        assert math.isclose(a, b, abs_tol=1e-7), (a, b)

    # SOC and SOE anchors are deliberately different; energy changes by Wh.
    e = ExperimentalSOE(40, 50, 10)
    for n in range(601):
        e.observation(sample(n, n*100, 1.0, 8.0))
    r = e.result()
    close(r['soe_test_pct'], 50-(8/60)/ENERGY_WH*100)
    close(r['soc_test_pct'], 40-(1000/60)/3000*100)
    close(r['power_filter_w'], 8)
    close(r['power_runtime_test_min'], (11.1-8/60)*60/8)
    assert r['filter_ready'] and r['linear_charge_time_test_min'] is None
    # Duplicate must not extend window or change energy.
    previous = e.result()
    e.observation(sample(600, 60000, 1.0, 8.0))
    assert e.result()['energy_remaining_test_wh'] == previous['energy_remaining_test_wh']
    # Power polarity transition clears discharge filter immediately.
    e.observation(sample(601, 60100, -1.0, 8.0))
    assert e.result()['power_runtime_test_min'] is None
    assert e.result()['linear_charge_time_test_min'] is None
    for n in range(602, 702):
        e.observation(sample(n, n*100, -1.0, 8.0))
    assert e.result()['filter_ready'] and e.result()['linear_charge_time_test_min'] is not None
    assert e.result()['power_runtime_test_min'] is None
    # A gap or bad sample invalidates both anchors and resets filtering.
    e.observation(sample(702, 71000, -1.0))
    r = e.result()
    assert r['soe_test_pct'] is None and r['soc_test_pct'] is None and not r['filter_ready']
    e.observation(sample(703, 71100, -1.0))
    assert not e.soe_active
    # A linear ramp and partial-segment trim with uneven sample lengths.
    w = PowerWindow(2.0)
    w.add('DESCARGA', 2, 4, 1)
    w.add('DESCARGA', 4, 10, 3)
    # Last two seconds are from 6 W to 10 W: average 8.
    close(w.average, 8)
    close(w.duration, 2)
    w.reset('REPOUSO')
    assert w.average is None and not w.ready
    # No automatic SOE from a SOC anchor, even after good data.
    no_soe = ExperimentalSOE(50, None)
    no_soe.observation(sample(0, 0, 1))
    no_soe.observation(sample(1, 100, 1))
    assert no_soe.result()['soc_test_pct'] is not None
    assert no_soe.result()['soe_test_pct'] is None
    # Invalid sample and a changed session cannot reuse an energy anchor.
    broken = ExperimentalSOE(None, 50)
    broken.observation(sample(0, 0, 1))
    broken.observation(sample(1, 100, 1, valid=False))
    assert broken.soe_lost and not broken.soe_active
    try:
        broken.observation(sample(0, 0, 1, session=2))
        raise AssertionError('Expected session error')
    except RuntimeError:
        pass
    # Bound violations are not clipped and cannot be re-anchored.
    bounds = ExperimentalSOE(50, 0)
    bounds.observation(sample(0, 0, 1))
    bounds.observation(sample(1, 100, 1))
    assert bounds.soe_lost and bounds.result()['soe_test_pct'] is None
    print('SELF TEST 4.9.4 OK: ancoras independentes, Wh, janela temporal, '
          'autonomia, troca de sinal, carga linear, lacuna, limites e falha.')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--self-test', action='store_true')
    mode.add_argument('--replay', metavar='CSV')
    ap.add_argument('--soc-test-anchor', type=float, metavar='PCT')
    ap.add_argument('--soe-test-anchor', type=float, metavar='PCT')
    ap.add_argument('--window-seconds', type=float, default=10)
    args = ap.parse_args()
    if args.self_test:
        self_test()
        return 0
    try:
        est = ExperimentalSOE(args.soc_test_anchor, args.soe_test_anchor, args.window_seconds)
    except ValueError as exc:
        ap.error(str(exc))
    print('=== TURBOPI FASE 4.9.4 | SOE E AUTONOMIA EXPERIMENTAIS ===')
    print(f'Janela de potencia: {args.window_seconds:g}s; energia nominal: {ENERGY_WH:g}Wh.')
    print('Ancoras arbitrarias; nao representam o estado real da bateria.')
    rc = 0
    try:
        replay(args.replay, est)
    except (OSError, ValueError, RuntimeError) as exc:
        print('ERRO:', exc)
        rc = 1
    except KeyboardInterrupt:
        print('Interrompido pelo usuario.')
        rc = 130
    summary(est)
    return rc if rc else (0 if est.counts['validas'] else 1)


if __name__ == '__main__':
    raise SystemExit(main())
