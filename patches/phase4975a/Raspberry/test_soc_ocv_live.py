#!/usr/bin/env python3
"""Phase 4.9.7.3: manual relaxed-voltage anchor, live experimental SOC.

Existing 4.9.3 integration; never certifies or writes official SOC or safety.
"""
import argparse
import json
import math
import time
from pathlib import Path

from test_soc_experimental import ExperimentalSOC, CAPACITY_MAH, self_test as test_integrator
from test_ina226_calibration import decode

# Exact generic 2S table already in SystemConfig.h (OCV_CALIBRATED=false).
OCV = ((6.4,0), (6.8,5), (7.0,10), (7.2,20), (7.4,40),
       (7.6,60), (7.8,75), (8.0,85), (8.2,95), (8.4,100))
EXPECTED = (.00635, .000675, -.365, 1)
MIN_REST_MIN = 30
MAX_DELAY_S = 180
MAX_CELL_DELTA_V = .10  # Engineering screening only, not a protection limit.

def finite(x):
    return isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x)

def require(cond,message):
    if not cond:
        raise ValueError(message)

def ocv_pct(volts):
    require(finite(volts) and OCV[0][0] <= volts <= OCV[-1][0],
            'Tensao fora da tabela experimental.')
    for (v0,p0),(v1,p1) in zip(OCV,OCV[1:]):
        if v0 <= volts <= v1:
            return p0+(p1-p0)*(volts-v0)/(v1-v0)
    raise ValueError('Tensao fora da tabela.')

def make_anchor(cell1,cell2,rest_min,delay_s,pack_v=None):
    require(all(finite(x) for x in (cell1,cell2,rest_min,delay_s)), 'Valor nao finito.')
    require(MIN_REST_MIN <= rest_min, 'Repouso de pelo menos 30 min requerido.')
    require(0 <= delay_s <= MAX_DELAY_S, 'Medicao antiga: nao ancorar automaticamente.')
    require(all(3.2 <= v <= 4.2 for v in (cell1,cell2)), 'Celula fora da faixa do modelo.')
    delta=abs(cell1-cell2)
    require(delta <= MAX_CELL_DELTA_V+1e-9,
            'Diferenca entre celulas acima de 100 mV; nao ancorar neste modelo.')
    total=round(cell1+cell2,8)
    if pack_v is not None:
        require(finite(pack_v) and abs(total-pack_v)<=.06, 'Soma das celulas e pack divergentes.')
    pct=ocv_pct(total)
    return dict(cell1_v=cell1,cell2_v=cell2,pack_sum_v=total,
                pack_measured_v=pack_v,cell_delta_v=delta,
                manual_rest_min=rest_min,manual_delay_before_live_s=delay_s,
                source='OCV_GENERICA_2S_MEDICAO_MANUAL',
                soc_ocv_estimate_pct=pct,
                capacity_nominal_mah=CAPACITY_MAH,
                unobserved_startup=True,
                official_valid=False)

def checked_packet(snap):
    row,cfg=decode(snap)  # same raw/header/freshness/STOP checks as 4.9.7.1
    require(all(math.isclose(x,y, rel_tol=0, abs_tol=5e-7)
                for x,y in zip(cfg[:4],EXPECTED)),
            'Configuracao diferente da fase 4.9.7.2; conferir firmware.')
    require(row['current'] >= -.05, 'Corrente negativa: teste somente com carregador desligado.')
    return snap['energy']

def consume(est, snap):
    packet=checked_packet(snap)
    # Do not count duplicate snapshots. The underlying integrator also rejects duplicates.
    if packet['session_id']==est.session and packet['energy_seq']==est.last_seq:
        return False
    changed=est.observation(packet)
    require(est.anchor_active and not est.coverage_incomplete,
            'Ancora perdida por dados invalidos, lacuna ou limite do modelo.')
    return changed

def display(est, packet, t):
    r=est.result()
    pct=r['soc_test_pct']
    print(f'{t:7.1f}s  V={packet["voltage"]:.3f}V  I={packet["current"]:+.3f}A  '
          f'SOC_EST={pct:.2f}%  Qout={r["q_out_mah"]:.3f}mAh  '
          f'Qin={r["q_in_mah"]:.3f}mAh  STOP=True',flush=True)

def run_live(anchor, seconds, port=None):
    from esp32_bridge import ESP32Bridge
    from esp32_config import PORT
    bridge=ESP32Bridge(port or PORT)
    est=ExperimentalSOC(anchor['soc_ocv_estimate_pct'])
    started=None
    last_print=-5.0
    boot=time.monotonic()
    status='INTERROMPIDO'
    error=None
    first_wait_s=None
    try:
        bridge.start()
        while True:
            now=time.monotonic()
            if started is not None and now-started>=seconds:
                status='JANELA_CONCLUIDA'
                break
            snap=bridge.snapshot()
            if started is None:
                require(now-boot<=8,'Sem telemetria inicial valida em 8 s.')
                if not snap.get('connected') or not snap.get('energy_fresh') or not snap.get('energy'):
                    time.sleep(.025)
                    continue
                checked_packet(snap)
                first_wait_s=now-boot
                require(anchor['manual_delay_before_live_s']+first_wait_s <= MAX_DELAY_S,
                        'Atraso total acima de 180 s; nao ancorar.')
                started=now
            if consume(est,snap):
                elapsed=now-started
                if elapsed-last_print>=5:
                    display(est,snap['energy'],elapsed)
                    last_print=elapsed
            time.sleep(.025)
    except KeyboardInterrupt:
        status='INTERROMPIDO'
        error='Interrompido pelo operador.'
    except (ValueError,RuntimeError,OSError,KeyError,TypeError) as exc:
        status='INVALIDADO'
        error=str(exc)
        est.invalidate('FALHA_OU_LACUNA_LIVE')
    finally:
        try:
            bridge.stop()
        except (RuntimeError,OSError) as exc:
            status='INVALIDADO'
            error='Bridge stop: '+str(exc)
            est.invalidate('FALHA_PARADA_BRIDGE')
    snapshot=bridge.snapshot()
    r=est.result()
    if not snapshot.get('stop_requested') or r['covered_s']<=0:
        status='INVALIDADO'
        error=error or 'STOP final ou janela integrada nao confirmado.'
        est.invalidate('JANELA_INVALIDA')
        r=est.result()
    historical_pct=r['soc_test_pct']
    print('\n=== RESULTADO 4.9.7.3 — ESTIMATIVA, NAO CALIBRADA ===')
    print('Estado:',status,'| erro:',error or '-')
    print('Ancora OCV estimada:',f'{anchor["soc_ocv_estimate_pct"]:.2f}%')
    print('Tempo integrado:',f'{r["covered_s"]:.3f}s','| amostras:',dict(est.counts))
    print('Qout/Qin:',f'{r["q_out_mah"]:.4f}/{r["q_in_mah"]:.4f} mAh')
    print('SOC_EST_HISTORICO:', '-' if historical_pct is None else f'{historical_pct:.2f}%')
    print('Lacuna inicial (boot): NAO MEDIDA; capacidade nominal 3000mAh; OCV generica.')
    print('SOC OFICIAL VALIDO: False | LIVE APOS ENCERRAR: False | STOP FINAL:',snapshot.get('stop_requested'))
    return dict(schema='turbopi.soc.ocv.experimental.v1',anchor=anchor,
                configuration_expected=list(EXPECTED),status=status,error=error,
                session_id=est.session,counts=dict(est.counts),
                integrated_s=r['covered_s'],q_out_mah=r['q_out_mah'],q_in_mah=r['q_in_mah'],
                soc_est_historical_pct=historical_pct,
                initial_bridge_wait_s=first_wait_s,
                post_anchor_gap=r['coverage_incomplete'],historical_only=True,
                official_soc_valid=False,live_soc_valid=False,
                stop_final=snapshot.get('stop_requested') is True)

def prompt_float(text):
    return float(input(text).strip().replace(',','.'))

def prompt_anchor():
    print('Use somente medidas NOVAS, diretamente nas celulas em repouso, nao na BMS sob carga.')
    print('Desligue o carregador e todos os consumidores para medir; nao contorne a BMS.')
    require(input('Confirmou repouso sem carga/descarga e mesma bateria, sem reconectar carregador? [sim/nao] ').strip().lower()=='sim',
            'Repouso nao confirmado.')
    c1=prompt_float('Celula 1 (V): ')
    c2=prompt_float('Celula 2 (V): ')
    pack=input('Pack 2S em repouso (V), ENTER se nao mediu: ').strip().replace(',','.')
    rest=prompt_float('Minutos em repouso antes da medicao: ')
    delay=prompt_float('Segundos aproximados entre medir e iniciar este teste (incluindo boot): ')
    return make_anchor(c1,c2,rest,delay,None if not pack else float(pack))

def self_test():
    test_integrator()
    a=make_anchor(4.01,3.95,30,60,7.97)
    assert math.isclose(a['soc_ocv_estimate_pct'],83.0,abs_tol=1e-8)
    assert a['official_valid'] is False
    for args in ((4.02,3.85,30,60),(4.21,4.0,30,60),(4.0,4.0,5,45),
                 (4.0,4.0,30,181),(4.0,4.0,30,60,7.8)):
        try: make_anchor(*args)
        except ValueError: pass
        else: raise AssertionError(args)
    def snap(seq,ms,i=1.0):
        rb=6092
        v=rb*.00125-.365
        rs=round((i-.000675)*.00635/.0000025)
        i=rs*.0000025/.00635+.000675
        p=dict(session_id=1,energy_seq=seq,energy_ms=ms,ms=ms+10,raw_bus=rb,raw_shunt=rs,
               voltage=v,current=i,power=v*i,r_shunt_ohm=.00635,current_offset_a=.000675,
               voltage_offset_v=-.365,current_direction=1,bus_lsb_v=.00125,shunt_lsb_mv=.0025,
               ina_manufacturer_id=0x5449,ina_die_id=0x2260,ina_configuration=0x4127,
               ina_ok=True,ina_raw_valid=True,ina_identified=True,ina_configuration_valid=True,
               voltage_valid=True,current_valid=True,power_valid=True,
               shunt_saturated=False,shunt_near_limit=False)
        return dict(connected=True,energy_fresh=True,energy_age_s=.02,session_id=1,
                    stop_requested=True,energy=p)
    e=ExperimentalSOC(a['soc_ocv_estimate_pct'])
    for n in range(601): consume(e,snap(n,n*100+100))
    assert abs(e.q_out-1000/60)<.005
    assert abs(e.result()['soc_test_pct']-(83-100/180))<.001
    assert not consume(e,snap(600,60100))
    try: consume(e,snap(601,61200))
    except ValueError: pass
    else: raise AssertionError('gap aceito')
    assert not e.anchor_active
    wrong=snap(1,100)
    wrong['energy']['voltage_offset_v']=-.36
    wrong['energy']['voltage']+=.005
    wrong['energy']['power']=wrong['energy']['voltage']*wrong['energy']['current']
    for s in (dict(snap(1,100),stop_requested=False),dict(snap(1,100),energy_age_s=.9),
              snap(1,100,-.2),wrong):
        try: checked_packet(s)
        except ValueError: pass
        else: raise AssertionError('estado inseguro aceito')
    print('SELF TEST 4.9.7.3 OK: OCV generica, repouso, atraso, delta celulas, '
          'coerencia pack, integracao, duplicata, lacuna, STOP e configuracao.')

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    mode=ap.add_mutually_exclusive_group(required=True)
    mode.add_argument('--self-test',action='store_true')
    mode.add_argument('--live',action='store_true')
    ap.add_argument('--seconds',type=float,default=180)
    ap.add_argument('--port')
    ap.add_argument('--out',type=Path)
    args=ap.parse_args()
    if args.self_test:
        self_test()
        return 0
    try:
        require(finite(args.seconds) and 15<=args.seconds<=600,'Janela entre 15 e 600 s.')
        require(args.out is not None and not args.out.exists(),'Informe --out com caminho novo.')
        anchor=prompt_anchor()
        print(f'OCV inicial: {anchor["pack_sum_v"]:.3f} V; SOC ESTIMADO {anchor["soc_ocv_estimate_pct"]:.1f}%.')
        print('Nao e SOC oficial. Integracao inicia na primeira amostra valida.')
        result=run_live(anchor,args.seconds,args.port)
        with args.out.open('x',encoding='utf-8') as f:
            json.dump(result,f,indent=2,allow_nan=False)
            f.write('\n')
        print('Historico salvo (nao retomar como SOC atual):',args.out)
        return 0 if result['status']=='JANELA_CONCLUIDA' else 1
    except (ValueError,OSError,RuntimeError,KeyboardInterrupt,EOFError) as exc:
        print('NAO INICIALIZADO:',exc)
        return 1

if __name__=='__main__':
    raise SystemExit(main())
