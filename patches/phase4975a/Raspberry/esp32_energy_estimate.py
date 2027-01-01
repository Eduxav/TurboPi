"""Provisional terminal-energy estimator. No actuator or protection outputs."""
import math
from test_soc_experimental import ENERGY_WH
from test_soe_autonomy import ExperimentalSOE

ANCHOR_METHOD='SOC_RESUME_X_NOMINAL_ENERGY'
WINDOW_S=10.0

def need(ok,msg):
    if not ok: raise ValueError(msg)

def num(x):
    return type(x) in (int,float) and math.isfinite(x)

def validate_energy(e,soc_integrated_s):
    need(isinstance(e,dict) and e.get('schema')==1 and e.get('anchor_method')==ANCHOR_METHOD,
         'Extensao energetica invalida')
    need(e.get('official_valid') is False and e.get('continuity_confirmed') is False and
         e.get('prior_wh_unknown') is True and type(e.get('model_valid')) is bool,
         'Flags energeticas invalidas')
    need(e.get('nominal_wh')==ENERGY_WH,'Energia nominal diferente')
    for k in ('anchor_soc_pct','anchor_wh','wh_out','wh_in','covered_s','last_soc_integrated_s'):
        need(num(e.get(k)) and e[k]>=0,'Energia: campo invalido '+k)
    need(0<=e['anchor_soc_pct']<=100 and abs(e['anchor_wh']-ENERGY_WH*e['anchor_soc_pct']/100)<1e-6,
         'Ancora energetica inconsistente')
    need(abs(e['last_soc_integrated_s']-soc_integrated_s)<1e-5 and
         e['covered_s']<=soc_integrated_s+1e-5,
         'Checkpoint SOE nao acompanha SOC (versao anterior ou falha)')
    remaining=e['anchor_wh']+e['wh_in']-e['wh_out']
    need(num(e.get('balance_wh')) and abs(e['balance_wh']-remaining)<1e-6,'Balanco Wh inconsistente')
    need(not e['model_valid'] or 0<=remaining<=ENERGY_WH,'SOE fora dos limites nominais')
    return e

def energy_seed(seed):
    if 'energy_provisional' in seed:
        return dict(validate_energy(seed['energy_provisional'],seed['integrated_s']))
    # No previous Wh in old checkpoint: take a nominal approximation once.
    # Do not pretend to reconstruct or measure the earlier charge energy.
    pct=seed['soc_pct']
    e=dict(schema=1,anchor_method=ANCHOR_METHOD,nominal_wh=ENERGY_WH,
           anchor_soc_pct=pct,anchor_wh=ENERGY_WH*pct/100,
           balance_wh=ENERGY_WH*pct/100,wh_out=0.,wh_in=0.,covered_s=0.,
           last_soc_integrated_s=seed['integrated_s'],model_valid=True,
           official_valid=False,continuity_confirmed=False,prior_wh_unknown=True)
    return validate_energy(e,seed['integrated_s'])

def make_estimator(seed,e):
    anchor=100*e['balance_wh']/ENERGY_WH if e['model_valid'] else None
    return ExperimentalSOE(seed['soc_pct'],anchor,window=WINDOW_S)

def energy_state(base,r,integrated_s):
    out=base['wh_out']+r['wh_out']; inc=base['wh_in']+r['wh_in']
    wh=base['anchor_wh']+inc-out
    # A bound violation stays invalid even if the nominal balance returns inside.
    valid=(base['model_valid'] and r['energy_remaining_test_wh'] is not None
           and 0<=wh<=ENERGY_WH)
    return validate_energy(dict(base,wh_out=out,wh_in=inc,balance_wh=wh,
                 covered_s=base['covered_s']+r['covered_s'],model_valid=valid,
                 last_soc_integrated_s=integrated_s),integrated_s)

def energy_live(state,r):
    valid=state['model_valid']
    wh=state['balance_wh'] if valid else None
    mode=r['power_mode']
    avg=r['power_filter_w']
    ready=r['filter_ready'] is True and num(avg) and avg>=.5
    return dict(schema=1,source='WH_PROVISIONAL',official_valid=False,
                continuity_confirmed=False,anchor_method=ANCHOR_METHOD,prior_wh_unknown=True,
                nominal_wh=ENERGY_WH,anchor_soc_pct=state['anchor_soc_pct'],
                anchor_wh=state['anchor_wh'],model_valid=valid,
                soe_est_pct=100*wh/ENERGY_WH if valid else None,remaining_wh=wh,
                wh_out=state['wh_out'],wh_in=state['wh_in'],covered_s=state['covered_s'],
                mode=mode,window_s=r['filter_covered_s'],window_ready=ready,
                mean_power_abs_w=avg,
                autonomy_min=60*wh/avg if valid and ready and mode=='DESCARGA' else None,
                charge_linear_min=60*(ENERGY_WH-wh)/avg if valid and ready and mode=='CARGA' else None)
