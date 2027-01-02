"""Show only currently integrated provisional SOC; never certify or control."""
import math

def number(x):
    if type(x) in (int,float) and math.isfinite(x):
        return float(x)
    return None

def soc_live_values(telem,connected,p):
    if not connected or not p or p.get('fresh') is not True:
        return None,'Sem telemetria recente.'
    d=p.get('soc_experimental')
    if (not isinstance(d,dict) or d.get('schema')!=2 or d.get('source')!='OCV_CC_PROVISIONAL'
        or d.get('official_valid') is not False or d.get('continuity_confirmed') is not False):
        return None,'Aguardando servidor Fase 4.9.7.4b.'
    if d.get('live') is not True or d.get('status')!='ESTIMATIVA_ATIVA':
        labels={'SEM_ANCORA':'Aguardando estimador SOC.',
                'AGUARDANDO_OCV_AUTO':'Aguardando janela estável de tensão/corrente para OCV automática.',
                'AGUARDANDO_TELEMETRIA':'Aguardando dados do INA.',
                'INVALIDADO':'Estimativa interrompida; confira o log do Raspberry.',
                'ENCERRADO':'Monitor encerrado.',
                'SEM_AMOSTRA_FRESCA':'Aguardando amostra recente.'}
        return None,labels.get(d.get('status'),'Estimativa indisponível.')
    if (telem.get('bench_motor_lock') is not True or p.get('bridge_stop') is not True or
        p.get('saturated') is not False or type(p.get('session_id')) is not int or
        type(d.get('session_id')) is not int or d['session_id']!=p['session_id'] or
        type(p.get('energy_seq')) is not int or type(d.get('energy_seq')) is not int or
        not 0<=((p['energy_seq']-d['energy_seq'])&0xffffffff)<=3):
        return None,'Amostras fora de sincronia / bancada não confirmada.'
    v=number(d.get('soc_est_pct')); init=number(d.get('ocv_initial_pct'))
    start=number(d.get('resumed_from_pct'))
    qout=number(d.get('q_out_mah')); qin=number(d.get('q_in_mah'))
    if (any(x is None or not 0<=x<=100 for x in (v,init,start)) or qout is None or qout<0 or
        qin is None or qin<0 or d.get('initial_gap_unmeasured') is not True or
        d.get('capacity_nominal_mah')!=3000.0 or type(d.get('segments')) is not int or
        d['segments']<1 or abs(v-(init+(qin-qout)*100/3000))>1e-5):
        return None,'Estimativa inválida.'
    labels={'HISTORICO_4973':'Histórico importado','CHECKPOINT':'Checkpoint recuperado','OCV_MANUAL':'OCV manual','OCV_AUTO_COMPENSADA':'OCV automática (confiança baixa)'}
    if d.get('origin') not in labels: return None,'Origem da estimativa desconhecida.'
    return v,(f'{labels[d["origin"]]}: {start:.2f}%  |  Descarga acumulada {qout:.1f} mAh  |  '
              f'Carga acumulada {qin:.1f} mAh\n'
              + ('Contadores desde a nova âncora; histórico anterior preservado. ' if d.get('auto_anchor') else '')
              + 'Capacidade nominal 3000 mAh; continuidade não confirmada. '
              'Consumo entre execuções não contabilizado.')
