"""Read-only presentation of experimental SOE/Wh with explicit nominal anchor."""
from collections import deque
import math
from .soc_live_view import soc_live_values

def number(x):
    return float(x) if type(x) in (int,float) and math.isfinite(x) else None

def energy_values(telem,connected,p):
    soc,_=soc_live_values(telem,connected,p)
    if soc is None:
        return {}
    d=p['soc_experimental']; e=d.get('energy_estimate')
    if (not isinstance(e,dict) or e.get('schema')!=1 or e.get('source')!='WH_PROVISIONAL'
        or e.get('official_valid') is not False or e.get('continuity_confirmed') is not False
        or e.get('anchor_method')!='SOC_RESUME_X_NOMINAL_ENERGY' or e.get('prior_wh_unknown') is not True
        or e.get('nominal_wh')!=22.2 or type(e.get('model_valid')) is not bool):
        return {}
    pct=number(e.get('anchor_soc_pct')); a=number(e.get('anchor_wh'))
    qout=number(e.get('wh_out')); qin=number(e.get('wh_in'))
    cov=number(e.get('covered_s')); window=number(e.get('window_s'))
    avg=number(e.get('mean_power_abs_w')); mode=e.get('mode')
    if (pct is None or not 0<=pct<=100 or a is None or abs(a-22.2*pct/100)>1e-6
        or any(x is None or x<0 for x in (qout,qin,cov,window)) or window>10.00001
        or mode not in ('DESCARGA','CARGA','REPOUSO','SEM_AMOSTRA')
        or type(e.get('window_ready')) is not bool):
        return {}
    out=dict(soc=soc,soe=None,wh=None,wh_out=qout,wh_in=qin,covered_s=cov,
             mode=mode,avg=avg,window=window,run_min=None,charge_min=None,
             anchor_soc=pct,session=d['session_id'],segments=d['segments'],seq=d['energy_seq'])
    if not e['model_valid']:
        return out
    w=number(e.get('remaining_wh')); soe=number(e.get('soe_est_pct'))
    if (w is None or not 0<=w<=22.2 or soe is None or not 0<=soe<=100
        or abs(w-(a+qin-qout))>1e-6 or abs(soe-100*w/22.2)>1e-5):
        return {}
    out.update(wh=w,soe=soe)
    if e['window_ready'] and avg is not None and avg>=.5 and 10-1e-5<=window<=10+1e-5:
        if mode=='DESCARGA':
            calc=60*w/avg; v=number(e.get('autonomy_min'))
            if v is not None and abs(v-calc)<1e-5: out['run_min']=v
        elif mode=='CARGA':
            calc=60*(22.2-w)/avg; v=number(e.get('charge_linear_min'))
            if v is not None and abs(v-calc)<1e-5: out['charge_min']=v
    return out

class LiveHistory:
    """Bounded 10-minute UI-only history, no joining across invalid samples."""
    def __init__(self):
        self.points=deque(maxlen=601)
        self.stream=None
        self.last_seq=None
        self.last_rx=None

    def clear(self):
        self.points.clear(); self.stream=self.last_seq=self.last_rx=None

    def add(self,data,now):
        if not data or data.get('soe') is None:
            self.clear(); return
        key=(data['session'],data['segments'])
        if key!=self.stream or (self.last_rx is not None and now-self.last_rx>2):
            self.clear(); self.stream=key
        if data['seq']!=self.last_seq:
            self.last_seq=data['seq']; self.last_rx=now
            if not self.points or now-self.points[-1][0]>=1:
                self.points.append((now,data['soc'],data['soe']))
        while self.points and now-self.points[0][0]>600: self.points.popleft()

    def draw(self,c,now):
        c.delete('all'); w=max(180,c.winfo_width()); h=max(120,c.winfo_height())
        c.create_text(8,8,anchor='nw',text='SOC / SOE provisórios • últimos 10 min (sessão do painel)',
                      font=('Segoe UI',9,'bold'),fill='#9eb1c8')
        c.create_text(w-10,8,anchor='ne',text='SOC   /   SOE',font=('Segoe UI',9,'bold'),fill='#ffbc68')
        if len(self.points)<2:
            c.create_text(w/2,h/2,text='Aguardando histórico contínuo',fill='#9eb1c8'); return
        vals=[v for _,a,b in self.points for v in (a,b)]
        lo=max(0,math.floor(min(vals)-.5)); hi=min(100,math.ceil(max(vals)+.5))
        if hi<=lo: hi=min(100,lo+1); lo=max(0,hi-1)
        y=lambda v:30+(h-52)*(hi-v)/(hi-lo)
        x=lambda t:46+(w-58)*max(0,min(1,(t-now+600)/600))
        for val in (lo,(lo+hi)/2,hi):
            c.create_line(46,y(val),w-12,y(val),fill='#30445c',dash=(2,4))
            c.create_text(6,y(val),text=f'{val:.1f}%',anchor='w',fill='#9eb1c8',font=('Segoe UI',8))
        for idx,color in ((1,'#52d6ce'),(2,'#ffbc68')):
            coords=[p for row in self.points for p in (x(row[0]),y(row[idx]))]
            c.create_line(*coords,fill=color,width=2)
        c.create_text(46,h-7,anchor='sw',text='-10 min',fill='#9eb1c8',font=('Segoe UI',8))
        c.create_text(w-12,h-7,anchor='se',text='agora',fill='#9eb1c8',font=('Segoe UI',8))
