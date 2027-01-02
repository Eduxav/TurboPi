"""Automatic provisional anchor; never controls charger, motors or official SOC."""
from collections import deque
import math
import statistics

from test_soc_ocv_live import ocv_pct, OCV

WINDOW_S = 10.0
MAX_GAP_MS = 500
MAX_ABS_CURRENT_A = .5
# Short-term excursions: provisional limits from bench observation, not protection limits.
MAX_V_SPAN = .30
MAX_I_SPAN = .45
# Central 80% of compensated OCV and current; gross excursions still bounded.
MAX_OCV_P10_P90_V = .09
MAX_I_P10_P90_A = .18
# Drift between three temporal median blocks, stricter than raw ripple limits.
MAX_OCV_MEDIAN_SPAN = .03
MAX_I_MEDIAN_SPAN = .05
R_PACK_ASSUMED_OHM = .15  # Assumption, not shunt or measured pack resistance.
CV_CANDIDATE_V = 8.35
MIN_CHARGE_A = .05


def span(values):
    return max(values)-min(values)


class AutoAnchor:
    """Fresh contiguous samples and stable temporal medians; I>0 discharge."""
    def __init__(self):
        self.rows = deque()
        self.last = None
        self.elapsed = 0.
        self.diagnostic = dict(reason='AGUARDANDO_AMOSTRA', window_s=0., samples=0)

    def reset(self, reason='AGUARDANDO_AMOSTRA'):
        self.rows.clear()
        self.last = None
        self.elapsed = 0.
        self.diagnostic = dict(reason=reason, window_s=0., samples=0)

    def observe(self, p, now):
        v, i = p['voltage'], p['current']
        if not (math.isfinite(v) and math.isfinite(i)
                and OCV[0][0] <= v <= OCV[-1][0]
                and abs(i) <= MAX_ABS_CURRENT_A):
            self.reset('TENSAO_OU_CORRENTE_FORA_MODELO')
            self.diagnostic.update(voltage_v=v if math.isfinite(v) else None,
                                   current_a=i if math.isfinite(i) else None)
            return None
        key = (p['session_id'], p['energy_seq'], p['energy_ms'], now)
        if self.last is not None:
            sid, seq, ms, rx = self.last
            if key[:2] == (sid, seq):
                if now-rx > .5:
                    self.reset('AMOSTRA_REPETIDA_500MS')
                return None
            ds = (key[1]-seq) & 0xffffffff
            dt = (key[2]-ms) & 0xffffffff
            if sid != key[0] or not (0 < ds <= 5 and 0 < dt <= MAX_GAP_MS
                                     and 0 <= now-rx <= .5):
                self.reset('LACUNA_OU_SESSAO')
            else:
                self.elapsed += dt/1000
        self.last = key
        self.rows.append((self.elapsed, v, i, now))
        while len(self.rows)>2 and self.elapsed-self.rows[1][0] >= WINDOW_S:
            self.rows.popleft()
        covered = self.elapsed-self.rows[0][0]
        vs = [r[1] for r in self.rows]
        currents = [r[2] for r in self.rows]
        d = self.diagnostic = dict(reason='JANELA_INCOMPLETA', window_s=covered,
            host_window_s=now-self.rows[0][3], samples=len(self.rows),
            voltage_v=v,current_a=i,voltage_span_v=span(vs),
            current_span_a=span(currents))
        if (covered < WINDOW_S-1e-8 or len(self.rows)<21
                or d['host_window_s'] < WINDOW_S-.5):
            return None
        compensated = [x+y*R_PACK_ASSUMED_OHM for _,x,y,_ in self.rows]
        oq = statistics.quantiles(compensated,n=10,method='inclusive')
        iq = statistics.quantiles(currents,n=10,method='inclusive')
        d.update(ocv_p10_v=oq[0],ocv_p90_v=oq[-1],
                 ocv_central_span_v=oq[-1]-oq[0],
                 current_p10_a=iq[0],current_p90_a=iq[-1],
                 current_central_span_a=iq[-1]-iq[0],
                 ocv_median_v=statistics.median(compensated),
                 current_mean_a=statistics.fmean(currents))
        # Each sample is compensated before taking the median (preserve V/I pairing).
        # Three time blocks distinguish drift from brief load ripple.
        blocks = [[], [], []]
        t0=self.rows[0][0]
        for t,x,y,_ in self.rows:
            j=min(2,int(3*(t-t0)/covered))
            blocks[j].append((x+y*R_PACK_ASSUMED_OHM,y))
        if any(len(b)<3 for b in blocks):
            d['reason']='BLOCOS_INCOMPLETOS'
            return None
        d['ocv_median_span_v']=span([statistics.median(x for x,_ in b) for b in blocks])
        d['current_median_span_a']=span([statistics.median(y for _,y in b) for b in blocks])
        # Compute quality metrics before rejecting a window so the log identifies
        # whether the problem is persistent noise, drift, or rare extreme samples.
        if d['voltage_span_v']>MAX_V_SPAN or d['current_span_a']>MAX_I_SPAN:
            d['reason']='EXCURSAO_BRUTA'
            return None
        if (d['ocv_central_span_v']>MAX_OCV_P10_P90_V
                or d['current_central_span_a']>MAX_I_P10_P90_A):
            d['reason']='DISPERSAO_CENTRAL'
            return None
        if (d['ocv_median_span_v']>MAX_OCV_MEDIAN_SPAN
                or d['current_median_span_a']>MAX_I_MEDIAN_SPAN):
            d['reason']='DERIVA_MEDIANA'
            return None
        # Do not blend a charge/discharge transition into an anchor.
        if min(currents)<-MIN_CHARGE_A and max(currents)>MIN_CHARGE_A:
            d['reason']='TRANSICAO_CARGA_DESCARGA'
            return None
        v, i = statistics.median(vs), statistics.median(currents)
        ocv = d['ocv_median_v']
        if not OCV[0][0] < ocv < OCV[-1][0]:
            d['reason']='OCV_FORA_MODELO'
            return None
        mode = ('CV_CANDIDATE' if i < -MIN_CHARGE_A and v >= CV_CANDIDATE_V
                else 'CARGA' if i < -MIN_CHARGE_A
                else 'DESCARGA' if i > MIN_CHARGE_A else 'BAIXA_CORRENTE')
        d['reason']='ANCORA_PRONTA'
        return dict(soc_pct=ocv_pct(ocv), ocv_v=ocv, terminal_v=v,
                    current_a=i,r_assumed_ohm=R_PACK_ASSUMED_OHM,
                    mode=mode,confidence='BAIXA',cell_balance_verified=False,
                    cv_model_valid=False,window_s=covered,
                    filter='P10_P90_MEDIANA_TEMPORAL_3_BLOCOS',quality=dict(d))
