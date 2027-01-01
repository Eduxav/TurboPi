"""Automatic provisional anchor; no charger, motor or official SOC outputs."""
from collections import deque
import math
import statistics

from test_soc_ocv_live import ocv_pct, OCV

WINDOW_S = 10.0
MAX_GAP_MS = 500
MAX_ABS_CURRENT_A = .5
MAX_V_SPAN = .03
MAX_I_SPAN = .05
# Engineering assumption only; not the INA226 shunt and not measured pack resistance.
R_PACK_ASSUMED_OHM = .15
CV_CANDIDATE_V = 8.35
MIN_CHARGE_A = .05


class AutoAnchor:
    """Fresh, stable, contiguous samples only. I>0 means discharge."""
    def __init__(self):
        self.rows = deque()
        self.last = None
        self.elapsed = 0.

    def reset(self):
        self.rows.clear()
        self.last = None
        self.elapsed = 0.

    def observe(self, p, now):
        v, i = p['voltage'], p['current']
        if not (math.isfinite(v) and math.isfinite(i)
                and OCV[0][0] <= v <= OCV[-1][0]
                and abs(i) <= MAX_ABS_CURRENT_A):
            self.reset()
            return None
        key = (p['session_id'], p['energy_seq'], p['energy_ms'], now)
        if self.last is not None:
            sid, seq, ms, rx = self.last
            if key[:2] == (sid, seq):
                if now-rx > .5:
                    self.reset()
                return None
            ds = (key[1]-seq) & 0xffffffff
            dt = (key[2]-ms) & 0xffffffff
            if sid != key[0] or not (0 < ds <= 5 and 0 < dt <= MAX_GAP_MS
                                     and 0 <= now-rx <= .5):
                self.reset()
            else:
                self.elapsed += dt/1000
        self.last = key
        self.rows.append((self.elapsed, v, i, now))
        # Keep the latest full window, including the boundary sample.
        while len(self.rows)>2 and self.elapsed-self.rows[1][0] >= WINDOW_S:
            self.rows.popleft()
        if (self.elapsed-self.rows[0][0] < WINDOW_S-1e-8 or len(self.rows)<21
                or now-self.rows[0][3] < WINDOW_S-.5):
            return None
        vs = [r[1] for r in self.rows]
        currents = [r[2] for r in self.rows]
        if max(vs)-min(vs)>MAX_V_SPAN or max(currents)-min(currents)>MAX_I_SPAN:
            return None
        v, i = statistics.median(vs), statistics.median(currents)
        # Terminal voltage is lower during discharge: OCV ~= V + I*R.
        ocv = v+i*R_PACK_ASSUMED_OHM
        if not OCV[0][0] < ocv < OCV[-1][0]:
            return None
        mode = ('CV_CANDIDATE' if i < -MIN_CHARGE_A and v >= CV_CANDIDATE_V
                else 'CARGA' if i < -MIN_CHARGE_A
                else 'DESCARGA' if i > MIN_CHARGE_A else 'BAIXA_CORRENTE')
        return dict(soc_pct=ocv_pct(ocv), ocv_v=ocv, terminal_v=v,
                    current_a=i, r_assumed_ohm=R_PACK_ASSUMED_OHM,
                    mode=mode, confidence='BAIXA', cell_balance_verified=False,
                    cv_model_valid=False, window_s=self.elapsed-self.rows[0][0])
