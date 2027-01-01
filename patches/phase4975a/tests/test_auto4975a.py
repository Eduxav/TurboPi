import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

from test_phase4975 import fixture, sample, live
from esp32_soc_live import prepare_live_anchor, LiveSOCMonitor
from esp32_soc_state import StateStore, digest
from esp32_soc_auto import AutoAnchor
from esp32_energy_estimate import energy_seed


class AutoTests(unittest.TestCase):
    def setUp(self):
        t=tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.path=Path(t.name)/'state.json'

    def old(self):
        p=fixture()['payload']
        p['energy_provisional']=energy_seed(p)
        self.path.write_text(json.dumps(dict(payload=p,sha256=digest(p))))
        return self.path.read_bytes()

    def monitor(self):
        with patch.object(sys,'argv',['robot_server.py','--soc-state',str(self.path)]):
            a,t=prepare_live_anchor()
        m=LiveSOCMonitor(None);m.configure(a,t)
        self.addCleanup(m.stop)
        return m

    def feed(self,m,i=-.12,v=8.06,start=1,n=101,sid=7,base=None):
        base=time.monotonic()-10 if base is None else base
        for k in range(start,start+n):
            s=sample(k,k*100,session=sid,current=i,voltage=v)
            m._process(s,base+(k-start)*.1)
        return s

    def test_boot_without_saved_soc(self):
        m=self.monitor()
        self.assertEqual(m.status,'AGUARDANDO_OCV_AUTO')
        s=self.feed(m)
        self.assertEqual(m.status,'ESTIMATIVA_ATIVA')
        d=m.telemetry(s)
        self.assertTrue(d['live'])
        self.assertFalse(d['official_valid'])
        self.assertFalse(d['continuity_confirmed'])
        self.assertAlmostEqual(d['soc_est_pct'],87.1,places=1)
        self.assertEqual(d['auto_anchor']['mode'],'CARGA')
        self.assertFalse(d['auto_anchor']['cv_model_valid'])
        self.assertEqual(m.last_good['q_in_mah'],0.)
        self.assertIsNotNone(live(m,s)['wh'])

    def test_boot_reanchors_and_archives_exact_history(self):
        raw=self.old();m=self.monitor()
        self.assertEqual(self.path.read_bytes(),raw)
        s=self.feed(m)
        d=StateStore(self.path).load()
        self.assertNotAlmostEqual(d['soc_pct'],fixture()['payload']['soc_pct'])
        archives=list(self.path.parent.glob('*.history.*.json'))
        self.assertEqual(len(archives),1)
        self.assertEqual(archives[0].read_bytes(),raw)
        self.assertEqual(d['history_observed']['q_in_mah'],55.4)
        self.assertEqual(d['history_observed']['q_out_mah'],51.3)
        self.assertEqual(d['segments'],4)
        self.assertTrue(d['history_observed']['incomplete'])
        self.assertEqual(d['energy_provisional']['wh_in'],0)
        self.assertAlmostEqual(live(m,s)['wh'],d['soc_pct']*.222)

    def test_second_boot_preserves_all_observed_totals(self):
        self.old();m=self.monitor()
        base=time.monotonic()-12
        self.feed(m,n=121,base=base)
        m.stop();d=StateStore(self.path).load()
        n=self.monitor();self.feed(n,i=.1,v=7.8,sid=9)
        e=StateStore(self.path).load()
        self.assertAlmostEqual(e['history_observed']['q_in_mah'],55.4+d['q_in_mah'])
        self.assertAlmostEqual(e['history_observed']['wh_in'],d['energy_provisional']['wh_in'])
        self.assertEqual(len(list(self.path.parent.glob('*.history.*.json'))),2)

    def test_bad_checkpoint_is_not_overwritten(self):
        self.path.write_text('invalid checkpoint')
        m=self.monitor();self.feed(m)
        self.assertEqual(m.status,'INVALIDADO')
        self.assertEqual(self.path.read_text(),'invalid checkpoint')

    def test_stop_gate_and_raw_configuration(self):
        raw=self.old();m=self.monitor()
        for k in range(120):
            s=sample(k+1,(k+1)*100,current=-.12,voltage=8.06)
            s['stop_requested']=False
            m._process(s,k*.1)
        self.assertIsNone(m.est)
        for k in range(120):
            s=sample(k+1,(k+1)*100,current=-.12,voltage=8.06)
            s['energy']['voltage_offset_v']=0.
            m._process(s,k*.1)
        self.assertIsNone(m.est)
        self.assertEqual(self.path.read_bytes(),raw)

    def test_high_current_waits(self):
        m=self.monitor();self.feed(m,i=-1.)
        self.assertIsNone(m.est);self.assertFalse(self.path.exists())

    def test_gap_and_session_reset_before_anchor(self):
        m=self.monitor()
        self.feed(m,n=61,base=1)
        self.feed(m,n=61,sid=9,base=7)
        self.assertIsNone(m.est)
        self.feed(m,start=62,n=61,sid=9,base=13.1)
        self.assertIsNotNone(m.est)

    def test_duplicates_never_anchor(self):
        m=self.monitor()
        s=sample(1,100,current=-.12,voltage=8.06)
        for k in range(500):m._process(s,k*.1)
        self.assertIsNone(m.est)

    def test_unstable_voltage_waits(self):
        m=self.monitor()
        for k in range(121):
            s=sample(k+1,(k+1)*100,current=-.12,voltage=8.06 if k%2 else 8.25)
            m._process(s,k*.1)
        self.assertIsNone(m.est)

    def test_replay_observed_ripple(self):
        m=self.monitor()
        data=[(8.0212,.0861),(7.9625,.1148),(7.9488,.0794),(7.9462,.1625)]
        # Repeated excerpt is a synthetic stationary pattern, not a full real recording.
        base=time.monotonic()-10
        for k in range(101):
            v,i=data[k%len(data)]
            s=sample(k+1,(k+1)*100,current=i,voltage=v)
            m._process(s,base+k*.1)
        self.assertEqual(m.status,'ESTIMATIVA_ATIVA')
        self.assertTrue(83<m.last_good['soc_pct']<87)
        self.assertFalse(m.telemetry(s)['official_valid'])

    def test_stationary_noise_with_rare_outliers(self):
        m=self.monitor()
        # Synthetic pattern, not reconstruction of 194 physical samples.
        data=[(7.825,.136),(7.8937,.0931),(7.92,.18),(7.9387,.1418),
              (7.966,.10),(7.95,.20),(7.88,.2237),(7.938,.17),
              (7.93,.14),(7.96,.13),(7.95,.13),(7.947,.17),
              (7.966,.115),(7.927,.20),(7.914,.23),(7.953,.115),
              (7.92,.3349),(8.0062,.067),(7.95,.0385),(7.96,.16)]
        base=time.monotonic()-10
        for k in range(101):
            v,i=data[k%len(data)]
            s=sample(k+1,(k+1)*100,current=i,voltage=v)
            m._process(s,base+k*.1)
        self.assertEqual(m.status,'ESTIMATIVA_ATIVA')
        a=m.last_good['auto_anchor']
        self.assertGreater(a['quality']['voltage_span_v'],.15)
        self.assertGreater(a['quality']['current_span_a'],.20)
        self.assertLess(a['quality']['ocv_central_span_v'],.09)
        self.assertLess(a['quality']['current_central_span_a'],.18)
        self.assertTrue(80<a['soc_pct']<86)
        self.assertFalse(m.telemetry(s)['official_valid'])

    def test_gross_single_excursion_rejected(self):
        m=self.monitor()
        for k in range(101):
            m._process(sample(k+1,(k+1)*100,current=.1,voltage=7.5 if k==50 else 7.95),k*.1)
        self.assertIsNone(m.est)
        self.assertEqual(m.auto.diagnostic['reason'],'EXCURSAO_BRUTA')
        self.assertIn('ocv_central_span_v',m.auto.diagnostic)

    def test_central_dispersion_rejected(self):
        m=self.monitor()
        for k in range(101):
            m._process(sample(k+1,(k+1)*100,current=.1,voltage=7.86 if k%2 else 8.02),k*.1)
        self.assertIsNone(m.est)
        self.assertEqual(m.auto.diagnostic['reason'],'DISPERSAO_CENTRAL')

    def test_slow_drift_rejected(self):
        m=self.monitor()
        for k in range(121):
            m._process(sample(k+1,(k+1)*100,current=.1,voltage=7.90+k*.0009),k*.1)
        self.assertIsNone(m.est)
        self.assertEqual(m.auto.diagnostic['reason'],'DERIVA_MEDIANA')

    def test_charge_discharge_transition_rejected(self):
        m=self.monitor()
        for k in range(121):
            m._process(sample(k+1,(k+1)*100,current=.075 if k%2 else -.075,voltage=8),k*.1)
        self.assertIsNone(m.est)
        self.assertEqual(m.auto.diagnostic['reason'],'TRANSICAO_CARGA_DESCARGA')

    def test_packet_reason_visible_and_cleared(self):
        m=self.monitor()
        s=sample();s['stop_requested']=False
        m._process(s,time.monotonic())
        self.assertIn('PACOTE_INVALIDO',m.telemetry(s)['reason'])
        self.assertEqual(m.telemetry(s)['auto_diagnostic']['samples'],0)
        s=self.feed(m)
        self.assertIsNone(m.telemetry(s)['reason'])
        self.assertTrue(m.telemetry(s)['live'])

    def test_fast_replay_not_live_window(self):
        m=self.monitor()
        for k in range(121):
            s=sample(k+1,(k+1)*100,current=-.12,voltage=8.06)
            m._process(s,k*.001)
        self.assertIsNone(m.est)

    def test_cv_candidate_no_false_full(self):
        m=self.monitor();s=self.feed(m,i=-.2,v=8.38)
        self.assertEqual(m.last_good['auto_anchor']['mode'],'CV_CANDIDATE')
        self.assertLess(m.last_good['soc_pct'],100)
        self.assertFalse(m.last_good['auto_anchor']['cv_model_valid'])
        self.assertFalse(m.telemetry(s)['official_valid'])

    def test_discharge_compensation(self):
        m=self.monitor();self.feed(m,i=.2,v=7.8)
        self.assertAlmostEqual(m.last_good['auto_anchor']['ocv_v'],7.83,places=3)
        self.assertAlmostEqual(m.last_good['soc_pct'],76.5,places=1)

    def test_active_gap_stays_fail_closed(self):
        m=self.monitor();s=self.feed(m)
        raw=self.path.read_bytes()
        m._process(sample(102,15000,current=-.12,voltage=8.06),time.monotonic())
        self.assertEqual(m.status,'INVALIDADO')
        self.assertFalse(m.telemetry(s)['live'])
        self.assertAlmostEqual(StateStore(self.path).load()['soc_pct'],m.last_good['soc_pct'])
        self.assertTrue(raw)

    def test_no_archive_no_overwrite_if_lock_busy(self):
        raw=self.old();store=StateStore(self.path);store.acquire()
        self.addCleanup(store.close)
        m=self.monitor();self.feed(m)
        self.assertEqual(m.status,'INVALIDADO')
        self.assertEqual(self.path.read_bytes(),raw)

if __name__=='__main__':unittest.main()
