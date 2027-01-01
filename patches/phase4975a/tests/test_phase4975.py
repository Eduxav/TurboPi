"""Offline migration, integration, restart, invalid data and view checks."""
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'Raspberry'))
sys.path.insert(0,str(ROOT/'Windows'))
from esp32_soc_state import StateStore,digest
from esp32_soc_live import LiveSOCMonitor
from esp32_energy_estimate import energy_seed
from test_soc_ocv_live import EXPECTED
import GUI
# In a source tree with existing GUI dependencies, supply that directory.
import os
if os.environ.get('TURBOPI_GUI_BASE'): GUI.__path__.append(os.environ['TURBOPI_GUI_BASE'])
from GUI.provisional_energy_view import energy_values,LiveHistory

def fixture():
    # Synthetic checkpoint with the shape of the phase 4.9.7.4b output.
    p=dict(schema='turbopi.soc.provisional.checkpoint.v2',configuration=list(EXPECTED),
           capacity_nominal_mah=3000.,official_valid=False,continuity_confirmed=False,
           ocv_initial_pct=83.5,soc_pct=83.5+(55.4-51.3)/30,q_out_mah=51.3,q_in_mah=55.4,
           integrated_s=1277.,segments=3,origin='OCV_4973_HISTORICO',origin_sha256='0'*64)
    return dict(payload=p,sha256=digest(p))

def sample(seq=1,ms=100,session=7,current=1.,voltage=7.4):
    rs=round((current-.000675)*.00635/.0000025); i=rs*.0000025/.00635+.000675
    rb=round((voltage+.365)/.00125); v=rb*.00125-.365
    p=dict(session_id=session,energy_seq=seq,energy_ms=ms,ms=(ms+10)&0xffffffff,
           raw_bus=rb,raw_shunt=rs,voltage=v,current=i,power=v*i,
           r_shunt_ohm=.00635,current_offset_a=.000675,voltage_offset_v=-.365,current_direction=1,
           bus_lsb_v=.00125,shunt_lsb_mv=.0025,ina_manufacturer_id=0x5449,ina_die_id=0x2260,
           ina_configuration=0x4127,ina_ok=True,ina_raw_valid=True,ina_identified=True,
           ina_configuration_valid=True,voltage_valid=True,current_valid=True,power_valid=True,
           shunt_saturated=False,shunt_near_limit=False)
    return dict(connected=True,energy_fresh=True,energy_age_s=.02,session_id=session,
                stop_requested=True,energy=p)

def live(m,s):
    p=dict(fresh=True,bridge_stop=True,saturated=False,session_id=s['session_id'],
           energy_seq=s['energy']['energy_seq'],soc_experimental=m.telemetry(s))
    return energy_values({'bench_motor_lock':True},True,p)

class Tests(unittest.TestCase):
    def setUp(self):
        d=tempfile.TemporaryDirectory();self.addCleanup(d.cleanup)
        self.path=Path(d.name)/'state.json'
        self.path.write_text(json.dumps(fixture()))

    def monitor(self):
        store=StateStore(self.path);store.acquire();self.addCleanup(store.close)
        anchor=dict(seed=store.load(),store=store,origin='CHECKPOINT',manual_delay=None)
        m=LiveSOCMonitor(None);m.configure(anchor,time.monotonic())
        return m

    def record(self,m,s):
        m._process(s,time.monotonic())

    def run_samples(self,m,current,count,first=1,session=7):
        for n in range(first,first+count):
            s=sample(n,n*100,session,current)
            self.record(m,s)
        return s

    def test_migration_once_and_discharge(self):
        m=self.monitor();s=sample()
        self.record(m,s);a=live(m,s)
        self.assertAlmostEqual(a['wh'],fixture()['payload']['soc_pct']*.222)
        self.assertIsNone(a['run_min'])
        s=self.run_samples(m,1,601,1)
        b=live(m,s)
        self.assertAlmostEqual(b['wh'],a['wh']-7.4/60,places=3)
        self.assertIsNotNone(b['run_min']);self.assertIsNone(b['charge_min'])
        self.assertAlmostEqual(b['run_min'],b['wh']*60/b['avg'])
        q=b['wh_out'];self.record(m,s);self.assertEqual(live(m,s)['wh_out'],q)
        m.stop()

    def test_charge_mode_and_restart(self):
        m=self.monitor();s=self.run_samples(m,1,121)
        old=live(m,s);self.assertIsNotNone(old['run_min'])
        s=sample(122,12200,current=-.4);self.record(m,s)
        v=live(m,s);self.assertIsNone(v['run_min']);self.assertIsNone(v['charge_min'])
        s=self.run_samples(m,-.4,121,123)
        a=live(m,s);self.assertIsNotNone(a['charge_min']);self.assertIsNone(a['run_min'])
        self.assertGreater(a['wh_in'],0);self.assertGreater(a['wh'],v['wh'])
        m.stop();n=self.monitor();x=sample(1,100,session=9,current=-.4);self.record(n,x)
        b=live(n,x)
        self.assertAlmostEqual(a['wh'],b['wh']);self.assertAlmostEqual(a['wh_in'],b['wh_in'])
        self.assertIsNone(b['charge_min']);n.stop()

    def test_wh_diverges_from_soc_at_non_nominal_voltage(self):
        m=self.monitor()
        for n in range(601):
            s=sample(n+1,100+n*100,voltage=7.9,current=1.0);self.record(m,s)
        b=live(m,s)
        self.assertAlmostEqual(b['wh_out'],7.9/60,places=3)
        self.assertGreater(abs(b['soc']-b['soe']),.02);m.stop()

    def test_invalid_stream_never_adds_interval(self):
        m=self.monitor();s=self.run_samples(m,1,20)
        a=live(m,s);m._process(sample(21,5000),time.monotonic())
        self.assertEqual(m.status,'INVALIDADO');self.assertFalse(live(m,s))
        self.assertAlmostEqual(m.anchor['store'].load()['energy_provisional']['wh_out'],a['wh_out'])
        m.stop()

    def test_out_of_model_sticky(self):
        # Simulate an independently exhausted Wh model while nominal SOC still >0%.
        d=fixture()['payload'];e=energy_seed(d)
        e.update(wh_out=e['anchor_wh']-.00001,balance_wh=.00001)
        d['energy_provisional']=e
        self.path.write_text(json.dumps(dict(payload=d,sha256=digest(d))))
        m=self.monitor();s=self.run_samples(m,1,2)
        a=live(m,s);self.assertIsNone(a['wh']);self.assertIsNotNone(a['soc'])
        m.stop();n=self.monitor();s=self.run_samples(n,-.5,121,session=9)
        a=live(n,s);self.assertIsNone(a['wh']);self.assertIsNone(a['charge_min']);n.stop()

    def test_rollback_extension_mismatch(self):
        d=fixture()['payload'];e=energy_seed(d);d['energy_provisional']=e;d['integrated_s']+=10
        self.path.write_text(json.dumps(dict(payload=d,sha256=digest(d))))
        with self.assertRaisesRegex(ValueError,'nao acompanha'):StateStore(self.path).load()

    def test_display_rejects_wrong_mode_and_math(self):
        m=self.monitor();s=self.run_samples(m,1,121)
        d=m.telemetry(s);p=dict(fresh=True,bridge_stop=True,saturated=False,session_id=7,
                               energy_seq=s['energy']['energy_seq'],soc_experimental=d)
        t={'bench_motor_lock':True}
        self.assertTrue(energy_values(t,True,p));self.assertFalse(energy_values(t,False,p))
        self.assertFalse(energy_values({},True,p))
        for edits in ({'remaining_wh':99},{'official_valid':True},{'soe_est_pct':-1}):
            pp=dict(p,soc_experimental=dict(d,energy_estimate=dict(d['energy_estimate'],**edits)))
            self.assertFalse(energy_values(t,True,pp))
        m.stop()

    def test_history_segments(self):
        h=LiveHistory()
        row=dict(soc=83.,soe=82.,session=1,segments=4,seq=1)
        h.add(row,1.);h.add(dict(row,seq=2),2.1)
        self.assertEqual(len(h.points),2)
        h.add(dict(row,seq=3,segments=5),3.2);self.assertEqual(len(h.points),1)
        h.add({},4.);self.assertEqual(len(h.points),0)

if __name__=='__main__': unittest.main()
