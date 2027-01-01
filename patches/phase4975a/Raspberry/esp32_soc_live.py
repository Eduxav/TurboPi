"""Read-only provisional SOC with explicit recovery, on existing ESP32 bridge."""
import argparse
import json
import math
from pathlib import Path
import sys
import threading
import time

from test_soc_experimental import CAPACITY_MAH
from esp32_energy_estimate import energy_seed, make_estimator, energy_state, energy_live
from test_soc_ocv_live import prompt_anchor, MAX_DELAY_S, EXPECTED
from test_ina226_calibration import decode
from esp32_soc_state import StateStore, import_history, new_manual, new_auto, SAVE_INTERVAL_S, need
from esp32_soc_auto import AutoAnchor

def prepare_live_anchor():
    parser=argparse.ArgumentParser(add_help=False)
    g=parser.add_mutually_exclusive_group()
    g.add_argument('--soc-restore',metavar='JSON_4973')
    g.add_argument('--soc-resume',action='store_true')
    g.add_argument('--soc-ocv',action='store_true')
    parser.add_argument('--soc-state',type=Path,default=Path(__file__).resolve().with_name('soc4974_estado.json'))
    args,_=parser.parse_known_args()
    automatic=not (args.soc_restore or args.soc_resume or args.soc_ocv)
    store=StateStore(args.soc_state)
    try:
        store.acquire()
        if automatic:
            previous=store.load() if store.path.exists() else None
            return dict(seed=None,store=store,origin='OCV_AUTO_COMPENSADA',
                        manual_delay=None,automatic=True,previous=previous),time.monotonic()
        if args.soc_resume:
            seed=store.load()
            origin='CHECKPOINT'
            delay=None
        else:
            need(not store.path.exists(),'Checkpoint ja existe; use --soc-resume. Para outra bateria arquive o estado antigo.')
            if args.soc_restore:
                need(Path(args.soc_restore).resolve()!=store.path,'Origem e destino iguais')
                seed=import_history(args.soc_restore)
                origin='HISTORICO_4973'
                delay=None
            else:
                anchor=prompt_anchor()
                seed=new_manual(anchor)
                origin='OCV_MANUAL'
                delay=anchor['manual_delay_before_live_s']
        print(f'[SOC] Referencia provisoria: {seed["soc_pct"]:.2f}% ({origin}) | continuidade NAO confirmada.')
        print('[SOC] Mesma bateria 2S pressuposta; consumo fora da janela nao contabilizado.',flush=True)
        return dict(seed=seed,store=store,origin=origin,manual_delay=delay),time.monotonic()
    except (ValueError,OSError,KeyError,TypeError,EOFError,KeyboardInterrupt) as exc:
        store.close()
        if automatic:
            # Bad/locked checkpoints must not be overwritten or stop the robot.
            return dict(seed=None,store=store,origin='OCV_AUTO_COMPENSADA',
                        automatic=True,error=str(exc)),time.monotonic()
        raise SystemExit('SOC NAO INICIALIZADO: '+str(exc)) from exc

def checked_packet(snap):
    row,cfg=decode(snap)
    need(all(math.isclose(x,y,rel_tol=0,abs_tol=5e-7) for x,y in zip(cfg[:4],EXPECTED)),
         'Configuracao diferente da fase 4.9.7.2')
    # Positive and negative power allowed (measurement only). Charger or motor control unchanged.
    need(abs(row['voltage']*row['current']-row['power'])<=.02,'Potencia inconsistente')
    return snap['energy']

class LiveSOCMonitor:
    def __init__(self,bridge):
        self.bridge=bridge
        self.lock=threading.RLock()
        self.quit=threading.Event()
        self.thread=None
        self.anchor=None
        self.anchor_time=None
        self.est=None
        self.status='SEM_ANCORA'
        self.reason=None
        self.last_rx=None
        self.last_save=None
        self.last_good=None
        self.save_error=False
        self.energy_base=None
        self.auto=None
        self.last_auto_log=None

    def configure(self,anchor,anchor_time):
        need(self.anchor is None and self.thread is None,'Monitor ja configurado')
        self.anchor=anchor
        self.anchor_time=anchor_time
        if anchor is not None and anchor.get('automatic'):
            if anchor.get('error'):
                self.status='INVALIDADO'
                self.reason=anchor['error']
                return
            self.auto=AutoAnchor()
            self.status='AGUARDANDO_OCV_AUTO'
            return
        if anchor is not None:
            self.energy_base=energy_seed(anchor['seed'])
            self.est=make_estimator(anchor['seed'],self.energy_base)
            print(f'[SOE] Base nominal: {self.energy_base["balance_wh"]:.3f} Wh | Wh anterior nao reconstruido.',flush=True)
            self.status='AGUARDANDO_TELEMETRIA'

    def start(self):
        if self.est is None and self.auto is None: return
        need(self.thread is None,'Monitor ja iniciado')
        self.thread=threading.Thread(target=self._run,name='SOCExperimentalMonitor',daemon=True)
        self.thread.start()

    def _state(self,r):
        base=self.anchor['seed']
        state=dict(base,soc_pct=r['soc_test_pct'],
                    q_out_mah=base['q_out_mah']+r['q_out_mah'],
                    q_in_mah=base['q_in_mah']+r['q_in_mah'],
                    integrated_s=base['integrated_s']+r['covered_s'],
                    segments=base['segments']+(0 if self.anchor.get('automatic') else 1), last_session_id=self.est.session,
                    last_energy_seq=self.est.last_seq,
                    last_status='ESTIMATIVA_HISTORICA_NAO_CERTIFICADA')
        state['energy_provisional']=energy_state(self.energy_base,r,state['integrated_s'])
        return state

    def _save(self,now):
        if self.last_good is None or self.save_error: return
        try:
            self.anchor['store'].save(self.last_good)
            self.last_save=now
        except (OSError,ValueError,TypeError) as exc:
            self.save_error=True
            raise RuntimeError('Falha persistencia: '+str(exc)) from exc

    def _fail(self,reason):
        with self.lock:
            if self.quit.is_set(): return
            self.status='INVALIDADO'
            self.reason=str(reason)
            self.quit.set()
            if self.est is not None: self.est.invalidate('MONITOR_INVALIDADO')
            # Retain only the last valid observed sample, never the invalid interval.
            try: self._save(time.monotonic())
            except RuntimeError as exc: self.reason += ' | '+str(exc)
            print('[SOC] Estimativa indisponivel:',self.reason,flush=True)

    def _auto_report(self,now):
        d=self.auto.diagnostic
        self.reason=d['reason']
        if self.last_auto_log is None or now-self.last_auto_log>=5.0:
            self.last_auto_log=now
            print('[SOC_AUTO] '+json.dumps(d,ensure_ascii=False,allow_nan=False),flush=True)

    def _process(self,snap,now):
        with self.lock:
            if self.quit.is_set(): return
            if self.est is None and self.auto is not None:
                try:
                    p=checked_packet(snap)
                except (ValueError,RuntimeError,KeyError,TypeError,ArithmeticError) as exc:
                    self.auto.reset('PACOTE_INVALIDO: '+str(exc))
                    self._auto_report(now)
                    return
                a=self.auto.observe(p,now)
                self._auto_report(now)
                if a is None: return
                try:
                    old=self.anchor['previous']
                    fingerprint=self.anchor['store'].archive(old) if old is not None else None
                    seed=new_auto(a,old,fingerprint)
                    self.anchor['seed']=seed
                    self.energy_base=energy_seed(seed)
                    self.est=make_estimator(seed,self.energy_base)
                except (ValueError,OSError,KeyError,TypeError,ArithmeticError) as exc:
                    self._fail(exc)
                    return
            if self.est is None: return
            if self.last_rx is None:
                delay=self.anchor['manual_delay']
                if delay is not None and now-self.anchor_time+delay>MAX_DELAY_S:
                    self._fail('Medicao OCV antiga / tempo de boot excedido'); return
                if not snap.get('connected') or not snap.get('energy_fresh') or not snap.get('energy'):
                    return
            elif now-self.last_rx>.5:
                self._fail('Sem amostra nova por mais de 500 ms'); return
            try:
                p=checked_packet(snap)
                if p['session_id']==self.est.session and p['energy_seq']==self.est.last_seq:
                    return
                changed=self.est.observation(p)
                need(changed and self.est.anchor_active and not self.est.coverage_incomplete,
                     'Ancora perdida por falha, lacuna, sessao ou SOC fora de 0..100')
                first=self.last_rx is None
                self.last_rx=now
                self.status='ESTIMATIVA_ATIVA'
                self.reason=None
                r=self.est.result()
                self.last_good=self._state(r)
                if self.last_save is None or now-self.last_save>=SAVE_INTERVAL_S:
                    self._save(now)
                if first:
                    print(f'[SOC] ESTIMATIVA ATIVA: {r["soc_test_pct"]:.2f}% | checkpoint: {self.anchor["store"].path}',flush=True)
            except (ValueError, RuntimeError, KeyError, TypeError, ArithmeticError) as exc:
                self._fail(exc)

    def _run(self):
        started=time.monotonic()
        try:
            while not self.quit.is_set():
                now=time.monotonic()
                if self.auto is None and self.last_rx is None and now-started>8:
                    self._fail('Sem telemetria inicial valida em 8 s'); break
                self._process(self.bridge.snapshot(),now)
                self.quit.wait(.025)
        except Exception as exc:
            self._fail(exc)

    def stop(self):
        self.quit.set()
        if self.thread is not None:
            self.thread.join(2)
            if self.thread.is_alive():
                # Do not release ownership during a still-running writer.
                print('[SOC] Monitor ainda encerrando; checkpoint anterior preservado.',flush=True)
                return
        with self.lock:
            if self.status=='ENCERRADO': return
            if self.est is not None:
                try:
                    self._save(time.monotonic())
                    if self.last_good is not None and not self.save_error:
                        print(f'[SOC] Checkpoint final: {self.last_good["soc_pct"]:.2f}% (historico)',flush=True)
                except RuntimeError as exc:
                    print('[SOC]',exc,flush=True)
                finally:
                    self.est.invalidate('MONITOR_ENCERRADO')
                    self.anchor['store'].close()
            elif self.anchor is not None:
                self.anchor['store'].close()
            self.status='ENCERRADO'

    def telemetry(self,snap):
        with self.lock:
            out=dict(schema=2,source='OCV_CC_PROVISIONAL',official_valid=False,
                     continuity_confirmed=False,soc_est_pct=None,live=False,
                     status=self.status,reason=self.reason,session_id=None,energy_seq=None,
                     initial_gap_unmeasured=True,capacity_nominal_mah=CAPACITY_MAH,
                     origin=None,ocv_initial_pct=None,resumed_from_pct=None,
                     q_out_mah=None,q_in_mah=None,segments=None,energy_estimate=None)
            if self.auto is not None:
                out['auto_diagnostic']=dict(self.auto.diagnostic)
            if self.est is None or self.status!='ESTIMATIVA_ATIVA' or self.quit.is_set():
                return out
            try:
                p=checked_packet(snap)
                age=time.monotonic()-self.last_rx
                delta=(p['energy_seq']-self.est.last_seq)&0xffffffff
                need(p['session_id']==self.est.session and 0<=delta<=3 and 0<=age<=.5,
                     'Amostras fora de sincronia')
            except (ValueError,RuntimeError,KeyError,TypeError,ArithmeticError):
                out.update(status='SEM_AMOSTRA_FRESCA')
                return out
            d=self.last_good
            if d is None or not math.isfinite(d['soc_pct']) or not 0<=d['soc_pct']<=100:
                out.update(status='INVALIDADO')
                return out
            out.update(soc_est_pct=d['soc_pct'],live=True,session_id=self.est.session,
                       energy_seq=self.est.last_seq,origin=self.anchor['origin'],
                       ocv_initial_pct=d['ocv_initial_pct'],resumed_from_pct=self.anchor['seed']['soc_pct'],
                       q_out_mah=d['q_out_mah'],q_in_mah=d['q_in_mah'],segments=d['segments'],
                       energy_estimate=energy_live(d['energy_provisional'],self.est.result()),
                       auto_anchor=d.get('auto_anchor'),history_observed=d.get('history_observed'))
            return out
