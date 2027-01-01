"""Provisional SOC seed / crash-safe checkpoint. Never an official battery state."""
import datetime
import hashlib
import hmac
import json
import math
import os
from pathlib import Path
import tempfile

from test_soc_ocv_live import EXPECTED, make_anchor
from test_soc_experimental import CAPACITY_MAH
from esp32_energy_estimate import validate_energy

SCHEMA = 'turbopi.soc.provisional.checkpoint.v2'
LIMIT = 256 * 1024
SAVE_INTERVAL_S = 10.0

def need(ok, message):
    if not ok:
        raise ValueError(message)

def number(x):
    return type(x) in (int, float) and math.isfinite(x)

def same(a, b):
    return number(a) and number(b) and abs(a-b) <= 1e-5

def config_ok(value):
    return isinstance(value, list) and len(value) == len(EXPECTED) and all(
        number(a) and abs(a-b) <= 5e-7 for a,b in zip(value,EXPECTED))

def unique(pairs):
    d = {}
    for k, v in pairs:
        need(k not in d, 'Chave JSON duplicada')
        d[k] = v
    return d

def read_json(path):
    with Path(path).open('rb') as f:
        raw = f.read(LIMIT+1)
    need(len(raw) <= LIMIT, 'JSON grande demais')
    value = json.loads(raw, object_pairs_hook=unique,
                       parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))
    need(isinstance(value,dict), 'JSON nao e objeto')
    return value, hashlib.sha256(raw).hexdigest()

def digest(d):
    return hashlib.sha256(json.dumps(d, sort_keys=True, separators=(',',':'),
                                     ensure_ascii=False, allow_nan=False).encode()).hexdigest()

def validate_totals(d):
    need(config_ok(d.get('configuration')), 'Configuracao diferente da fase 4.9.7.2')
    need(d.get('official_valid') is False and d.get('continuity_confirmed') is False,
         'Somente estimativa com continuidade nao confirmada')
    need(same(d.get('capacity_nominal_mah'), CAPACITY_MAH), 'Capacidade diferente')
    for k in ('ocv_initial_pct','soc_pct','q_out_mah','q_in_mah','integrated_s'):
        need(number(d.get(k)) and d[k]>=0, 'Valor invalido: '+k)
    need(0<=d['soc_pct']<=100 and 0<=d['ocv_initial_pct']<=100, 'SOC fora do modelo')
    need(same(d['soc_pct'], d['ocv_initial_pct']+(d['q_in_mah']-d['q_out_mah'])*100/CAPACITY_MAH),
         'SOC e balanco de carga inconsistentes')
    need(type(d.get('segments')) is int and d['segments']>=1,'Segmentos invalidos')
    need(isinstance(d.get('origin'),str) and len(d['origin'])<=128,'Origem invalida')
    need(isinstance(d.get('origin_sha256'),str) and len(d['origin_sha256'])==64 and
         all(c in '0123456789abcdef' for c in d['origin_sha256']),'Hash de origem invalido')
    if 'history_observed' in d:
        h=d['history_observed']
        need(isinstance(h,dict) and h.get('incomplete') is True and
             all(number(h.get(k)) and h[k]>=0 for k in
                 ('q_out_mah','q_in_mah','integrated_s','wh_out','wh_in')),
             'Historico observado invalido')
        a=d.get('auto_anchor')
        need(isinstance(a,dict) and a.get('confidence')=='BAIXA' and
             a.get('cv_model_valid') is False and
             a.get('cell_balance_verified') is False and
             same(a.get('soc_pct'),d['ocv_initial_pct']),
             'Ancora automatica invalida')
    if 'energy_provisional' in d:
        validate_energy(d['energy_provisional'],d['integrated_s'])
    return d

def import_history(path):
    d, fingerprint = read_json(path)
    need(d.get('schema')=='turbopi.soc.ocv.experimental.v1','JSON nao e da fase 4.9.7.3')
    need(d.get('status')=='JANELA_CONCLUIDA' and d.get('error') is None and
         d.get('post_anchor_gap') is False and d.get('historical_only') is True and
         d.get('live_soc_valid') is False and d.get('official_soc_valid') is False and
         d.get('stop_final') is True,'Teste anterior nao concluiu com integridade')
    need(config_ok(d.get('configuration_expected')), 'Configuracao historica diferente')
    a=d.get('anchor')
    need(isinstance(a,dict) and a.get('official_valid') is False and
         a.get('unobserved_startup') is True and same(a.get('capacity_nominal_mah'), CAPACITY_MAH),
         'Ancora historica invalida')
    expected=make_anchor(a['cell1_v'],a['cell2_v'],a['manual_rest_min'],
                         a['manual_delay_before_live_s'],a.get('pack_measured_v'))
    need(same(a.get('soc_ocv_estimate_pct'),expected['soc_ocv_estimate_pct']),
         'OCV historica inconsistente')
    need(number(d.get('integrated_s')) and d['integrated_s']>0,'Janela sem integracao')
    counts=d.get('counts')
    need(isinstance(counts,dict) and type(counts.get('validas')) is int and counts['validas']>=2 and
         counts.get('observadas')==counts['validas'] and
         counts.get('intervalos_integrados')==counts['validas']-1,'Contadores historicos inconsistentes')
    return validate_totals(dict(schema=SCHEMA,configuration=list(EXPECTED),
         capacity_nominal_mah=CAPACITY_MAH,official_valid=False,continuity_confirmed=False,
         ocv_initial_pct=expected['soc_ocv_estimate_pct'],soc_pct=d['soc_est_historical_pct'],
         q_out_mah=d['q_out_mah'],q_in_mah=d['q_in_mah'],integrated_s=d['integrated_s'],
         segments=1,origin='OCV_4973_HISTORICO',origin_sha256=fingerprint))

def new_manual(anchor):
    return validate_totals(dict(schema=SCHEMA,configuration=list(EXPECTED),
         capacity_nominal_mah=CAPACITY_MAH,official_valid=False,continuity_confirmed=False,
         ocv_initial_pct=anchor['soc_ocv_estimate_pct'],soc_pct=anchor['soc_ocv_estimate_pct'],
         q_out_mah=0.,q_in_mah=0.,integrated_s=0.,segments=1,
         origin='OCV_MANUAL',origin_sha256=digest(anchor)))

def new_auto(anchor, previous=None, archive_sha=None):
    """New local balance: previous totals are historical, not this SOC anchor."""
    old = previous or {}
    h = old.get('history_observed', {})
    e = old.get('energy_provisional', {})
    history = {k: h.get(k, 0.)+old.get(k, 0.)
               for k in ('q_out_mah','q_in_mah','integrated_s')}
    for k in ('wh_out','wh_in'):
        history[k] = h.get(k,0.)+e.get(k,0.)
    # Old Wh before the original SOE anchor and offline throughput stay unknown.
    history['incomplete'] = True
    return validate_totals(dict(schema=SCHEMA, configuration=list(EXPECTED),
        capacity_nominal_mah=CAPACITY_MAH, official_valid=False, continuity_confirmed=False,
        ocv_initial_pct=anchor['soc_pct'], soc_pct=anchor['soc_pct'],
        q_out_mah=0., q_in_mah=0., integrated_s=0.,
        segments=old.get('segments',0)+1, origin='OCV_AUTO_COMPENSADA',
        origin_sha256=digest(anchor), auto_anchor=anchor,
        history_observed=history, previous_checkpoint_sha256=archive_sha))


class StateStore:
    """Only one opt-in SOC server may own the same checkpoint (Linux flock)."""
    def __init__(self,path):
        self.path=Path(path).resolve()
        self.lock_file=None

    def acquire(self):
        import fcntl
        f=open(self.path.with_name(self.path.name+'.lock'),'a+b')
        try:
            fcntl.flock(f.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:
            f.close()
            raise ValueError('Checkpoint ocupado por outro servidor')
        self.lock_file=f

    def close(self):
        if self.lock_file is not None:
            self.lock_file.close()
            self.lock_file=None

    def load(self):
        outer,_=read_json(self.path)
        need(set(outer)=={'payload','sha256'} and isinstance(outer['payload'],dict) and
             isinstance(outer['sha256'],str),'Envelope invalido')
        p=outer['payload']
        need(hmac.compare_digest(outer['sha256'],digest(p)),'Checksum invalido')
        need(p.get('schema')==SCHEMA,'Versao de checkpoint incompativel')
        return validate_totals(p)

    def archive(self, previous):
        """Preserve actual bytes, no overwrite, before replacing the checkpoint."""
        need(self.lock_file is not None,'Checkpoint sem lock')
        raw=self.path.read_bytes()
        checked=self.load()
        need(checked==previous,'Checkpoint alterado durante recuperacao')
        fingerprint=hashlib.sha256(raw).hexdigest()
        archive=self.path.with_name(self.path.name+'.history.'+fingerprint+'.json')
        try:
            os.link(self.path,archive)
        except FileExistsError:
            need(archive.read_bytes()==raw,'Arquivo historico divergente')
        fd=os.open(self.path.parent,os.O_RDONLY)
        try: os.fsync(fd)
        finally: os.close(fd)
        return fingerprint

    def save(self,p):
        need(self.lock_file is not None,'Checkpoint sem lock')
        validate_totals(p)
        d=dict(p,saved_utc_informational=datetime.datetime.now(datetime.timezone.utc).isoformat())
        tmp=None
        try:
            with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=self.path.parent,
                                               prefix=self.path.name+'.',suffix='.tmp',delete=False) as f:
                tmp=Path(f.name)
                json.dump({'payload':d,'sha256':digest(d)},f,indent=2,allow_nan=False)
                f.write('\n')
                f.flush(); os.fsync(f.fileno())
            os.replace(tmp,self.path)
            fd=os.open(self.path.parent,os.O_RDONLY)
            try: os.fsync(fd)
            finally: os.close(fd)
        finally:
            if tmp is not None and tmp.exists():
                tmp.unlink()
