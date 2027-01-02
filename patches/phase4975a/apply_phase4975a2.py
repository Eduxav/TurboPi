"""Incremental update for installed 4.9.7.5a1; no state or firmware writes."""
import argparse
import os
from pathlib import Path
import shutil
import tempfile
from apply_phase4975a import ROOT, CHECKS, need, read, digest_text

OLD = {
    'esp32_soc_auto.py': 'ca6cf132bab1dc4e07d27ec9be6f183f00bab0563f25aaa64826a8bbb3441ac3',
}
SUFFIX='.pre4975a2.bak'

def build(root):
    need(all(k in read(root/'robot_server.py') for k in CHECKS),
         'Servidor de bancada nao identificado')
    for name in ('esp32_soc_live.py','esp32_soc_state.py','test_soc_experimental.py','test_soc_ocv_live.py',
                 'test_ina226_calibration.py','esp32_energy_estimate.py',
                 'test_soe_autonomy.py','esp32_energy_telemetry.py'):
        need(read(root/name)==read(ROOT/'Raspberry'/name),'Dependencia diferente: '+name)
    changes=[]
    for name,h in OLD.items():
        dest=root/name; old=read(dest); new=read(ROOT/'Raspberry'/name)
        if old==new: continue
        need(digest_text(old)==h,'Modulo diferente da fase 4975a1: '+name)
        need(not dest.with_name(name+SUFFIX).exists(),'Backup ja existe: '+name)
        compile(new,str(dest),'exec')
        changes.append((dest,new))
    return changes

def install(changes,check):
    for p,_ in changes:print('CHECK OK:',p)
    if not changes:print('JA ATUALIZADO')
    if check:return
    done=[]
    try:
        for p,new in changes:
            backup=p.with_name(p.name+SUFFIX)
            shutil.copy2(p,backup)
            tmp=None
            try:
                with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=p.parent,delete=False) as f:
                    tmp=Path(f.name);f.write(new)
                shutil.copymode(p,tmp);os.replace(tmp,p);done.append((p,backup))
            finally:
                if tmp is not None and tmp.exists():tmp.unlink()
            print('PATCH OK:',p)
    except Exception:
        for p,b in reversed(done):shutil.copy2(b,p)
        raise

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--raspberry',required=True,type=Path)
    p.add_argument('--check',action='store_true')
    a=p.parse_args()
    try:install(build(a.raspberry),a.check)
    except (OSError,ValueError,SyntaxError) as exc:
        p.exit(1,'NAO APLICADO: '+str(exc)+'\n')

if __name__=='__main__':main()
