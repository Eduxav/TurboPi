"""Install only on the known 4.9.7.5 bench base; no runtime state modifications."""
import argparse
import hashlib
import os
from pathlib import Path
import shutil
import tempfile

ROOT=Path(__file__).resolve().parent
OLD={
    'esp32_soc_live.py': 'fcb2d1ed83bbd40ecebc3cc2697368a67d117c2790d121de59f209a1b0a44220',
    'esp32_soc_state.py': 'e9867415d9ea4a8e1059f5ad6065797536177935aa7fa5dbcef0d05aabbeba24',
    'soc_live_view.py': 'a5e4b021c086ebd1ff5244030e717678553e3145278a664f25536ba237d6091e',
}
CHECKS=('FASE4974B_SOC_PERSIST','"bench_motor_lock": True',
        'self.soc_live.telemetry(energy_snap)','self.soc_live.start()',
        'self.soc_live.stop()','core.soc_live.configure(soc_anchor, soc_anchor_time)',
        'prepare_live_anchor()')

def need(ok,msg):
    if not ok: raise ValueError(msg)

def read(p):return p.read_text(encoding='utf-8-sig')
def digest_text(s):return hashlib.sha256(s.encode()).hexdigest()

def build(root,kind):
    changes=[]
    if kind=='raspberry':
        server=read(root/'robot_server.py')
        need(all(k in server for k in CHECKS),'Servidor 4.9.7.4b de bancada nao identificado')
        # Refuse unknown versions rather than installing against stale GitHub files.
        for name in ('test_soc_experimental.py','test_soc_ocv_live.py','test_ina226_calibration.py',
                     'esp32_energy_estimate.py','test_soe_autonomy.py','esp32_energy_telemetry.py'):
            need(read(root/name)==read(ROOT/'Raspberry'/name),'Dependencia diferente: '+name)
        pairs=[(root/n,read(ROOT/'Raspberry'/n)) for n in
               ('esp32_soc_auto.py','esp32_soc_state.py','esp32_soc_live.py')]
    else:
        d=root/'GUI'
        need(read(d/'provisional_energy_view.py')==read(ROOT/'Windows/GUI/provisional_energy_view.py'),
             'Painel SOE 4.9.7.5 diferente')
        dashboard=d/'modern_dashboard.py'
        before=read(dashboard)
        need('FASE4975_SOE_PROVISORIO' in before,'Dashboard 4.9.7.5 nao identificado')
        old='Sem estimativa energética válida. Inicie o Raspberry atualizado com --soc-resume.'
        new='Sem estimativa energética válida. Aguardando OCV automática no Raspberry.'
        need(before.count(old)==1 or before.count(new)==1,'Mensagem de estado do dashboard diferente')
        pairs=[(d/'soc_live_view.py',read(ROOT/'Windows/GUI/soc_live_view.py')),
               (dashboard,before.replace(old,new,1))]
    for dest,new in pairs:
        before=read(dest) if dest.exists() else None
        if before==new:continue
        if dest.name not in ('esp32_soc_auto.py','modern_dashboard.py'):
            need(before is not None and digest_text(before)==OLD[dest.name],
                 'Modulo diferente da base esperada: '+str(dest))
        elif dest.name=='esp32_soc_auto.py':
            need(before is None,'Modulo automatico local diferente')
        compile(new,str(dest),'exec')
        need(not dest.with_name(dest.name+'.pre4975a.bak').exists(),'Backup existente: '+str(dest))
        changes.append((dest,new))
    return changes

def install(changes,check):
    for p,_ in changes:print('CHECK OK:',p)
    if not changes:print('JA ATUALIZADO')
    if check:return
    done=[]
    try:
        for p,new in changes:
            backup=p.with_name(p.name+'.pre4975a.bak')
            existed=p.exists()
            if existed:shutil.copy2(p,backup)
            tmp=None
            try:
                with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=p.parent,delete=False) as f:
                    tmp=Path(f.name);f.write(new)
                if existed:shutil.copymode(p,tmp)
                os.replace(tmp,p);done.append((p,backup if existed else None))
            finally:
                if tmp is not None and tmp.exists():tmp.unlink()
            print('PATCH OK:',p)
    except Exception:
        for p,b in reversed(done):
            if b:shutil.copy2(b,p)
            else:p.unlink(missing_ok=True)
        raise

def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument('--raspberry',type=Path);g.add_argument('--windows',type=Path)
    p.add_argument('--check',action='store_true')
    a=p.parse_args()
    try:install(build(a.raspberry or a.windows,'raspberry' if a.raspberry else 'windows'),a.check)
    except (OSError,ValueError,SyntaxError) as e:p.exit(1,'NAO APLICADO: '+str(e)+'\n')

if __name__=='__main__':main()
