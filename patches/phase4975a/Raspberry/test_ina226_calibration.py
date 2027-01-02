#!/usr/bin/env python3
"""TurboPi 4.9.7.1 — acquisition and offline calibration proposal (not certification)."""
import argparse
import datetime
import json
import math
import statistics
import time
from collections import Counter
from pathlib import Path

SCHEMA = "turbopi.ina226.calibration.v1"
CF = ("r_shunt_ohm", "current_offset_a", "voltage_offset_v", "current_direction",
      "bus_lsb_v", "shunt_lsb_mv", "ina_manufacturer_id", "ina_die_id", "ina_configuration")
FLAGS = ("ina_ok", "ina_raw_valid", "ina_identified", "ina_configuration_valid",
         "voltage_valid", "current_valid", "power_valid")

def finite(x):
    return type(x) in (int, float) and math.isfinite(x)

def require(test, message):
    if not test:
        raise ValueError(message)

def ms_delta(a, b):
    return (a-b) & 0xffffffff

def decode(s):
    require(s.get("connected") is True and s.get("energy_fresh") is True, "sem telemetria fresca")
    require(s.get("stop_requested") is True, "STOP da bancada não confirmado")
    e = s.get("energy") or {}
    require(all(e.get(k) is True for k in FLAGS), "INA226 inválido")
    require(e.get("shunt_saturated") is False and e.get("shunt_near_limit") is False, "shunt no limite")
    require(all(finite(e.get(k)) for k in CF), "configuração incompleta")
    c = tuple(e[k] for k in CF)
    r, io, vo, direction, bl, sl, man, die, cfg = c
    require(r > 0 and direction in (-1, 1) and abs(bl-.00125)<1e-8 and abs(sl-.0025)<1e-8, "conversão inesperada")
    require(man == 0x5449 and die == 0x2260 and cfg == 0x4127, "identificação/configuração inesperada")
    require(all(type(e.get(k)) is int and 0 <= e[k] <= 0xffffffff for k in ("session_id","energy_seq","energy_ms","ms")), "sequência inválida")
    require(e["session_id"] == s.get("session_id"), "sessão inconsistente")
    age = s.get("energy_age_s")
    dt = ms_delta(e["ms"],e["energy_ms"])
    require(finite(age) and age >= 0 and dt <= 500 and age + dt/1000 <= .5, "idade da amostra excedida")
    rb, rs = e.get("raw_bus"), e.get("raw_shunt")
    require(type(rb) is int and 0<=rb<=65535 and type(rs) is int and -32768<=rs<=32767, "registradores inválidos")
    shv = rs*sl/1000
    vraw = rb*bl
    require(all(finite(e.get(k)) for k in ("voltage","current","power")), "leitura não finita")
    # Guard against protocol/units drift; leave small room for the transmitted rounding.
    require(abs(e["voltage"]-(vraw+vo))<=.002 and abs(e["current"]-(direction*shv/r+io))<=.005, "conversão do firmware inconsistente")
    return dict(session=e["session_id"], seq=e["energy_seq"], ms=e["energy_ms"],
                bus=rb, shunt=rs, voltage=e["voltage"], current=e["current"], power=e["power"],
                v_raw=vraw, shunt_v=shv), c

def verify_stream(rows, c, seconds):
    require(len(rows)>=max(25, int(seconds*7)), "amostras insuficientes")
    require(all(r["session"]==rows[0]["session"] for r in rows), "ESP32 reiniciou")
    require(all(0<ms_delta(b["seq"],a["seq"])<=5 and 0<ms_delta(b["ms"],a["ms"])<=500
                for a,b in zip(rows,rows[1:])), "duplicata ou lacuna excessiva")
    covered = ms_delta(rows[-1]["ms"],rows[0]["ms"])/1000
    require(covered>=seconds*.90 and covered<=seconds*1.10, "janela de aquisição incompleta")
    skipped = sum(ms_delta(b["seq"],a["seq"])-1 for a,b in zip(rows,rows[1:]))
    require(skipped/(len(rows)+skipped)<=.08,"muitas amostras não observadas")
    require(len(c)==len(CF),"configuração inválida")
    return covered, skipped

def summarise(rows, k):
    a=[r[k] for r in rows]
    return dict(mean=statistics.fmean(a), min=min(a), max=max(a), stdev=statistics.pstdev(a))

def read_ref(kind):
    unit="A" if kind=="current" else "V"
    print(f"Informe a média, mínimo e máximo OBSERVADOS no instrumento de referência em {unit}.")
    print("Exemplo de formato: 1.15 1.10 1.25 (use sinal negativo na carga).")
    print("Se não observou durante a mesma janela, pressione ENTER: coleta fica sem referência.")
    line=input("Referência (média mín máx): ").strip()
    if not line: return None
    values=[float(x.replace(",", ".")) for x in line.split()]
    require(len(values)==3 and all(finite(v) for v in values),"informe exatamente três números")
    mean, lo, hi=values
    require(lo<=mean<=hi,"mínimo <= média <= máximo")
    if kind=="voltage": require(0<lo<=hi<=10,"referência V fora do pack 2S")
    return dict(mean=mean,min=lo,max=hi)

def save_new(path,d):
    with Path(path).open("x",encoding="utf-8") as f:
        json.dump(d,f,allow_nan=False,indent=2)
        f.write("\n")

def capture(args):
    from esp32_bridge import ESP32Bridge
    from esp32_config import PORT
    require(not Path(args.out).exists(),"arquivo já existe; escolha outro nome")
    require(15<=args.seconds<=120,"janela entre 15 e 120 s")
    b=ESP32Bridge()
    rows=[]; config=None; last=None; rejected=Counter()
    start=None; print_at=0.; ended=False
    print("Somente telemetria. Não enviar ACK/rearme e não mudar a conexão durante a coleta.")
    print("Observe o instrumento de referência na mesma janela. Aguardando INA226...")
    try:
        b.start()
        boot=time.monotonic()
        while True:
            now=time.monotonic()
            if start is not None and now-start>=args.seconds:
                ended=True; break
            if start is None and now-boot>8:
                raise ValueError(f"INA226 não disponível em 8 s: {dict(rejected)}")
            s=b.snapshot()
            try: row,c=decode(s)
            except ValueError as ex:
                rejected[str(ex)]+=1
                if start is not None and (s.get("stop_requested") is not True or
                                       s.get("connected") is not True or s.get("energy_fresh") is not True):
                    raise ValueError("conexão/STOP perdido durante coleta") from ex
                time.sleep(.02); continue
            key=(row["session"],row["seq"])
            if key==last: time.sleep(.02); continue
            if start is None: start=now; config=c; print_at=now
            require(c==config and (not rows or row["session"]==rows[0]["session"]),"sessão/configuração mudou")
            last=key; rows.append(row)
            if now>=print_at:
                print(f"{now-start:5.1f}s V={row['voltage']:.4f} V  I={row['current']:+.4f} A  shunt={row['shunt_v']*1000:+.4f} mV  STOP=True",flush=True)
                print_at=now+1
            time.sleep(.02)
    finally:
        b.stop()
    require(ended,"coleta interrompida")
    covered, skipped=verify_stream(rows,config,args.seconds)
    require(not rejected.get("STOP da bancada não confirmado",0),"STOP inválido")
    print("\n=== RESUMO DE AQUISIÇÃO ===")
    print(f"Amostras: {len(rows)} | janela: {covered:.3f}s | omitidas: {skipped}")
    print("Config:",dict(zip(CF,config)))
    for k in ("v_raw","voltage","shunt_v","current","power"):
        z=summarise(rows,k)
        print(f"{k:<10} média={z['mean']:+.7f} min={z['min']:+.7f} max={z['max']:+.7f} desvio={z['stdev']:.7f}")
    ref=read_ref(args.capture)
    data=dict(schema=SCHEMA,label=args.name,kind=args.capture,seconds=args.seconds,
              recorded_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
              config=dict(zip(CF,config)),reference=ref,rows=rows,covered_s=covered,skipped=skipped)
    save_new(args.out,data)
    print("Salvo:",args.out)
    print("Calibração oficial INALTERADA; nenhum SOC oficial foi liberado.")
    if ref is None: print("ATENÇÃO: sem referência; este registro não entra no ajuste.")

def point_from(d):
    require(d.get("schema")==SCHEMA and d.get("kind") in ("current","voltage"),"arquivo incompatível")
    ref=d.get("reference")
    require(isinstance(ref,dict) and all(finite(ref.get(k)) for k in ("mean","min","max")) and ref["min"]<=ref["mean"]<=ref["max"],"referência manual ausente/inválida")
    rows=d["rows"]; cfg=tuple(d["config"][k] for k in CF)
    require(all(finite(v) for v in cfg),"configuração não finita")
    require(all(all(finite(row.get(k)) for k in ("v_raw","shunt_v","voltage","current","power")) for row in rows),"dados não finitos")
    for row in rows:
        require(type(row.get("bus")) is int and type(row.get("shunt")) is int and 0<=row["bus"]<=65535 and -32768<=row["shunt"]<=32767,"ADC inválido")
        require(abs(row["v_raw"]-row["bus"]*cfg[4])<1e-8 and abs(row["shunt_v"]-row["shunt"]*cfg[5]/1000)<1e-8,"ADC inconsistente")
    verify_stream(rows,cfg,d["seconds"])
    kind=d["kind"]; y=ref["mean"]
    x=summarise(rows,"shunt_v" if kind=="current" else "v_raw")
    # Screening targets for a stable bench run, not metrological acceptance.
    refspan=ref["max"]-ref["min"]
    rawspan=(x["max"]-x["min"])/cfg[0] if kind=="current" else x["max"]-x["min"]
    threshold=max(.06,.15*abs(y)) if kind=="current" else .10
    require(refspan<=threshold and rawspan<=2*threshold,f"{d['label']}: sinal variável (referência span={refspan:.4f}; INA span={rawspan:.4f}); repita em condição estável")
    return dict(label=d["label"],kind=kind,x=x["mean"],y=y,refspan=refspan,config=cfg)

def fit_points(points):
    c=[p for p in points if p["kind"]=="current"]; v=[p for p in points if p["kind"]=="voltage"]
    require(len(c)>=3,"precisa de 3 pontos de corrente (carga negativa, duas descargas positivas distintas)")
    require(len(v)>=2,"precisa de 2 pontos de tensão")
    cfg=points[0]["config"]
    require(all(p["config"]==cfg for p in points),"não misture configurações; repita se mudar o firmware")
    require(min(p["y"] for p in c)<-.10 and len([p for p in c if p["y"]>.10])>=2,"inclua carga e descarga")
    pos=[p["y"] for p in c if p["y"]>.10]
    require(max(pos)-min(pos)>=.20 and max(p["y"] for p in c)-min(p["y"] for p in c)>=.60,"span de corrente pequeno")
    xx=statistics.fmean(p["x"] for p in c); yy=statistics.fmean(p["y"] for p in c)
    var=sum((p["x"]-xx)**2 for p in c)
    require(var>1e-10,"span ADC insuficiente")
    slope=sum((p["x"]-xx)*(p["y"]-yy) for p in c)/var
    require(slope*cfg[3]>0,"direção de corrente incompatível; confira pontas e convenção")
    r=1/abs(slope); offset=yy-slope*xx
    require(.5*cfg[0]<=r<=2*cfg[0] and abs(offset)<=.15,"ajuste muito distante da configuração física; revisar conexão e instrumento")
    require(max(p["x"] for p in v)-min(p["x"] for p in v)>=.10,"span de tensão pequeno; colete outro ponto em tensão distinta")
    dv=[p["y"]-p["x"] for p in v]
    vo=statistics.fmean(dv)
    require(abs(vo)<=.10 and max(dv)-min(dv)<=.04,"erro de tensão elevado/variável: não compensar queda de cabo/BMS/terra como offset")
    residuals=[dict(label=p["label"],kind=p["kind"],reference=p["y"],
                    fitted=(slope*p["x"]+offset if p["kind"]=="current" else p["x"]+vo),
                    residual=(slope*p["x"]+offset if p["kind"]=="current" else p["x"]+vo)-p["y"]) for p in points]
    for e in residuals:
        limit=max(.03,.03*abs(e["reference"])) if e["kind"]=="current" else .025
        require(abs(e["residual"])<=limit,f"resíduo excessivo: {e['label']}")
    return dict(status="CANDIDATO_NAO_CERTIFICADO",R_SHUNT=r,CURRENT_OFFSET_A=offset,
                VOLTAGE_OFFSET_V=vo,CURRENT_DIRECTION=cfg[3],
                SHUNT_CALIBRATED=False,OCV_CALIBRATED=False,residuals=residuals)

def fit(args):
    files=[Path(s).resolve() for s in args.fit]
    require(len(files)==len(set(files)),"arquivos duplicados")
    pts=[]
    for p in files:
        require(p.stat().st_size<=4*1024*1024,"arquivo demasiado grande")
        d=json.loads(p.read_text(encoding="utf-8"))
        pts.append(point_from(d))
    require(len(set(p["label"] for p in pts))==len(pts),"nomes de pontos duplicados")
    result=fit_points(pts)
    print(json.dumps(result,indent=2,ensure_ascii=False,allow_nan=False))
    if args.out: save_new(args.out,result)
    print("Proposta somente. Validar em pontos independentes e revisar erro do instrumento/terra antes de editar firmware.")

def selftest():
    cfg=(.005,.000675,0,1,.00125,.0025,0x5449,0x2260,0x4127)
    points=[dict(label=str(i),kind="current",x=(i-.008)*.0057,y=i,config=cfg) for i in [-.6,.25,1.2]]
    points+= [dict(label=str(v),kind="voltage",x=v-.012,y=v,config=cfg) for v in [7.3,8.1]]
    a=fit_points(points)
    assert abs(a["R_SHUNT"]-.0057)<1e-10 and abs(a["CURRENT_OFFSET_A"]-.008)<1e-10 and abs(a["VOLTAGE_OFFSET_V"]-.012)<1e-10
    assert a["SHUNT_CALIBRATED"] is False
    s=dict(connected=True,energy_fresh=True,energy_age_s=.01,session_id=3,stop_requested=True)
    e=dict(zip(CF,cfg)); e.update(dict.fromkeys(FLAGS,True)); e.update(session_id=3,energy_seq=9,energy_ms=1000,ms=1010,raw_bus=6000,raw_shunt=2000,shunt_saturated=False,shunt_near_limit=False,voltage=7.5,current=1.000675,power=7.505)
    s["energy"]=e
    row,c=decode(s); assert abs(row["shunt_v"]-.005)<1e-10 and c==cfg
    for change in ({"stop_requested":False},{"connected":False},{"energy_age_s":.8}):
        try: decode(dict(s,**change))
        except ValueError: pass
        else: raise AssertionError(change)
    for bad in (points[:2],points[:3]+[dict(points[3],y=7.7),points[4]], [dict(p,x=-p["x"]) if p["kind"]=="current" else p for p in points]):
        try: fit_points(bad)
        except ValueError: pass
        else: raise AssertionError("ajuste inválido aceito")
    print("SELF TEST 4.9.7.1 OK: ADC, ajuste R/offset, direção, STOP, dados antigos, erro de tensão, pontos insuficientes.")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group(required=True)
    g.add_argument("--self-test",action="store_true")
    g.add_argument("--capture",choices=("current","voltage"))
    g.add_argument("--fit",nargs="+")
    p.add_argument("--seconds",type=float,default=30)
    p.add_argument("--name",default="ponto")
    p.add_argument("--out")
    a=p.parse_args()
    try:
        if a.self_test: selftest()
        elif a.capture:
            require(a.out,"--out obrigatório para captura")
            capture(a)
        else: fit(a)
    except (ValueError,KeyError,TypeError,OSError,RuntimeError,KeyboardInterrupt) as e:
        p.exit(1,f"COLETA/AJUSTE NÃO VALIDADO: {e}\n")

if __name__=="__main__": main()
