
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import time, os, glob

class PiCpuMonitor:
    """
    Leitor leve de uso de CPU, carga (loadavg) e temperatura do Raspberry Pi.
    - total_percent(interval): mede uso total (duas leituras de /proc/stat)
    - per_core_percent(interval): uso por núcleo
    - loadavg_percent(): load de 1min relativo ao nº de CPUs
    - temp_c(): temperatura da CPU em °C
    - sample_total()/sample_per_core(): versões NÃO-bloqueantes (sem sleep) usando baseline interno
    """

    def __init__(self):
        self._last_total = None            # (total_jiffies, idle_jiffies)
        self._last_cores = None            # [(total, idle), ...]
        self._last_ts = None

    # ---------------- low-level ----------------
    @staticmethod
    def _read_proc_stat_lines():
        with open("/proc/stat", "r") as f:
            return [ln.strip().split() for ln in f if ln.startswith("cpu")]

    @staticmethod
    def _cpu_times(line_tokens):
        # tokens: ["cpu", user,nice,system,idle,iowait,irq,softirq,steal,guest,guest_nice]
        vals = list(map(int, line_tokens[1:]))
        while len(vals) < 8:
            vals.append(0)
        user,nice,system,idle,iowait,irq,softirq,steal = vals[:8]
        idle_all = idle + iowait
        non_idle = user + nice + system + irq + softirq + steal
        total = idle_all + non_idle
        return total, idle_all

    # ---------------- medidas com espera (simples) ----------------
    def total_percent(self, interval: float = 0.25) -> float:
        """Mede uso total de CPU (%) após 'interval' segundos."""
        a = self._read_proc_stat_lines()[0]
        t1, i1 = self._cpu_times(a)
        time.sleep(max(0.0, float(interval)))
        b = self._read_proc_stat_lines()[0]
        t2, i2 = self._cpu_times(b)
        dt, di = (t2 - t1), (i2 - i1)
        return 0.0 if dt <= 0 else (100.0 * (dt - di) / dt)

    def per_core_percent(self, interval: float = 0.25):
        """Lista com uso por núcleo (%) após 'interval' segundos."""
        a = self._read_proc_stat_lines()[1:]  # cpu0, cpu1, ...
        t1 = [self._cpu_times(ln) for ln in a]
        time.sleep(max(0.0, float(interval)))
        b = self._read_proc_stat_lines()[1:]
        out = []
        for (tot1, idle1), ln2 in zip(t1, b):
            tot2, idle2 = self._cpu_times(ln2)
            dt, di = (tot2 - tot1), (idle2 - idle1)
            out.append(0.0 if dt <= 0 else (100.0 * (dt - di) / dt))
        return out

    # ---------------- medidas sem espera (usam baseline interno) ----------------
    def sample_total(self):
        """
        Amostra NÃO-bloqueante do uso total de CPU (%).
        - Na 1ª chamada, retorna None (precisa de baseline).
        - A partir da 2ª, retorna o % entre as duas últimas leituras.
        """
        lines = self._read_proc_stat_lines()
        tot, idle = self._cpu_times(lines[0])
        prev = self._last_total
        self._last_total = (tot, idle)
        self._last_ts = time.time()
        if prev is None:
            return None
        dt = tot - prev[0]
        di = idle - prev[1]
        return 0.0 if dt <= 0 else (100.0 * (dt - di) / dt)

    def sample_per_core(self):
        """
        Amostra NÃO-bloqueante do uso por núcleo (%).
        - Na 1ª chamada, retorna None.
        """
        lines = self._read_proc_stat_lines()[1:]
        cur = [self._cpu_times(ln) for ln in lines]
        prev = self._last_cores
        self._last_cores = cur
        self._last_ts = time.time()
        if prev is None:
            return None
        out = []
        for (t2, i2), (t1, i1) in zip(cur, prev):
            dt, di = (t2 - t1), (i2 - i1)
            out.append(0.0 if dt <= 0 else (100.0 * (dt - di) / dt))
        return out

    # ---------------- métricas auxiliares ----------------
    @staticmethod
    def loadavg_percent():
        """Aproximação: load de 1min relativo ao nº de CPUs (100% ~ saturado)."""
        with open("/proc/loadavg") as f:
            load1 = float(f.read().split()[0])
        cores = os.cpu_count() or 1
        return (load1 / cores) * 100.0

    @staticmethod
    def temp_c():
        """Temperatura da CPU em °C (tenta zonas térmicas comuns no Pi)."""
        paths = ["/sys/class/thermal/thermal_zone0/temp"]
        paths += glob.glob("/sys/class/thermal/thermal_zone*/temp")
        for p in paths:
            try:
                with open(p) as f:
                    v = f.read().strip()
                val = float(v)
                return val / 1000.0 if val > 200 else val
            except Exception:
                continue
        return None

    # ---------------- helper para exibir na UI ----------------
    def status_line(self, non_blocking=True, interval=0.25) -> str:
        """
        Retorna string pronta p/ UI: "CPU=xx.x% | Load=yy.y% | Temp=zz.z°C"
        - non_blocking=True → usa sample_total(); se None, cai para loadavg.
        - non_blocking=False → mede total_percent(interval).
        """
        if non_blocking:
            cpu = self.sample_total()
            if cpu is None:
                cpu = self.loadavg_percent()  # 1ª leitura: usa loadavg como aproximação
        else:
            cpu = self.total_percent(interval)
        load = self.loadavg_percent()
        t = self.temp_c()
        t_str = f"{t:.0f}°C" if t is not None else "N/A"
        return f"CPU={cpu:4.0f}% | Load={load:4.0f}% | Temp={t_str}"
