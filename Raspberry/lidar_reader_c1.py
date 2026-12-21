#!/usr/bin/env python3
# coding: utf-8
"""
RDLidar C1 reader (headless) usando o driver que você reportou como funcional (rplidarc1).
- Usa asyncio em uma thread para consumir lidar.simple_scan(make_return_dict=True)
- Normaliza leituras para [(angle_deg, dist_m), ...]
- Compatível com app/main.py (método read_scan_once())
"""
import numpy as np

import sys, math, time, asyncio, queue, logging, traceback, contextlib
from typing import Any, Tuple, Optional, List
import io
from collections import deque
import threading

# --- ajuste o caminho para o seu pacote local rplidarc1 (se necessário) ---
if "/home/pi/rplidarc1/rplidarc1" not in sys.path:
    sys.path.append("/home/pi/rplidarc1/rplidarc1")

from rplidarc1 import RPLidar  # driver confirmado por você


# Logging do driver silenciado
logging.getLogger("rplidarc1").setLevel(logging.ERROR)
logging.getLogger("rplidarc1.protocol").setLevel(logging.ERROR)

# ============================================================
# Helpers
# ============================================================
def _wrap_360(deg):
    a = np.asarray(deg, dtype=np.float32)
    out = (a % 360.0 + 360.0) % 360.0
    # se veio escalar, devolve escalar
    return float(out) if out.ndim == 0 else out

def _endpoint_world_xy(tf, pose, ang_rel_deg: float, r_m: float) -> Tuple[float, float]:
    """
    Preferir MapTF.ray_end_world(pose, ang_rel_deg, r_m) se existir.
    Fallback: (x,y,th) mundo + ang_rel no frame do robô (0=+X), CCW.
    """
    if hasattr(tf, "ray_end_world"):
        return tuple(tf.ray_end_world(pose, ang_rel_deg, r_m))
    x, y, th = float(pose[0]), float(pose[1]), float(pose[2])
    a = math.radians(float(ang_rel_deg))
    ca, sa = math.cos(th + a), math.sin(th + a)
    return (x + float(r_m) * ca, y + float(r_m) * sa)

def _parse_one(item: Any, max_range_m: float) -> Optional[Tuple[float,float]]:
    """
    Retorna (angle_deg, dist_m) ou None.
    Aceita:
      - dict com chaves 'a_deg' e 'd_mm'
      - tupla/lista (quality, angle, distance) ou (angle, distance)
      - ignora lotes ('scan', 'points', 'data') — devem ser desembrulhados antes
    """
    # Lotes encapsulados?
    if isinstance(item, dict):
        for k in ("scan", "points", "data"):
            if k in item and isinstance(item[k], (list, tuple)) and item[k]:
                return None

    angle = None
    dist_val = None
    units = "auto"
    # Tupla/lista
    if isinstance(item, (tuple, list)):
        if len(item) >= 3 and all(isinstance(x, (int, float)) for x in item[:3]):
            angle = float(item[1])
            dist_val = float(item[2])
        elif len(item) >= 2 and all(isinstance(x, (int, float)) for x in item[:2]):
            angle = float(item[0])
            dist_val = float(item[1])
    # Dict
    elif isinstance(item, dict):
        if "a_deg" in item and item["a_deg"] is not None:
            angle = float(item["a_deg"])
        if "d_mm" in item and item["d_mm"] is not None:
            dist_val = float(item["d_mm"]); units = "mm"

    if angle is None or dist_val is None:
        return None

    # Normaliza p/ metros
    if units == "mm":
        dist_m = dist_val / 1000.0
    elif units == "m":
        dist_m = dist_val
    else:
        dist_m = dist_val / 1000.0 if dist_val > 50.0 else dist_val

    if not (0.005 <= dist_m <= max_range_m * 1.2):
        return None

    return (angle % 360.0), dist_m

class SpikeDebug:
    """
    Guarda eventos recentes (spikes / swaps) e imprime com rate-limit.
    Você pode depois desenhar no render usando self.spike_dbg.events.
    """
    def __init__(self, max_keep: int = 200, print_hz: float = 5.0):
        self.events = deque(maxlen=int(max_keep))
        self._t_last = 0.0
        self.print_dt = 1.0 / max(0.1, float(print_hz))

    def add(self,
            *,
            stamp: float,
            kind: str,
            bin_idx: int,
            bin_center_deg: float,
            r_used: float,
            pose: Tuple[float, float, float],
            end_xy: Optional[Tuple[float, float]] = None,
            extra: Optional[dict] = None):
        ev = dict(
            t=float(stamp),
            kind=str(kind),
            bin=int(bin_idx),
            a=float(bin_center_deg),
            r=float(r_used),
            pose=(float(pose[0]), float(pose[1]), float(pose[2])),
            end=end_xy,   # (x,y) no mundo
            extra=extra or {},
        )
        self.events.append(ev)

        now = time.time()
        if now - self._t_last >= self.print_dt:
            self._t_last = now
            ex = ""
            if end_xy is not None:
                ex = f" end=({end_xy[0]:.2f},{end_xy[1]:.2f})"
            print(f"[SPIKE] {ev['kind']} bin={ev['bin']:02d} a={ev['a']:.1f} r={ev['r']:.2f}{ex}")

class C1LidarReader:
    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baud: int = 460800,
        max_range_m: float = 4.0,
    ):
        self.port = port
        self.baud = baud
        self.max_range_m = max_range_m

        self._q: "queue.Queue[Any]" = queue.Queue(maxsize=16384)
        self._stop_flag = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._started = False
        self._lidar = None

        # buffers
        self._rb = deque(maxlen=4096)   # (t, ang_deg, dist_m)
        self._rb_lock = threading.Lock()

        self.bin_step_deg = 2
        self._bin_centers = np.arange(0.0, 360.0, self.bin_step_deg, dtype=np.float32)
        self.n_bins = self._bin_centers.size
        self._bins = [None] * 360

        # watchdog / health
        self._last_rx_t = 0.0
        self._last_rx_count = 0
        self._last_restart_t = 0.0
        self._restart_cooldown_s = 3.0
        self._starting_until_t = 0.0

        # debug / stats
        self.debug_lidar = False
        self._rate_t0 = time.time()
        self._rate_n = 0

    # ------------------------------------------------------------
    # internal helpers
    # ------------------------------------------------------------
    def _clear_buffers(self):
        with self._rb_lock:
            self._rb.clear()
            self._bins = [None] * 360

        while True:
            try:
                self._q.get_nowait()
            except queue.Empty:
                break
            except Exception:
                break

    def is_stale(self, stale_s: float = 0.7) -> bool:
        now = time.time()

        # dá tempo para o LiDAR subir após start/restart
        if now < self._starting_until_t:
            return False

        last = float(self._last_rx_t)
        if last <= 0.0:
            return False

        return (now - last) > stale_s

    def restart(self) -> bool:
        now = time.time()
        if (now - self._last_restart_t) < self._restart_cooldown_s:
            return False

        self._last_restart_t = now
        print("[LIDAR] restart")
        self.stop()
        time.sleep(0.5)
        self.start()
        return True

    # ------------------------------------------------------------
    # internal asyncio consumer
    # ------------------------------------------------------------
    async def _reader_task(self, lidar: "RPLidar"):
        stop_event = lidar.stop_event
        out_q: asyncio.Queue = lidar.output_queue
        producer = asyncio.create_task(lidar.simple_scan(make_return_dict=True))

        try:
            while not stop_event.is_set() and not self._stop_flag.is_set():
                try:
                    item = await asyncio.wait_for(out_q.get(), timeout=0.5)
                except asyncio.TimeoutError:
                    continue

                # Se vier lote, desembrulhar
                if isinstance(item, dict):
                    for k in ("scan", "points", "data"):
                        if k in item and isinstance(item[k], (list, tuple)):
                            for sub in item[k]:
                                self._enqueue(sub)
                            item = None
                            break

                if item is not None:
                    self._enqueue(item)

        except asyncio.CancelledError:
            pass

        finally:
            with contextlib.suppress(Exception):
                stop_event.set()

            producer.cancel()

            with contextlib.suppress(asyncio.CancelledError):
                await producer

            with contextlib.suppress(Exception):
                lidar.reset()

    def _enqueue(self, obj: Any):
        """
        Parseia imediatamente, alimenta:
          - a fila (_q) com par (ang, dist)
          - o ring buffer temporal (_rb)
          - o snapshot por grau (_bins)
        """
        parsed = _parse_one(obj, self.max_range_m)
        if not parsed:
            return

        ang, dist = parsed
        t = time.time()

        # compatibilidade com read_scan_once()
        try:
            self._q.put_nowait((ang, dist))
        except queue.Full:
            pass

        with self._rb_lock:
            self._rb.append((t, ang, dist))
            self._bins[int(ang) % 360] = (ang, dist)
            self._last_rx_t = t
            self._last_rx_count += 1

        if self.debug_lidar:
            self._rate_n += 1
            now = time.time()
            if (now - self._rate_t0) >= 1.0:
                try:
                    qsz = self._q.qsize()
                except Exception:
                    qsz = -1
                print(
                    f"[LIDAR] pts/s={self._rate_n} "
                    f"stale={(now - self._last_rx_t):.3f}s "
                    f"qsize={qsz}"
                )
                self._rate_t0 = now
                self._rate_n = 0
                
   
    def _thread_main(self):
        loop = None
        lidar = None
        last_err = None

        try:
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)

            # -------- retry de abertura --------
            for k in range(3):
                try:
                    lidar = RPLidar(self.port, self.baud)
                    self._lidar = lidar
                    break
                except Exception as e:
                    last_err = e
                    print(f"[C1LidarReader] open tentativa {k+1}/3 falhou: {repr(e)}")
                    #traceback.print_exc()
                    time.sleep(1.0)

            if lidar is None:
                print(f"[C1LidarReader] Falha ao abrir {self.port}@{self.baud}: {repr(last_err)}")
                return

            # -------- loop principal --------
            task = loop.create_task(self._reader_task(lidar))
            loop.run_until_complete(task)

        except asyncio.CancelledError:
            pass

        except Exception:
            print("[C1LidarReader] erro no thread asyncio:")
            traceback.print_exc()

        finally:
            # -------- cancelar tasks pendentes --------
            if loop is not None:
                try:
                    pending = asyncio.all_tasks(loop)
                    for t in pending:
                        t.cancel()

                    if pending:
                        loop.run_until_complete(
                            asyncio.gather(*pending, return_exceptions=True)
                        )
                except Exception:
                    pass

            # -------- fechar lidar --------
            self._safe_close_lidar(lidar)
            self._lidar = None

            # -------- fechar loop --------
            if loop is not None:
                with contextlib.suppress(Exception):
                    loop.stop()
                with contextlib.suppress(Exception):
                    loop.close()
    # ------------------------------------------------------------
    # public API
    # ------------------------------------------------------------
    def start(self):
        if RPLidar is None:
            raise RuntimeError(
                "Driver rplidarc1 não disponível. Ajuste sys.path para seu repositório local."
            )

        if self._thread and self._thread.is_alive():
            return

        self._stop_flag.clear()
        self._clear_buffers()

        self._last_rx_t = 0.0
        self._last_rx_count = 0
        self._starting_until_t = time.time() + 2.0

        self._thread = threading.Thread(target=self._thread_main, daemon=True)
        self._thread.start()
        self._started = True
        print("LIDAR Starter")

    def stop(self):
        self._stop_flag.set()
        print("LIDAR FECHOU")

        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.5)

        if self._lidar is not None:
            self._safe_close_lidar(self._lidar)
            self._lidar = None

        self._thread = None
        self._started = False
        self._clear_buffers()

    def close(self):
        self.stop()

    def __del__(self):
        try:
            self.stop()
        except Exception:
            pass

    def read_scan_once(
        self,
        min_samples: int = 360,
        timeout_s: float = 0.25,
    ) -> List[Tuple[float, float]]:
        """
        Coleta amostras por até timeout_s, retornando [(angle_deg, dist_m), ...].
        """
        if not self._started:
            self.start()

        t0 = time.time()
        out: List[Tuple[float, float]] = []

        while (time.time() - t0) < timeout_s and len(out) < min_samples:
            try:
                ang, dist = self._q.get(timeout=timeout_s / 4.0)
                out.append((ang, dist))
            except queue.Empty:
                continue

        return out

    def read_latest_scan(self, horizon_ms: int = 60, decimate: int = 2):
        """
        Snapshot rápido: pontos coletados nos últimos 'horizon_ms' ms.
        Não bloqueia.
        """
        t_now = time.time()
        t_min = t_now - (horizon_ms / 1000.0)
        out = []

        with self._rb_lock:
            for i in range(len(self._rb) - 1, -1, -1):
                t, ang, dist = self._rb[i]
                if t < t_min:
                    break
                out.append((ang, dist))

        out.reverse()

        if decimate and decimate > 1:
            out = out[::decimate]

        return out

    def read_bins_snapshot(self, decimate: int = 2):
        """
        Snapshot super leve: último ponto por grau (0..359).
        """
        out = []
        step = max(1, int(decimate))

        with self._rb_lock:
            for deg in range(0, 360, step):
                p = self._bins[deg]
                if p is not None:
                    out.append(p)

        return out

    def _safe_close_lidar(self, lidar):
        if not lidar:
            return

        with contextlib.suppress(Exception):
            if hasattr(lidar, "stop_event") and lidar.stop_event:
                lidar.stop_event.set()

        # parar streaming / motor
        for m in ("stop", "stop_motor"):
            with contextlib.suppress(Exception):
                getattr(lidar, m)()

        # fechar serial por atributo interno
        for attr in ("ser", "serial", "_ser", "_serial"):
            s = getattr(lidar, attr, None)
            if s is not None:
                with contextlib.suppress(Exception):
                    if hasattr(s, "cancel_read"):
                        s.cancel_read()
                with contextlib.suppress(Exception):
                    if hasattr(s, "cancel_write"):
                        s.cancel_write()
                with contextlib.suppress(Exception):
                    s.reset_input_buffer()
                with contextlib.suppress(Exception):
                    s.reset_output_buffer()
                with contextlib.suppress(Exception):
                    s.flush()
                with contextlib.suppress(Exception):
                    s.close()

        for m in ("disconnect", "close"):
            with contextlib.suppress(Exception):
                getattr(lidar, m)()
    
    def _scan_bins_to_world_points(scan_bins: np.ndarray, x_m: float, y_m: float) -> np.ndarray:
        """
        Mantém como estava (simples e rápido).
        scan_bins: (N,2) onde col0=ang_abs_deg(CCW no mundo), col1=range
        """
        if scan_bins is None:
            return np.zeros((0, 2), dtype=np.float32)

        sb = np.asarray(scan_bins, dtype=np.float32)
        if sb.ndim != 2 or sb.shape[1] < 2 or sb.shape[0] == 0:
            return np.zeros((0, 2), dtype=np.float32)

        r = sb[:, 1]
        mask = np.isfinite(r) & (r > 0.0)
        if not np.any(mask):
            return np.zeros((0, 2), dtype=np.float32)

        ang = np.deg2rad(sb[mask, 0])
        rr  = r[mask]
        xs = float(x_m) + rr * np.cos(ang)
        ys = float(y_m) + rr * np.sin(ang)
        return np.column_stack((xs, ys)).astype(np.float32)

    def _fill_small_nan_gaps_circular(self, ranges, max_gap_bins=3):
        r = np.asarray(ranges, dtype=np.float32).copy()
        n = len(r)

        if n < 3:
            return r

        valid = np.isfinite(r) & (r > 0.0)

        if np.count_nonzero(valid) < 2:
            return r

        # duplica para lidar com buraco cruzando 359 -> 0
        rr = np.concatenate([r, r, r])
        vv = np.concatenate([valid, valid, valid])

        center_start = n
        center_end = 2 * n

        i = center_start
        while i < center_end:
            if vv[i]:
                i += 1
                continue

            gap_start = i
            while i < center_end and not vv[i]:
                i += 1
            gap_end = i
            gap_len = gap_end - gap_start

            left = gap_start - 1
            right = gap_end

            if gap_len <= max_gap_bins and left >= 0 and right < len(rr):
                if vv[left] and vv[right]:
                    a = rr[left]
                    b = rr[right]

                    # evita interpolar através de descontinuidade grande, tipo borda de parede/objeto
                    if abs(float(b - a)) <= 0.50:
                        for k in range(gap_len):
                            alpha = float(k + 1) / float(gap_len + 1)
                            rr[gap_start + k] = (1.0 - alpha) * a + alpha * b
                            vv[gap_start + k] = True

        return rr[center_start:center_end].astype(np.float32)
    def _resample_to_bins(self, ang_rel: np.ndarray, r: np.ndarray) -> np.ndarray:
        """
        Recomendação aplicada:
        - centers cache correto com step
        - idx robusto
        - min1/min2 com eps
        - SWAP com log rate-limited + grava evento com endpoint world (se pose atual disponível)
        """
        step = float(self.bin_step_deg)

        centers = getattr(self, "_bin_centers", None)
        if centers is None or centers.size < 2 or abs(float(centers[1] - centers[0]) - step) > 1e-6:
            self._bin_centers = np.arange(0.0, 360.0, step, dtype=np.float32)
        centers = self._bin_centers
        n_bins = int(centers.size)

        ang = (np.asarray(ang_rel, dtype=np.float32) % 360.0)
        rr  = np.asarray(r, dtype=np.float32)

        # idx por bin
        idx = np.floor((ang / step) + 0.5).astype(np.int32)
        idx = np.clip(idx, 0, n_bins - 1)

        # min1
        min1 = np.full(n_bins, np.inf, dtype=np.float32)
        np.minimum.at(min1, idx, rr)

        # min2 (2º menor aproximado)
        eps = 0.02  # 2cm
        rr2 = rr.copy()
        rr2[rr2 <= (min1[idx] + eps)] = np.inf
        min2 = np.full(n_bins, np.inf, dtype=np.float32)
        np.minimum.at(min2, idx, rr2)

        # swap se min1 muito menor que min2 (eco curto)
        jump = float(getattr(self, "bin_swap_jump_m", 0.35))  # permite tuning sem mexer no código

        finite12 = np.isfinite(min1) & np.isfinite(min2)
        use2 = np.zeros_like(min1, dtype=bool)
        use2[finite12] = (min2[finite12] - min1[finite12]) > jump

        out = min1.copy()
        out[use2] = min2[use2]
        out[np.isinf(out)] = np.nan
        out[np.isinf(out)] = np.nan

        out = self._fill_small_nan_gaps_circular(
            out,
            max_gap_bins=int(getattr(self, "bin_interp_max_gap_bins", 3))
        )
        # Debug curto + grava evento
        if getattr(self, "debug_lidar", False) and np.any(use2):
            # garante spike_dbg
            if not hasattr(self, "spike_dbg") or self.spike_dbg is None:
                self.spike_dbg = SpikeDebug(max_keep=200, print_hz=5.0)

            b = int(np.where(use2)[0][0])
            a_center = float(centers[b])
            r_used = float(out[b]) if np.isfinite(out[b]) else float(min2[b])
            pose = getattr(self, "_pose_for_lidar_dbg", None)

            end_xy = None
            if pose is not None and hasattr(self, "tf"):
                end_xy = _endpoint_world_xy(self.tf, pose, a_center, r_used)

            self.spike_dbg.add(
                stamp=time.time(),
                kind="BIN_SWAP",
                bin_idx=b,
                bin_center_deg=a_center,
                r_used=r_used,
                pose=pose if pose is not None else (0.0, 0.0, 0.0),
                end_xy=end_xy,
                extra={"min1": float(min1[b]), "min2": float(min2[b]), "jump": jump},
            )

        return np.column_stack((centers, out))

    def _deskew_bins(
        self,
        scan_bins: np.ndarray,
        dt_scan: float,
        gyro_z_dps: float,
        kcorrscan: float,
        reference: str = "end",
        sweep_is_cw: bool = False,
        gyro_is_cw: bool = False,
    ) -> np.ndarray:

        sb = np.asarray(scan_bins, dtype=np.float32)
        if sb.ndim != 2 or sb.shape[1] < 2 or sb.shape[0] < 8:
            return sb

        n = int(sb.shape[0])

        dt_scan = float(dt_scan)
        if not np.isfinite(dt_scan) or dt_scan <= 1e-4:
            return sb

        ang_bins = sb[:, 0].astype(np.float32)
        rng_in = sb[:, 1].astype(np.float32)

        valid = np.isfinite(rng_in) & (rng_in > 0.0)
        if not np.any(valid):
            return sb

        omega = float(gyro_z_dps)
        if gyro_is_cw:
            omega = -omega
        omega *= float(kcorrscan)

        dt_scan = float(np.clip(dt_scan, 0.01, 0.20))
        omega = float(np.clip(omega, -360.0, 360.0))

        idx = np.arange(n, dtype=np.float32)
        if sweep_is_cw:
            idx = (n - 1) - idx

        denom = max(1.0, float(n - 1))
        t_i = (idx / denom) * dt_scan

        t_ref = 0.5 * dt_scan if reference == "mid" else dt_scan
        delta = omega * (t_ref - t_i)

        ang_corr = (ang_bins - delta) % 360.0

        # calcula step real pelo próprio scan
        diffs = np.diff(ang_bins)
        diffs = diffs[np.isfinite(diffs) & (diffs > 0)]
        if len(diffs) > 0:
            step = float(np.median(diffs))
        else:
            step = 360.0 / float(n)

        if not np.isfinite(step) or step <= 0.0:
            step = 360.0 / float(n)

        j = np.floor((ang_corr / step) + 0.5).astype(np.int32) % n

        # preserva original para não criar NaN artificial
        out = rng_in.copy()

        remap = np.full(n, np.inf, dtype=np.float32)
        np.minimum.at(remap, j[valid], rng_in[valid])

        filled = np.isfinite(remap)
        out[filled] = remap[filled]

        if getattr(self, "debug_lidar", False) and np.random.rand() < 0.02:
            n_nan_in = int(np.count_nonzero(~np.isfinite(rng_in)))
            n_nan_out = int(np.count_nonzero(~np.isfinite(out)))
            print(
                f"[DESKEW] dt={dt_scan:.3f}s "
                f"gyro_z={gyro_z_dps:.2f}dps "
                f"step={step:.2f} "
                f"valid={int(np.count_nonzero(valid))}/{n} "
                f"nan_in={n_nan_in} nan_out={n_nan_out}"
            )

        return np.column_stack((ang_bins, out))
  
    def _preprocess_lidar(
        self,
        scan_raw,
        theta_world_deg: float,      # yaw do IMU (graus)
        gyro_z_dps,
        dt_scan: float,
        kcorrscan: float,
        lidar_yaw_offset_deg: float = 0.0,
        lidar_input_is_cw: bool = True,
        imu_yaw_is_cw: bool = False,
    ):
        """
        Recomendação aplicada:
        - “hard clamp” de angulos inválidos (ang<0 ou ang>=360 descartado)
        - filtro de range min/max (min_range / max_range)
        - SEM prints gigantes: log curto e rate-limited em self.spike_dbg
        - deskew chamado 1 vez
        - pós-filtros: mask no-return, despike, mediana circular
        - detecção temporal (instabilidade) sem spam
        - stash pose para log de endpoint (se você setar self._pose_for_lidar_dbg antes de chamar)
        Saída (ROS CCW):
          scan_corr: (ang_rel_deg, dist_m)  ang RELATIVO ao robô/LiDAR em CCW
          scan_bins: (center_deg, dist_m)
          scan_bins_deskew: idem filtrado
        """

        # ------------------------
        # parâmetros “bons”
        # ------------------------
        max_range = float(getattr(self, "max_range_m", 10.0))
        min_range = float(getattr(self, "min_range_m", 0.08))  # <- evita 0.01/0.03 que explode mapa
        no_return_eps = float(getattr(self, "no_return_eps_m", 0.60))
        despike_jump = float(getattr(self, "despike_jump_m", 0.60))
        median_k = int(getattr(self, "median_k", 7))
        spike_dr_m = float(getattr(self, "spike_dr_m", 0.80))  # delta bin-bin p/ log
        temporal_thr_m = float(getattr(self, "temporal_thr_m", 0.60))
        temporal_log_if = float(getattr(self, "temporal_log_if", 0.05))  # 5%

        # ------------------------
        # helpers internos
        # ------------------------
        def _support_filter_circular(r, win=2, support=2, tol=0.35, far_m=3.0, far_tol=0.60):
            """
            Remove hits isolados exigindo suporte angular.
            - win=2 olha 2 bins pra cada lado (total 4 vizinhos)
            - support=2 exige pelo menos 2 vizinhos "compatíveis"
            - tol: tolerância de compatibilidade (metros) para distâncias normais
            - far_m / far_tol: tolerância mais frouxa pra distâncias longas (geometria + ruído)
            """
            r = r.copy()
            n = r.size
            if n < 10:
                return r

            idxs = np.arange(n, dtype=np.int32)

            for i in range(n):
                if not np.isfinite(r[i]):
                    continue

                # vizinhos circulares
                neigh_idx = [ (i + k) % n for k in range(-win, win+1) if k != 0 ]
                neigh = r[neigh_idx]
                neigh = neigh[np.isfinite(neigh)]
                if neigh.size == 0:
                    # sem vizinhos válidos => suspeito
                    r[i] = np.nan
                    continue

                # tolerância adaptativa: quanto mais longe, mais tolerância (até um limite)
                tol_i = far_tol if r[i] >= far_m else tol
                ok = np.count_nonzero(np.abs(neigh - r[i]) <= tol_i)

                if ok < support:
                    # hit isolado -> remove
                    r[i] = np.nan

            return r
       
        def _spatial_clip_far(r, win=2, jump_near=0.9, jump_far=1.8, far_m=3.0, mode="nan"):
            """
            Se |r - mediana_vizinhos| for grande, remove/substitui.
            - jump_near para distâncias < far_m
            - jump_far  para distâncias >= far_m
            - mode="nan" remove; mode="median" substitui pela mediana
            """
            r = r.copy()
            n = r.size
            if n < 10:
                return r

            for i in range(n):
                if not np.isfinite(r[i]):
                    continue

                neigh_idx = [ (i + k) % n for k in range(-win, win+1) if k != 0 ]
                neigh = r[neigh_idx]
                if np.any(np.isfinite(neigh)):
                    m = np.nanmedian(neigh)
                else:
                    m = np.nan  # ou mantém out[i] como estava                
                if not np.isfinite(m):
                    continue

                thr = (jump_far if r[i] >= far_m else jump_near)
                if abs(r[i] - m) > thr:
                    r[i] = (m if mode == "median" else np.nan)

            return r
                   
        def _mask_no_return(r, max_range, eps=0.6):
            r = r.copy()
            r[r >= (max_range - eps)] = np.nan
            return r

        def _despike_ranges(r, jump_m=0.60):
            r = r.copy()
            n = len(r)
            if n < 5:
                return r
            r_prev = np.roll(r, 1)
            r_next = np.roll(r, -1)
            finite = np.isfinite(r)
            finite3 = finite & np.isfinite(r_prev) & np.isfinite(r_next)
            spike = finite3 & (np.abs(r - r_prev) > jump_m) & (np.abs(r - r_next) > jump_m)
            if np.any(spike):
                r[spike] = np.min(np.stack([r_prev[spike], r_next[spike]], axis=0), axis=0)
            r_prev = np.roll(r, 2)
            r_next = np.roll(r, -2)
            finite = np.isfinite(r)
            finite3 = finite & np.isfinite(r_prev) & np.isfinite(r_next)
            spike = finite3 & (np.abs(r - r_prev) > jump_m) & (np.abs(r - r_next) > jump_m)
            if np.any(spike):
                r[spike] = np.min(np.stack([r_prev[spike], r_next[spike]], axis=0), axis=0)          
            r_prev = np.roll(r, 3)
            r_next = np.roll(r, -3)
            finite = np.isfinite(r)
            finite3 = finite & np.isfinite(r_prev) & np.isfinite(r_next)
            spike = finite3 & (np.abs(r - r_prev) > jump_m) & (np.abs(r - r_next) > jump_m)
            if np.any(spike):
                r[spike] = np.min(np.stack([r_prev[spike], r_next[spike]], axis=0), axis=0)                    
            return r

        def _median_filter_circular(r, k=5):
            r = r.copy()
            n = len(r)
            if n < k:
                return r
            pad = k // 2
            rr = np.concatenate([r[-pad:], r, r[:pad]])
            out = r.copy()

            for i in range(n):
                neigh = rr[i:i+k]
                if np.any(np.isfinite(neigh)):
                    out[i] = np.nanmedian(neigh)
                else:
                    out[i] = np.nan  # janela vazia de dados válidos

            return out

        # ------------------------
        # validação input
        # ------------------------
        if not scan_raw:
            return None, None, None, 0.0, None

        a = np.asarray(scan_raw, dtype=float)
        if a.ndim != 2 or a.shape[1] < 2:
            raise ValueError("scan_raw deve ser (N,2): (ang_deg, dist_m).")

        # a: (N,2) -> [ang_deg, dist_m]
        ang = a[:, 0].astype(np.float32, copy=False)
        r   = a[:, 1].astype(np.float32, copy=False)

        # 1) só remove NaN/Inf primeiro
        m0 = np.isfinite(ang) & np.isfinite(r)
        if not np.any(m0):
            return None, None, None, 0.0, None

        ang = ang[m0]
        r   = r[m0]

        # 2) CORREÇÃO: normaliza ângulo (não descarta!)
        #    428 -> 68, -10 -> 350, 720 -> 0
        ang = np.mod(ang, 360.0).astype(np.float32, copy=False)

        # 3) agora sim filtra apenas range do laser
        mask = (r >= float(min_range)) & (r <= float(max_range))
        if not np.any(mask):
            return None, None, None, 0.0, None

        ang = ang[mask]
        r   = r[mask]

        if getattr(self, "debug_lidar", False) and np.random.rand() < 0.02:
            print(f"[LIDAR RAW] N={len(r)} r[min={np.min(r):.2f} max={np.max(r):.2f} mean={np.mean(r):.2f}] ang[min={np.min(ang):.1f} max={np.max(ang):.1f}]")

        # ------------------------
        # normaliza IMU yaw para ROS CCW
        # (aqui você usa theta_world_deg no mapper; mantive padrão)
        # ------------------------
        theta = _wrap_360(theta_world_deg)
        if imu_yaw_is_cw:
            theta = _wrap_360(-theta)

        # ------------------------
        # normaliza ângulo do LiDAR para ROS CCW (0=frente do robô)
        # ------------------------
        ang_rel = _wrap_360(ang)  # já 0..360 por mask, mas mantém seguro
        if lidar_input_is_cw:
            ang_rel = _wrap_360(-ang_rel)

        ang_rel = _wrap_360(ang_rel + float(lidar_yaw_offset_deg))

        scan_corr = np.column_stack([ang_rel, r]).astype(np.float32)

        # ------------------------
        # detecta se parece uma varredura “quase completa”
        # ------------------------
        if len(ang_rel) <= 60 or ((_wrap_360(np.max(ang_rel) - np.min(ang_rel))) < 300.0):
            return scan_corr, None, None, 0.0, None

        # ------------------------
        # bins
        # ------------------------
        # dica: se você quiser endpoint no mundo no debug,
        # set antes de chamar preprocess: self._pose_for_lidar_dbg = pose
        scan_bins = self._resample_to_bins(ang_rel, r)

        # ------------------------
        # deskew (UMA vez)
        # ------------------------
        scan_bins_deskew = self._deskew_bins(scan_bins, dt_scan, float(gyro_z_dps), float(kcorrscan))

        # ------------------------
        # filtros anti-spike “bons”
        # ------------------------
        r2 = scan_bins_deskew[:, 1].astype(np.float32)

        # # 1) remove "no return" (range máximo)
        # r2 = _mask_no_return(r2, self.max_range_m, eps=0.6)

        # # 2) remove spikes isolados curtos
        r2 = _despike_ranges(r2, jump_m=0.50)

        # # 3) mediana leve
        # r2 = _median_filter_circular(r2, k=7)

        # # 4) NOVO: exige suporte angular (mata hits isolados longos)
        # r2 = _support_filter_circular(r2, win=2, support=2, tol=0.35, far_m=3.0, far_tol=0.60)

        # # 5) NOVO: clipe espacial mais forte para far hits
        # r2 = _spatial_clip_far(r2, win=2, jump_near=0.9, jump_far=1.8, far_m=3.0, mode="nan")

 
        scan_bins_deskew[:, 1] = r2

        # ------------------------
        # log curto: spikes por delta bin-bin (sem spam)
        # ------------------------
        if getattr(self, "debug_lidar", False):
            if not hasattr(self, "spike_dbg") or self.spike_dbg is None:
                self.spike_dbg = SpikeDebug(max_keep=200, print_hz=5.0)

            dr = np.abs(np.diff(r2))
            spike_idx = np.where(np.isfinite(dr) & (dr > spike_dr_m))[0]
            if spike_idx.size:
                i = int(spike_idx[0])
                # marca endpoint (x,y) do bin i+1 (ou i) — aqui uso i+1 para “r_next”
                b = i + 1
                if b >= scan_bins_deskew.shape[0]:
                    b = i

                pose = getattr(self, "_pose_for_lidar_dbg", None)
                end_xy = None
                if pose is not None and hasattr(self, "tf") and np.isfinite(r2[b]):
                    end_xy = _endpoint_world_xy(self.tf, pose, float(scan_bins_deskew[b, 0]), float(r2[b]))

                self.spike_dbg.add(
                    stamp=time.time(),
                    kind="LIDAR_SPIKE",
                    bin_idx=b,
                    bin_center_deg=float(scan_bins_deskew[b, 0]),
                    r_used=float(r2[b]) if np.isfinite(r2[b]) else float("nan"),
                    pose=pose if pose is not None else (0.0, 0.0, 0.0),
                    end_xy=end_xy,
                    extra={"dr": float(dr[i]), "r_prev": float(r2[i]), "r_next": float(r2[i+1]) if (i+1) < len(r2) else float("nan")},
                )

        # ------------------------
        # métricas
        # ------------------------
        finite = np.isfinite(scan_bins[:, 1])
        if np.any(finite):
            coverage = float(np.count_nonzero(finite) / scan_bins.shape[0])
            mean_range = float(np.nanmean(scan_bins[:, 1]))
        else:
            coverage = 0.0
            mean_range = None

        # ------------------------
        # temporal stability (sem spam)
        # ------------------------
        if getattr(self, "debug_lidar", False) and hasattr(self, "_last_bins") and self._last_bins is not None:
            prev = np.asarray(self._last_bins[:, 1], dtype=np.float32)
            cur  = np.asarray(scan_bins_deskew[:, 1], dtype=np.float32)
            # protege shapes
            if prev.shape == cur.shape:
                diff = np.abs(cur - prev)
                unstable = float(np.nanmean(diff > temporal_thr_m))
                if unstable > temporal_log_if:
                    # rate-limit via SpikeDebug print_dt também é OK; aqui é print simples amostrado
                    if np.random.rand() < 0.5:
                        print(f"[LIDAR TEMPORAL] unstable_bins={unstable*100:.1f}% thr={temporal_thr_m:.2f}m")

        self._last_bins = scan_bins_deskew.copy()

        return scan_corr, scan_bins, scan_bins_deskew, coverage, mean_range 
