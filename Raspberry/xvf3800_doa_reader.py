import math
import subprocess
import re
import time
from typing import List, Optional, Tuple, Dict, Any
import threading

XVF_HOST_PATH = "/home/pi/RaspBot_V1.1/reSpeaker_XVF3800_USB_4MIC_ARRAY-master/host_control/rpi_64bit/xvf_host"
ANGLE_OFFSET_DEG = 180.0


class XVF3800DoaReader:
    def __init__(
        self,
        xvf_host_path: str = XVF_HOST_PATH,
        default_energy_threshold: float = 200_000.0,
        smooth_alpha: float = 0.4,
        noise_cutoff: Optional[float] = None,
        auto_threshold_factor: float = 3.0,
    ):
        self.xvf_host_path = xvf_host_path
        self.default_energy_threshold = float(default_energy_threshold)
        self.smooth_alpha = float(smooth_alpha)
        self.auto_threshold_factor = float(auto_threshold_factor)

        self._base_default_energy_threshold = float(default_energy_threshold)
        self.sensitivity_level: int = 3
        self.noise_cutoff = float(noise_cutoff) if noise_cutoff is not None else float(default_energy_threshold)

        # smoothing state (mantive, mesmo que não seja foco aqui)
        self._smooth_x: Optional[float] = None
        self._smooth_y: Optional[float] = None
        self._smoothed_doa_deg: Optional[float] = None

        self._noise_samples: List[float] = []
        self._noise_mean: Optional[float] = None
        self._last_auto_threshold: Optional[float] = None
        self._last_valid_doa: Optional[float] = None

    # ------------------------------------------------------------
    # xvf_host helpers (read/write robustos, sem heurística errada)
    # ------------------------------------------------------------
    def _run_cmd(self, *args: str) -> str:
        result = subprocess.run(
            [self.xvf_host_path, *map(str, args)],
            capture_output=True,
            text=True,
            timeout=1.2,
        )
        # xvf_host pode imprimir no stdout mesmo com rc!=0, mas aqui tratamos como erro
        if result.returncode != 0:
            raise RuntimeError(f"xvf_host rc={result.returncode}: {result.stderr.strip()}")
        return (result.stdout or "").strip()

    def _try_cmd(self, *args: str) -> Tuple[bool, str]:
        try:
            return True, self._run_cmd(*args)
        except Exception as e:
            return False, str(e)

    def _write_param(self, name: str, *vals: str) -> Tuple[bool, str]:
        return self._try_cmd(name, *vals)

    def _read_param(self, name: str) -> Tuple[bool, str]:
        return self._try_cmd(name)

    # ------------------------------------------------------------
    # ALSA: descobrir device hw:X,Y do XVF e gravar/reproduzir
    # ------------------------------------------------------------
    def _find_xvf_alsa_hw(self) -> str:
        """
        Procura o capture device do XVF no 'arecord -l' e retorna 'hw:C,D'
        """
        out = subprocess.check_output(["arecord", "-l"], text=True, stderr=subprocess.STDOUT)
        m = re.search(r"card\s+(\d+):.*reSpeaker XVF3800.*device\s+(\d+):", out, re.IGNORECASE)
        if not m:
            raise RuntimeError("Não encontrei 'reSpeaker XVF3800' no 'arecord -l'.")
        return f"hw:{m.group(1)},{m.group(2)}"

    def record_wav(self, path_wav: str, seconds: float = 3.0, rate: int = 16000, channels: int = 2) -> None:
        """
        Grava WAV do XVF por N segundos (arecord -d aceita apenas inteiro).
        """
        hw = self._find_xvf_alsa_hw()

        # arecord -d só aceita inteiro
        dur = int(math.ceil(float(seconds)))
        dur = max(1, dur)

        cmd = [
            "arecord",
            "-D", hw,
            "-f", "S16_LE",
            "-c", str(int(channels)),
            "-r", str(int(rate)),
            "-d", str(dur),
            path_wav,
        ]
        subprocess.run(cmd, check=True)

    def play_wav(self, path_wav: str, rate: int = 16000, channels: int = 2) -> None:
        """
        Reproduz WAV usando aplay.
        (rate/channels não precisam bater se o WAV já tem header correto,
         mas deixo compatível)
        """
        subprocess.run(["aplay", path_wav], check=False)

    def play_system_sound(self) -> None:
        """
        Toca um áudio predefinido do sistema (tenta alguns comuns).
        """
        candidates = [
            "/usr/share/sounds/alsa/Front_Center.wav",
            "/usr/share/sounds/alsa/Noise.wav",
            "/usr/share/sounds/freedesktop/stereo/complete.oga",
        ]
        for p in candidates:
            try:
                subprocess.run(["aplay", p], check=False)
                return
            except Exception:
                pass

        # fallback: beep simples
        subprocess.run(["speaker-test", "-t", "sine", "-f", "1000", "-l", "1"], check=False)

    # ------------------------------------------------------------
    # 1) Sensibilidade do microfone (entrada)
    # ------------------------------------------------------------
    def set_sensitivity_level(self, level: int) -> Dict[str, Any]:
        """
        Aumenta sensibilidade do mic e do caminho de ASR (entrada/beam).
        Nível 1..5 (5 = mais sensível).
        """
        lvl = max(1, min(5, int(level)))

        profiles = {
            1: dict(mic_gain=1.0, thr_mult=2.0, auto_factor=4.0),
            2: dict(mic_gain=5.0, thr_mult=1.5, auto_factor=3.5),
            3: dict(mic_gain=10.0, thr_mult=1.0, auto_factor=3.0),
            4: dict(mic_gain=15.0, thr_mult=0.7, auto_factor=2.5),
            5: dict(mic_gain=20.0, thr_mult=0.5, auto_factor=2.0),
        }
        p = profiles[lvl]

        applied, errors = [], []

        # thresholds internos do seu detector
        self.sensitivity_level = lvl
        self.default_energy_threshold = self._base_default_energy_threshold * float(p["thr_mult"])
        self.auto_threshold_factor = float(p["auto_factor"])

        ok, out = self._write_param("AUDIO_MGR_MIC_GAIN", f"{float(p['mic_gain']):.6f}")
        (applied if ok else errors).append("AUDIO_MGR_MIC_GAIN" if ok else f"AUDIO_MGR_MIC_GAIN: {out}")

        return {
            "level": lvl,
            "profile": p,
            "default_energy_threshold": self.default_energy_threshold,
            "auto_threshold_factor": self.auto_threshold_factor,
            "applied": applied,
            "errors": errors,
        }

    # ------------------------------------------------------------
    # 2) Boost na saída “P2”/USB do XVF (saída estéreo consistente)
    # ------------------------------------------------------------
    def boost_p2_output_stereo(self, level: int = 4, force_stereo: bool = True) -> Dict[str, Any]:
        """
        Dá boost no caminho de saída do XVF (o que você ouve no monitor / P2),
        via:
          - AEC_ASROUTONOFF=1 (usar saída ASR processada)
          - AEC_ASROUTGAIN (ganho fixo)
          - PP_AGCONOFF + PP_AGCMAXGAIN + PP_AGCDESIREDLEVEL (AGC)
          - PP_LIMITONOFF + PP_LIMITPLIMIT (limiter)
          - AEC_HPFONOFF (HPF)
        E opcionalmente força L e R a saírem do mesmo mux (mono-center ou stereo igual).

        level 1..5 (5 = mais agressivo).
        """
        
        lvl = max(1, min(5, int(level)))

        presets = {
            1: dict(asr_gain=1.2, agc_target=0.18, agc_max=10.0, limiter=0.92, hpf=2),
            2: dict(asr_gain=1.6, agc_target=0.16, agc_max=12.0, limiter=0.90, hpf=2),
            3: dict(asr_gain=2.0, agc_target=0.15, agc_max=15.0, limiter=0.90, hpf=2),
            4: dict(asr_gain=2.6, agc_target=0.14, agc_max=22.0, limiter=0.88, hpf=2),
            5: dict(asr_gain=3.2, agc_target=0.12, agc_max=30.0, limiter=0.86, hpf=2),
        }
        p = presets[lvl]
        self.set_default_sink_volume(150)
        applied, errors = [], []

        def w(name: str, *vals: str):
            ok, out = self._write_param(name, *vals)
            (applied if ok else errors).append(name if ok else f"{name}: {out}")

        # 1) caminho ASR
        w("AEC_ASROUTONOFF", "1")
        w("AEC_ASROUTGAIN", f"{float(p['asr_gain']):.6f}")

        # 2) HPF
        w("AEC_HPFONOFF", str(int(p["hpf"])))

        # 3) AGC + limiter
        w("PP_AGCONOFF", "1")
        w("PP_AGCDESIREDLEVEL", f"{float(p['agc_target']):.6f}")
        w("PP_AGCMAXGAIN", f"{float(p['agc_max']):.6f}")

        w("PP_LIMITONOFF", "1")
        w("PP_LIMITPLIMIT", f"{float(p['limiter']):.6f}")

        # 4) force stereo/center (usa os números que você já descobriu)
        # Seu estado atual:
        #   L = MUX_USER_CHOSEN_CHANNELS[8] 0
        #   R = MUX_AEC_RESIDUALS[7] 3
        # Se você quer "center" consistente pra ouvir teste, eu recomendo igualar L e R.
        if force_stereo:
            # Aqui escolho o caminho do L (8,0) para ambos, por ser "user chosen"
            w("AUDIO_MGR_OP_L", "8", "0")
            w("AUDIO_MGR_OP_R", "8", "0")

        return {"level": lvl, "preset": p, "applied": applied, "errors": errors}
    # ------------------------------------------------------------------
    # Leituras básicas: azimute & energia
    # ------------------------------------------------------------------
    def read_azimuths_deg(self) -> List[float]:
        """
        Retorna lista de 4 ângulos em graus a partir de AEC_AZIMUTH_VALUES:
          [beam1, beam2, free, auto]

        Tenta primeiro o formato "(xx.xx deg)".
        Se não encontrar, assume que os números são em radianos e converte para graus.
        """
        out = self._run_cmd("AEC_AZIMUTH_VALUES")
        line = self._find_line(out, "AEC_AZIMUTH_VALUES")

        # 1) Tenta achar "(52.36 deg)"
        matches = re.findall(r"\(([-+]?\d+(?:\.\d*)?)\s*deg\)", line)
        if len(matches) >= 4:
            return [float(m) for m in matches[:4]]

        # 2) Fallback: pega números brutos após o nome, assume radianos
        tokens = line.strip().split()[1:]  # ignora "AEC_AZIMUTH_VALUES"
        vals: List[float] = []
        for t in tokens:
            try:
                vals.append(float(t))
            except ValueError:
                continue
        if len(vals) < 4:
            raise RuntimeError(
                f"Não consegui interpretar AEC_AZIMUTH_VALUES: {line}"
            )
        # São em radianos -> converte
        return [math.degrees(v) for v in vals[:4]]

    def read_spenergy_values(self) -> List[float]:
        """
        Retorna lista de 4 energias de AEC_SPENERGY_VALUES:
          [beam1, beam2, free, auto]
        """
        out = self._run_cmd("AEC_SPENERGY_VALUES")
        line = self._find_line(out, "AEC_SPENERGY_VALUES")
        parts = line.strip().split()
        if len(parts) < 5:
            raise RuntimeError(f"Linha inesperada de AEC_SPENERGY_VALUES: {line}")

        energies: List[float] = []
        for tok in parts[1:]:
            try:
                energies.append(float(tok))
            except ValueError:
                continue
        if len(energies) < 4:
            raise RuntimeError(
                f"Esperava 4 energias em AEC_SPENERGY_VALUES, achei {len(energies)}: {line}"
            )
        return energies[:4]

    # ------------------------------------------------------------------
    # Suavização circular do DOA
    # ------------------------------------------------------------------

    def _update_smoothing(self, doa_deg: float) -> None:
        """
        doa_deg já está no sistema [-180, 180], com 0 = frente.
        Salva o resultado suavizado em self._smoothed_doa_deg, também em [-180, 180].
        """
        # 1) Ângulo -> vetor unitário
        ang_rad = math.radians(doa_deg)
        x = math.cos(ang_rad)
        y = math.sin(ang_rad)

        # 2) Filtro exponencial nos componentes X/Y
        if self._smooth_x is None or self._smooth_y is None:
            self._smooth_x = x
            self._smooth_y = y
        else:
            a = float(self.smooth_alpha)
            self._smooth_x = (1.0 - a) * self._smooth_x + a * x
            self._smooth_y = (1.0 - a) * self._smooth_y + a * y

        # 3) Normaliza e volta para ângulo
        norm = math.hypot(self._smooth_x, self._smooth_y)
        if norm > 1e-6:
            x_n = self._smooth_x / norm
            y_n = self._smooth_y / norm

            # atan2 já devolve em (-180, 180] em graus
            ang_deg = math.degrees(math.atan2(y_n, x_n))

            # opcional: garantir range [-180, 180]
            if ang_deg <= -180.0:
                ang_deg += 360.0
            elif ang_deg > 180.0:
                ang_deg -= 360.0

            self._smoothed_doa_deg = ang_deg
        else:
            # vetor muito pequeno -> usa leitura instantânea
            self._smoothed_doa_deg = doa_deg


    def start_background_poll(self, poll_hz: float = 10.0) -> None:
        """
        Inicia thread que faz a leitura pesada do XVF (subprocess) e cacheia o último snapshot.
        poll_hz=10 -> a cada ~100ms (bem compatível com seu custo atual).
        """
        if hasattr(self, "_poll_thread") and self._poll_thread is not None and self._poll_thread.is_alive():
            return

        self._poll_hz = float(poll_hz)
        self._poll_stop = False
        self._poll_lock = threading.Lock()

        # cache do último snapshot lido do XVF
        # formato: dict com chaves: ts, az_deg, energies, err
        self._poll_last = {"ts": 0.0, "az_deg": None, "energies": None, "err": None}

        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()


    def stop_background_poll(self) -> None:
        """Para a thread de leitura."""
        if hasattr(self, "_poll_thread") and self._poll_thread is not None:
            self._poll_stop = True
            # não dá join bloqueante aqui; thread é daemon


    def _poll_loop(self) -> None:
        period = 1.0 / max(1e-6, float(getattr(self, "_poll_hz", 10.0)))
        while not getattr(self, "_poll_stop", False):
            t0 = time.perf_counter()
            try:
                # Se você quiser voltar a ler DOA também, descomente:
                az_deg = self.read_azimuths_deg()
                energies = self.read_spenergy_values()

                snap = {"ts": time.time(), "az_deg": az_deg, "energies": energies, "err": None}
            except Exception as e:
                snap = {"ts": time.time(), "az_deg": None, "energies": None, "err": str(e)}

            with self._poll_lock:
                self._poll_last = snap

            dt = time.perf_counter() - t0
            time.sleep(max(0.0, period - dt))


    def _get_cached_snapshot(self) -> dict:
        """Snapshot thread-safe do último dado do XVF."""
        if not hasattr(self, "_poll_lock"):
            # ainda não iniciou o background
            return {"ts": 0.0, "az_deg": None, "energies": None, "err": "poll_not_started"}
        with self._poll_lock:
            return dict(self._poll_last)

    # ------------------------------------------------------------------
    # Passo de leitura completo
    # ------------------------------------------------------------------[
    def step(
        self,
        energy_threshold: Optional[float] = None,
        use_auto_threshold: bool = False,
        min_confidence_for_events: float = 0.6,
        delta_deg_for_event: float = 30.0,
        max_age_s: float = 0.35,   # quão “fresco” precisa ser o cache
    ) -> Dict[str, Any]:
        """
        Versão NÃO-BLOQUEANTE:
        - não chama subprocess aqui
        - usa snapshot cacheado pela thread (start_background_poll)
        """

        snap = self._get_cached_snapshot()

        # Sem dados ainda / erro de polling
        if snap.get("err"):
            return {
                "doa_deg": None,
                "smoothed_doa_deg": self._smoothed_doa_deg,
                "confidence": 0.0,
                "energy": 0.0,
                "energy_threshold": energy_threshold if energy_threshold is not None else self.default_energy_threshold,
                "speech_detected": False,
                "events": ["xvf_err"],
                "noise_mean": self._noise_mean,
                "noise_threshold_auto": self._last_auto_threshold,
                "energies": None,
                "err": snap.get("err"),
            }

        # Checa “stale”
        age = time.time() - float(snap.get("ts", 0.0))
        if age > float(max_age_s):
            return {
                "doa_deg": None,
                "smoothed_doa_deg": self._smoothed_doa_deg,
                "confidence": 0.0,
                "energy": 0.0,
                "energy_threshold": energy_threshold if energy_threshold is not None else self.default_energy_threshold,
                "speech_detected": False,
                "events": ["xvf_stale"],
                "noise_mean": self._noise_mean,
                "noise_threshold_auto": self._last_auto_threshold,
                "energies": snap.get("energies"),
                "age_s": age,
            }

        az_deg = snap["az_deg"] or [0.0, 0.0, 0.0, 0.0]
        energies = snap["energies"] or [0.0, 0.0, 0.0, 0.0]

        ang = float(az_deg[-1])  # auto
        doa_deg_auto = ((ang + ANGLE_OFFSET_DEG + 180.0) % 360.0) - 180.0

        energy_auto = float(energies[-1])

        # Atualiza ruído
        self._update_noise_profile(energy_auto)

        # Limiar
        if use_auto_threshold:
            if self._noise_mean is None:
                thr = float(self.default_energy_threshold)
            else:
                thr = float(self._noise_mean) * float(self.auto_threshold_factor)
            self._last_auto_threshold = float(thr)
        else:
            self._last_auto_threshold = None
            thr = float(energy_threshold) if energy_threshold is not None else float(self.default_energy_threshold)

        conf = float(self._compute_confidence(energy_auto, energies, thr))
        speech_detected = (energy_auto >= thr)

        events: List[str] = []
        if speech_detected and conf >= float(min_confidence_for_events):
            if self._last_valid_doa is None:
                events.append("source_appeared")
            else:
                diff = abs((doa_deg_auto - self._last_valid_doa + 180.0) % 360.0 - 180.0)
                if diff > float(delta_deg_for_event):
                    events.append("source_moved")
            self._last_valid_doa = float(doa_deg_auto)
            self._update_smoothing(float(doa_deg_auto))
        else:
            if self._last_valid_doa is not None:
                events.append("source_lost")
                self._last_valid_doa = None

        return {
            "doa_deg": float(doa_deg_auto),
            "smoothed_doa_deg": self._smoothed_doa_deg,
            "confidence": conf,
            "energy": energy_auto,
            "energy_threshold": float(thr),
            "speech_detected": bool(speech_detected),
            "events": events,
            "noise_mean": self._noise_mean,
            "noise_threshold_auto": self._last_auto_threshold,
            "energies": energies,
            "age_s": float(age),
        }

    @staticmethod
    def _find_line(out: str, keyword: str) -> str:
        for l in out.splitlines():
            if keyword in l:
                return l
        raise RuntimeError(f"Não encontrei linha com '{keyword}' no output.")

    # ------------------------------------------------------------------
    # Perfil de ruído
    # ------------------------------------------------------------------
    def _update_noise_profile(self, energy_auto: float) -> None:
        if energy_auto <= 0:
            return
        if energy_auto > self.noise_cutoff:
            return

        self._noise_samples.append(energy_auto)
        if len(self._noise_samples) > 100:
            self._noise_samples.pop(0)

        self._noise_mean = sum(self._noise_samples) / len(self._noise_samples)

    def set_auto_threshold_factor(self, factor: float) -> None:
        if factor <= 0:
            factor = 1.0
        self.auto_threshold_factor = factor

   # ------------------------------------------------------------------
    # Confiabilidade
    # ------------------------------------------------------------------
    def _compute_confidence(
        self,
        energy_auto: float,
        energies: List[float],
        energy_threshold: float,
    ) -> float:
        if not energies:
            return 0.0

        max_e = max(energies)
        second_e = sorted(energies, reverse=True)[1] if len(energies) > 1 else 0.0

        # 1) energia vs limiar
        if energy_threshold <= 0:
            conf_energy = 1.0
        else:
            if energy_auto <= 0:
                conf_energy = 0.0
            else:
                # conf_energy = (energy_auto - 0.5 * energy_threshold) / (1.5 * energy_threshold)
                # conf_energy = max(0.0, min(1.0, conf_energy))
                # Se energia_auto == thr  -> conf_energy ~ 0.4
                # Se energia_auto == 0.5*thr -> ~0.1
                # Se energia_auto == 2*thr   -> ~1.0
                num = energy_auto - 0.3 * energy_threshold
                den = 1.7 * energy_threshold
                conf_energy = num / den if den > 0 else 0.0
                conf_energy = max(0.0, min(1.0, conf_energy))

        # 2) contraste entre beams
        if second_e <= 0:
            ratio = 10.0
        else:
            ratio = max_e / second_e
        conf_ratio = (ratio - 1.0) / 2.0
        conf_ratio = max(0.0, min(1.0, conf_ratio))

        return 0.5 * conf_energy + 0.5 * conf_ratio


    # ------------------------------------------------------------------
    # DOA -> PWM de servo (se quiser usar direto no robô)
    # ------------------------------------------------------------------
    def doa_to_servo_pwm(
        self,
        doa_deg: float,
        center_pwm: int = 1500,
        deg_per_us: float = 0.1,
        max_angle_deg: float = 90.0,
        min_pwm: int = 500,
        max_pwm: int = 2500,
    ) -> int:
        doa_rel = (( 180.0 - doa_deg) % 360.0) - 180.0 # inverter controle
        
        doa_clamped = max(-max_angle_deg, min(max_angle_deg, doa_rel))
        delta_us = doa_clamped / deg_per_us
        pwm = int(center_pwm + delta_us)
        pwm = max(min_pwm, min(max_pwm, pwm))
        return pwm


    def set_default_sink_volume(self,percent: int) -> bool:
        """
        Ajusta o volume do sink padrão via pactl.
        Ex: percent=150 -> 150%
        Retorna True se OK, False se falhar.
        """
        percent = max(0, int(percent))

        try:
            subprocess.run(
                ["pactl", "set-sink-volume", "@DEFAULT_SINK@", f"{percent}%"],
                check=True,
                timeout=2
            )
            return True
        except Exception as e:
            print(f"[pactl] erro ao setar volume: {e}")
            return False

    # ------------------------------------------------------------
    # 3) TESTE COMPLETO: sens máximo + boost stereo + grava 3s + toca + som do sistema
    # ------------------------------------------------------------
    def test_max_sens_and_output(self, record_seconds: float = 3.0) -> Dict[str, Any]:
        """
        Fluxo:
          1) set_sensitivity_level(5)
          2) boost_p2_output_stereo(5)
          3) grava sua fala por 3s em /tmp/xvf_test.wav
          4) reproduz em seguida (aplay)
          5) toca um áudio predefinido do sistema
        """
        rep: Dict[str, Any] = {"steps": []}

        rep["steps"].append(("set_sensitivity_level", self.set_sensitivity_level(5)))
        rep["steps"].append(("boost_p2_output_stereo", self.boost_p2_output_stereo(level=5, force_stereo=True)))

        wav = "/tmp/xvf_test.wav"
        print(f"[TEST] Gravando {record_seconds:.1f}s... fale agora!")
        self.record_wav(wav, seconds=record_seconds, rate=16000, channels=2)

        print("[TEST] Reproduzindo a gravação...")
        self.play_wav(wav)

        print("[TEST] Tocando som predefinido do sistema...")
        self.play_system_sound()

        rep["wav"] = wav
        return rep
    # ------------------------------------------------------------
    # LEDs do XVF3800 (effects + rainbow + DOA indication)
    # ------------------------------------------------------------
    def _clamp(self, v, a, b):
        return a if v < a else b if v > b else v

    def _hex_rgb(self, r: int, g: int, b: int) -> str:
        r = int(self._clamp(r, 0, 255))
        g = int(self._clamp(g, 0, 255))
        b = int(self._clamp(b, 0, 255))
        return f"0x{r:02X}{g:02X}{b:02X}"

    def _rainbow_palette(self) -> Dict[str, str]:
        # cores do arco-íris (nomes PT -> 0xRRGGBB)
        return {
            "vermelho": self._hex_rgb(255, 0, 0),
            "laranja":  self._hex_rgb(255, 127, 0),
            "amarelo":  self._hex_rgb(255, 255, 0),
            "verde":    self._hex_rgb(0, 255, 0),
            "ciano":    self._hex_rgb(0, 255, 255),
            "azul":     self._hex_rgb(0, 0, 255),
            "roxo":     self._hex_rgb(127, 0, 255),
            "rosa":     self._hex_rgb(255, 0, 127),
            "branco":   self._hex_rgb(255, 255, 255),
            "off":      self._hex_rgb(0, 0, 0),
        }

    def _led_write(self, name: str, *vals):
        ok, out = self._write_param(name, *map(str, vals))
        if not ok:
            # não explode o app, só loga
            print(f"[XVF LED] {name} ERR: {out}")

    def leds_off(self):
        """Desliga anel (efeito 0)."""
        # algumas firmwares aceitam led_effect 0 como off, mas garantimos com brightness 0
        self._led_write("led_effect", 0)
        self._led_write("led_brightness", 0)
        # opcional: setar cor 0 também
        self._led_write("led_color", "0x000000")

    def leds_solid(self, color: str = "azul", brightness: int = 255):
        """Tudo ligado na mesma cor (efeito 3)."""
        pal = self._rainbow_palette()
        color_hex = pal.get(color.lower(), color)  # aceita nome PT ou "0xRRGGBB"
        self._led_write("led_effect", 3)           # fixo/steady
        self._led_write("led_color", color_hex)
        self._led_write("led_brightness", int(self._clamp(brightness, 0, 255)))
        self._led_write("led_speed", 1)

    def leds_blink(self, color: str = "vermelho", brightness: int = 255, speed: int = 2):
        """Piscando (efeito 1)."""
        pal = self._rainbow_palette()
        color_hex = pal.get(color.lower(), color)
        # em muitos firmwares, effect=1 é "breath/pulse". Se no seu for blink ok.
        self._led_write("led_effect", 1)
        self._led_write("led_color", color_hex)
        self._led_write("led_brightness", int(self._clamp(brightness, 0, 255)))
        self._led_write("led_speed", int(self._clamp(speed, 1, 10)))

    def leds_rainbow(self, speed: int = 2, brightness: int = 180):
        """Colorido arco-íris animado (efeito 2)."""
        # aqui assumimos que effect=2 no seu firmware é algum modo colorido.
        # se não for, a gente faz fallback por software no método abaixo.
        self._led_write("led_effect", 2)
        self._led_write("led_brightness", int(self._clamp(brightness, 0, 255)))
        self._led_write("led_speed", int(self._clamp(speed, 1, 10)))

    def leds_doa_mode(
        self,
        doa_deg: float,
        confidence: float = 1.0,
        brightness_min: int = 40,
        brightness_max: int = 220,
        speed: int = 2,
    ):
        """
        Indicação DOA (efeito 4):
        - Escolhe uma cor por setor do ângulo (8 setores tipo bússola)
        - Brilho proporcional à confidence
        - Efeito "pulse" leve pra indicar atividade
        """
        # normaliza DOA para [-180,180]
        d = float(doa_deg)
        d = ((d + 180.0) % 360.0) - 180.0

        # mapeia setor (8 direções) -> cor
        # frente (0) = verde; direita = azul; trás = vermelho; esquerda = roxo (exemplo)
        sectors = [
            (-180, -135, "vermelho"),  # trás-esq
            (-135,  -90, "laranja"),   # esq-trás
            ( -90,  -45, "roxo"),      # esquerda
            ( -45,    0, "ciano"),     # frente-esq
            (   0,   45, "verde"),     # frente
            (  45,   90, "azul"),      # direita
            (  90,  135, "rosa"),      # dir-trás
            ( 135,  180, "amarelo"),   # trás
        ]
        color = "branco"
        for a0, a1, c in sectors:
            if d >= a0 and d < a1:
                color = c
                break

        conf = float(self._clamp(confidence, 0.0, 1.0))
        br = int(brightness_min + conf * (brightness_max - brightness_min))
        br = int(self._clamp(br, 0, 255))

        # usa effect=1 (pulse/blink) pra mostrar que "tem fonte"
        self.leds_blink(color=color, brightness=br, speed=speed)

    def set_led_effect(
        self,
        effect: int,
        color: str = "azul",
        speed: int = 2,
        brightness: int = 180,
        doa_deg: Optional[float] = None,
        confidence: float = 1.0,
        rainbow_software_fallback: bool = True,
    ):
        """
        Dispatcher único:
          0 = off
          1 = piscando (na cor)
          2 = colorido (arco-íris)
          3 = solid (mesma cor)
          4 = DOA indication

        color: nome PT (vermelho/verde/azul/...) ou "0xRRGGBB"
        """
        eff = int(effect)

        if eff == 0:
            self.leds_off()
            return

        if eff == 1:
            self.leds_blink(color=color, brightness=brightness, speed=speed)
            return

        if eff == 2:
            # tenta o effect nativo primeiro
            self.leds_rainbow(speed=speed, brightness=brightness)
            return

        if eff == 3:
            if color == "off":
                self._led_write("led_effect", 4)
            else:
                self.leds_solid(color=color, brightness=brightness)
            return

        if eff == 4:
            self._led_write("led_effect", 4)

            return

        # default
        self.leds_off()


if __name__ == "__main__":

    from xvf3800_doa_reader import XVF3800DoaReader, XVF_HOST_PATH

    reader = XVF3800DoaReader(xvf_host_path=XVF_HOST_PATH)
    reader.set_sensitivity_level(5)
    reader.boost_p2_output_stereo(level=5, force_stereo=True)
    reader.test_max_sens_and_output(record_seconds=3.0)

