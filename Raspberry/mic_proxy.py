#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Raspi ROBOT - mic_proxy.py (KWS estilo Alexa + híbrido online/offline)

PIPELINE:
1) Captura contínua (sounddevice) + VAD/energy do XVF3800 para segmentar utterances
2) KWS streaming (selecionável): openWakeWord (hey_jarvis) OU Porcupine (Picovoice .ppn "Raspe")
3) Ao acordar:
   - liga LED branco (PUB comando)
   - responde com fala curta (opcional)
   - abre janela WAKE_WORD_TIMEOUT para receber comando/pergunta
4) Ao expirar:
   - apaga LED
5) Processamento pesado (OpenAI STT / ZMQ / etc) em worker thread para evitar overflow

Requisitos:
  pip install sounddevice "numpy<2"
  # Para openWakeWord:
  pip install openwakeword tflite-runtime
  # Para Porcupine:
  pip install pvporcupine

Seleção do KWS na inicialização (env):
  export KWS_BACKEND=openwakeword   # (padrão) -> hey_jarvis
  export KWS_BACKEND=porcupine      # -> Raspe .ppn

Porcupine exige AccessKey via env (NÃO hardcode):
  export PICO_ACCESS_KEY="SUA_KEY_AQUI"
"""

import os
os.environ["ORT_LOGGING_LEVEL"] = "3"
os.environ["CPUINFO_LOG_LEVEL"] = "error"
os.environ["TF_CPP_MIN_LOG_LEVEL"] = "2"

import io
import wave
import time
import math
import re
import zlib
import signal
import subprocess
import threading
import queue
import socket
from collections import deque
from difflib import SequenceMatcher
from typing import Optional, Tuple, List

import numpy as np
import zmq
import msgpack

try:
    import sounddevice as sd
except ImportError:
    raise RuntimeError("pip install sounddevice")

# OpenAI (somente quando ONLINE)
try:
    from openai import OpenAI
    _OPENAI_AVAILABLE = True
except Exception:
    _OPENAI_AVAILABLE = False

# KWS openWakeWord
try:
    from openwakeword.model import Model as OWWModel
    _OWW_AVAILABLE = True
except Exception:
    _OWW_AVAILABLE = False

# KWS Porcupine (Picovoice)
try:
    import pvporcupine
    _PORCUPINE_AVAILABLE = True
except Exception:
    _PORCUPINE_AVAILABLE = False


# -------- config do projeto --------
from app_config import calconfig
cfg = calconfig.load_config()

# ========================================
# CONFIGURAÇÃO
# ========================================
AUDIO_RATE = 16000
FRAME_SAMPLES = 960           # 60ms
CHANNELS = 1

SILENCE_TIMEOUT = 1.5
MIN_UTTERANCE_SEC = 0.5
MAX_UTTERANCE_SEC = 10.0

PUB_PC_PORT = 6000
ROBOT_PULL_PORT = 5557

WAKE_WORD_TIMEOUT = 7.0
MIN_SIMILARITY = 0.6

SPEAKER_DOA_CENTER = 190.0
SPEAKER_DOA_TOLERANCE = 0.0
ENABLE_SPEAKER_REJECTION = True

PRINT_DEBUG = False
PREROLL_MS = 600

XVF_HOST_PATH = "/home/pi/FaceDetect/reSpeaker_XVF3800_USB_4MIC_ARRAY-master/host_control/rpi_64bit/xvf_host"

# OpenAI STT
OPENAI_STT_MODEL = os.getenv("OPENAI_STT_MODEL", "gpt-4o-mini-transcribe")
OPENAI_STT_LANGUAGE = "pt"
ONLINE_CHECK_CACHE_S = 5.0
LLM_MODEL = os.getenv("LLM_MODEL", "gpt-4o-mini")

# ========================================
# KWS: SELEÇÃO DE BACKEND
# ========================================
KWS_ENABLED = True

KWS_BACKEND = "both"
# valores: "openwakeword", "porcupine", "both"

# ---- openWakeWord (hey_rasp) ----
from openwakeword.model import Model

OWW_THRESHOLD = 0.60
OWW_HOLD_SEC = 1.0
OWW_NUM_THREADS = 1

# ---- Porcupine (Picovoice) - Raspe ----
PICO_ACCESS_KEY = "RrZVq+aa7VopXqOD24GwCUxJDKpwdKAwW4QxAPjum7rYPW0CImow0A=="
PICO_KEYWORD_PATHS = [
    "/home/pi/RaspBot_V1.1/models/picovoice/Raspe_pt_raspberry-pi_v4_0_0.ppn"
]
PICO_MODEL_PATH = "/home/pi/RaspBot_V1.1/models/picovoice/porcupine_params_pt.pv"
PICO_SENSITIVITY =  "0.6"
PICO_HOLD_SEC = float(os.getenv("PICO_HOLD_SEC", "1.0"))

# Anti “renovar wake” em sequência (evita ficar estendendo timeout com o mesmo trigger)
KWS_RENEW_MIN_SEC = 0.8

COMANDOS_BASE = {
  # =========================
  # MOVIMENTO BÁSICO
  # =========================
  "frente": {
    "cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 15.0, "w_rps": 0.0}},
    "response": "Bora! Indo pra frente!",
    "aliases": ["andar", "vai", "ir", "pra frente", "avancar", "avança", "forward"]
  },
  "tras": {
    "cmd_v2": {"type": "joy_move", "payload": {"v_cmps": -10.0, "w_rps": 0.0}},
    "response": "Beleza, ré!",
    "aliases": ["ré", "re", "voltar", "pra tras", "para tras", "back", "backward"]
  },
  "parar": {
    "cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 0.0, "w_rps": 0.0}},
    "response": "Ok! Parando!",
    "aliases": ["stop", "para", "pare", "freia", "quieto", "congela"]
  },

  # =========================
  # VIRAR (v>0 e ω com sinal)
  # Convenção: ω>0 = direita, ω<0 = esquerda (como você pediu)
  # =========================
  "virar_direita": {
    "cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 12.0, "w_rps": +1.0}},
    "response": "Virando à direita!",
    "aliases": ["direita", "vira direita", "pra direita", "turn right"]
  },
  "virar_esquerda": {
    "cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 12.0, "w_rps": -1.0}},
    "response": "Virando à esquerda!",
    "aliases": ["esquerda", "vira esquerda", "pra esquerda", "turn left"]
  },

  # =========================
  # GIRAR NO LUGAR (v=0)
  # ω>0 direita, ω<0 esquerda
  # =========================
  "girar_direita": {
    "cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 0.0, "w_rps": +1.2}},
    "response": "Girando à direita!",
    "aliases": ["gira direita", "rodar direita", "spin right"]
  },
  "girar_esquerda": {
    "cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 0.0, "w_rps": -1.2}},
    "response": "Girando à esquerda!",
    "aliases": ["gira esquerda", "rodar esquerda", "spin left"]
  },

  # =========================
  # BEEP / SOM
  # (robot_server já tem type=="sound" com pattern)
  # =========================
  "beep": {
    "cmd_v2": {"type": "sound", "payload": {"pattern": "beep"}},
    "response": "Bip!",
    "aliases": ["bip", "apita", "som", "beep"]
  },
  "som_ok": {
    "cmd_v2": {"type": "sound", "payload": {"pattern": "ok"}},
    "response": "",
    "aliases": ["ok", "confirmar", "som ok", "bip duplo"]
  },
  "som_erro": {
    "cmd_v2": {"type": "sound", "payload": {"pattern": "erro"}},
    "response": "",
    "aliases": ["erro", "som erro", "alarme"]
  },

  # =========================
  # LED
  # (robot_server trata type=="led" com payload {"color":...})
  # =========================
  "led_branco": {
    "cmd_v2": {"type": "led", "payload": {"color": "Branco"}},
    "response": "Luz ligada!",
    "aliases": ["luz", "liga luz", "acende", "branco", "white led"]
  },
  "led_off": {
    "cmd_v2": {"type": "led", "payload": {"color": "Off"}},
    "response": "Luz apagada!",
    "aliases": ["apaga", "desliga luz", "luz off", "off"]
  },
  "led_vermelho": {
    "cmd_v2": {"type": "led", "payload": {"color": "Vermelho"}},
    "response": "LED vermelho!",
    "aliases": ["vermelho", "led vermelho", "red"]
  },
  "led_verde": {
    "cmd_v2": {"type": "led", "payload": {"color": "Verde"}},
    "response": "LED verde!",
    "aliases": ["verde", "led verde", "green"]
  },
  "led_azul": {
    "cmd_v2": {"type": "led", "payload": {"color": "Azul"}},
    "response": "LED azul!",
    "aliases": ["azul", "led azul", "blue"]
  },

  # =========================
  # STATUS
  # (robot_server hoje não tem handler "status.query" no apply_command,
  # então é melhor mandar como voice action simples ou tratar no server depois.
  # Mantive como "legacy.raw" para você implementar quando quiser.)
  # =========================
  "bateria": {
    "cmd_v2": {"type": "status.query", "payload": {"action": "battery"}},
    "response": "Deixa eu ver a bateria...",
    "aliases": ["bateria", "carga", "nivel da bateria", "quanto tem de bateria"]
  },
  "status": {
    "cmd_v2": {"type": "status.query", "payload": {"action": "status"}},
    "response": "Checando status...",
    "aliases": ["status", "como voce esta", "diagnostico"]
  },

  # =========================
  # CABEÇA / CAMERA (PAN/TILT)
  # Aqui eu sugiro types novos simples: "servo.pan", "servo.tilt", "servo.center"
  # -> Você precisaria adicionar esses cases no apply_command do robot_server.
  # Se você já prefere outro type, eu adapto.
  # =========================
  "cabeca_centro": {
    "cmd_v2": {"type": "servo.center", "payload": {}},
    "response": "Centralizando a cabeça!",
    "aliases": ["centro", "centraliza", "olha reto", "cabeca centro"]
  },
  "pan_esquerda": {
    "cmd_v2": {"type": "servo.pan", "payload": {"delta": -120}},
    "response": "Olhando pra esquerda!",
    "aliases": ["olha esquerda", "pan esquerda", "esquerda camera"]
  },
  "pan_direita": {
    "cmd_v2": {"type": "servo.pan", "payload": {"delta": +120}},
    "response": "Olhando pra direita!",
    "aliases": ["olha direita", "pan direita", "direita camera"]
  },
  "pan_frente": {
    "cmd_v2": {"type": "servo.pan", "payload": {"to": "center"}},
    "response": "Voltando pro centro!",
    "aliases": ["olha frente", "pra frente camera", "pan centro"]
  },
  "tilt_cima": {
    "cmd_v2": {"type": "servo.tilt", "payload": {"delta": -100}},
    "response": "Olhando pra cima!",
    "aliases": ["olha cima", "sobe camera", "tilt cima"]
  },
  "tilt_baixo": {
    "cmd_v2": {"type": "servo.tilt", "payload": {"delta": +120}},
    "response": "Olhando pra baixo!",
    "aliases": ["olha baixo", "desce camera", "tilt baixo"]
  },

  # =========================
  # ANIMAÇÕES (balançar cabeça)
  # Sugestão: type "servo.gesture" com nome
  # =========================
  "balancar_sim": {
    "cmd_v2": {"type": "servo.gesture", "payload": {"name": "nod_yes", "times": 2}},
    "response": "Sim!",
    "aliases": ["sim", "concorda", "faz sim", "yes"]
  },
  "balancar_nao": {
    "cmd_v2": {"type": "servo.gesture", "payload": {"name": "shake_no", "times": 2}},
    "response": "Não!",
    "aliases": ["nao", "não", "nega", "faz nao", "no"]
  },

  # =========================
  # SCAN / EXPLORAR
  # (robot_server já tem toggle_scan / toggle_explore)
  # =========================
  "scan": {
    "cmd_v2": {"type": "toggle_scan", "payload": {}},
    "response": "Iniciando varredura!",
    "aliases": ["scan", "varrer", "varredura", "procura"]
  },
  "explorar": {
    "cmd_v2": {"type": "toggle_explore", "payload": {}},
    "response": "Modo exploração alternado!",
    "aliases": ["explorar", "exploracao", "exploração", "autonomo", "autônomo"]
  },

  # =========================
  # EMERGÊNCIA
  # =========================
  "shutdown": {
    "cmd_v2": {"type": "shutdown", "payload": {}},
    "response": "Desligando o sistema.",
    "aliases": ["desligar", "shutdown", "encerra", "fecha tudo"]
  },
}
_WAKE_ALIASES = [
    "raspi",
    "haspi",
    "haski",
    "rafi",
    "hasti",
    "haste",
    "hey raspi",
    "ei raspi",
    "ok raspi",
    "hey jarvis",
    "ok jarvis",
    "jarvis",
    "raspe",
]

# =========================
# Configs (topo do arquivo)
# =========================
WAKE_CUT_SEC = 1.0          # corte do início após wake (1.0 a 2.0s)
MIN_KEEP_SEC = 0.25         # mínimo de áudio útil (depois do corte) pra enviar ao LLM
BYTES_PER_SAMPLE = 2        # PCM16 mono
WAKE_CUT_VALID_WINDOW_SEC = 1.5

# Anti-duplicação de áudio (Raspberry -> PC)
AUDIO_DUP_QUEUE_WINDOW_S = float(os.getenv("AUDIO_DUP_QUEUE_WINDOW_S", "1.2"))
AUDIO_DUP_WORKER_WINDOW_S = float(os.getenv("AUDIO_DUP_WORKER_WINDOW_S", "2.0"))
AUDIO_DUP_FP_THRESHOLD = float(os.getenv("AUDIO_DUP_FP_THRESHOLD", "0.025"))


# ========================================
# HELPERS
# ========================================
import tempfile
# captura [LED:Branco] ou [PARAR] ou [MOVER:frente,15]
CMD_RE = re.compile(r"\[([A-Z_]+)(?::([^\]]+))?\]")

def legacy_cmds_to_v2(commands: List[str]) -> List[dict]:
    out = []
    for c in commands:
        s = (c or "").strip()
        if not s:
            continue

        # "PARAR" (sem :)
        if ":" not in s:
            if s.upper() in ("PARAR", "STOP"):
                out.append({"type": "move.stop", "payload": {}})
            else:
                out.append({"type": "legacy.raw", "payload": {"command": s}})
            continue

        name, rest = s.split(":", 1)
        name_u = name.strip().upper()
        params = [p.strip() for p in rest.split(",")] if rest.strip() else []

        if name_u == "MOVER":
            direcao = (params[0].lower() if len(params) > 0 else "frente")
            speed = float(params[1]) if len(params) > 1 and params[1] else 15.0
            if direcao == "frente":
                out.append({"type": "move.drive", "payload": {"cmps": +speed}})
            elif direcao in ("tras", "trás"):
                out.append({"type": "move.drive", "payload": {"cmps": -speed}})
            elif direcao == "esquerda":
                out.append({"type": "move.arc", "payload": {"cmps": +speed, "turn": "left"}})
            elif direcao == "direita":
                out.append({"type": "move.arc", "payload": +{"cmps": +speed, "turn": "right"}})
            elif direcao == "parar":
                out.append({"type": "move.stop", "payload": {}})
            else:
                out.append({"type": "legacy.raw", "payload": {"command": s}})

        elif name_u == "RODAR":
            direcao = (params[0].lower() if len(params) > 0 else "direita")
            omega = float(params[1]) if len(params) > 1 and params[1] else None
            p = {"dir": direcao}
            if omega is not None:
                p["rps"] = omega
            out.append({"type": "move.turn", "payload": p})

        elif name_u == "LED":
            color = params[0] if params else "Off"
            out.append({"type": "led.set", "payload": {"color": str(color)}})

        elif name_u == "SOM":
            acao = (params[0].lower() if params else "beep")
            if acao == "beep":
                out.append({"type": "sound.beep", "payload": {"freq": 1200, "dur": 0.09}})
            else:
                out.append({"type": "sound.play", "payload": {"name": acao}})

        elif name_u == "STATUS":
            what = (params[0].lower() if params else "")
            if what == "bateria":
                out.append({"type": "status.query", "payload": {"what": "battery"}})
            else:
                out.append({"type": "status.query", "payload": {"what": what or "unknown"}})

        else:
            out.append({"type": "legacy.raw", "payload": {"command": s}})

    return out

def extract_commands_and_clean_text(text: str) -> Tuple[List[str], str]:
    """
    Retorna:
      - commands: lista no formato "CMD:args" ou "CMD"
      - clean_text: texto sem os [ ... ]
    """
    commands = []
    def repl(match):
        cmd = match.group(1) or ""
        args = match.group(2)
        if args is not None and str(args).strip():
            commands.append(f"{cmd}:{args.strip()}")
        else:
            commands.append(cmd)
        return ""  # remove do texto

    clean = CMD_RE.sub(repl, text)
    # limpeza leve de espaços
    clean = re.sub(r"\s{2,}", " ", clean).strip()
    # remove pontuação sobrando no começo/fim
    clean = clean.strip(" -–—,.;:")
    return commands, clean

def play_wav_bytes_aplay(wav_bytes: bytes, device: str | None = None):
    """
    Reproduz wav_bytes (WAV RIFF) usando aplay.
    device: opcional, ex: "plughw:2,0" ou "default"
    """
    with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
        f.write(wav_bytes)
        path = f.name

    try:
        cmd = ["aplay", "-q"]
        if device:
            cmd += ["-D", device]
        cmd.append(path)
        subprocess.run(cmd, check=False)
    finally:
        try:
            os.remove(path)
        except Exception:
            pass

def debug_play_block_float32(b: np.ndarray, sr: int = 16000):
    # b: float32 mono, esperado em [-1..1]
    b = np.asarray(b, dtype=np.float32)
    if b.ndim != 1:
        b = b.reshape(-1)

    # limita e converte para int16
    x_i16 = np.int16(np.clip(b, -1.0, 1.0) * 32767.0)
    wav = _int16_to_wav_bytes(x_i16, sr)  # sua função que gera WAV bytes
    play_wav_bytes_aplay(wav)

def trim_wav_head_seconds(wav_bytes: bytes, trim_sec: float) -> bytes:
    if trim_sec <= 0:
        return wav_bytes
    bio = io.BytesIO(wav_bytes)
    with wave.open(bio, "rb") as wf:
        nchan = wf.getnchannels()
        sr = wf.getframerate()
        sw = wf.getsampwidth()
        nframes = wf.getnframes()
        audio = wf.readframes(nframes)

    bytes_per_frame = nchan * sw
    trim_frames = int(trim_sec * sr)
    trim_bytes = trim_frames * bytes_per_frame
    if trim_bytes >= len(audio):
        # tudo cortado
        new_audio = b""
    else:
        new_audio = audio[trim_bytes:]

    out = io.BytesIO()
    with wave.open(out, "wb") as wf2:
        wf2.setnchannels(nchan)
        wf2.setsampwidth(sw)
        wf2.setframerate(sr)
        wf2.writeframes(new_audio)
    return out.getvalue()

def calcular_similaridade(a: str, b: str) -> float:
    return SequenceMatcher(None, (a or "").lower(), (b or "").lower()).ratio()

def _safe_text(t: str) -> str:
    """Normaliza espaços e remove espaços nas bordas."""
    return re.sub(r"\s+", " ", (t or "")).strip()
   
def encontrar_comando_similar(texto_falado: str, min_similarity: float = MIN_SIMILARITY):
    t = _safe_text((texto_falado or "").lower())
    if not t:
        return (None, None, 0.0)

    palavras = t.split()

    def _cands(comando_base, info):
        out = [str(comando_base)]
        for a in info.get("aliases", []) or []:
            if a:
                out.append(str(a))
        seen = set()
        norm = []
        for s in out:
            s2 = _safe_text(str(s).lower())
            if s2 and s2 not in seen:
                seen.add(s2)
                norm.append(s2)
        return norm

    melhor_key, melhor_info, melhor_score = None, None, 0.0

    for key, info in COMANDOS_BASE.items():
        for cand in _cands(key, info):
            sim = calcular_similaridade(t, cand)
            if len(cand) <= 4 and len(t) >= 8:
                sim -= 0.05
            if sim > melhor_score:
                melhor_key, melhor_info, melhor_score = key, info, sim

    if len(palavras) >= 2:
        bigramas = [" ".join(palavras[i:i+2]) for i in range(len(palavras)-1)]
        for key, info in COMANDOS_BASE.items():
            for cand in _cands(key, info):
                if " " not in cand:
                    continue
                for bg in bigramas:
                    sim = calcular_similaridade(bg, cand)
                    if sim > melhor_score:
                        melhor_key, melhor_info, melhor_score = key, info, sim

    token_threshold = min(0.92, max(min_similarity + 0.10, 0.85))
    for key, info in COMANDOS_BASE.items():
        for cand in _cands(key, info):
            if " " in cand:
                continue
            for p in palavras:
                if len(p) < 4:
                    continue
                sim = calcular_similaridade(p, cand)
                if len(p) <= 4 and len(cand) <= 4 and p != cand:
                    sim -= 0.08
                if sim > melhor_score and sim >= token_threshold:
                    melhor_key, melhor_info, melhor_score = key, info, sim

    if melhor_score >= min_similarity:
        return (melhor_key, melhor_info, float(melhor_score))
    return (None, None, 0.0)

def wav_bytes_quality_gate(wav_bytes: bytes,
                           min_rms_dbfs: float = -40.0,
                           max_clip_pct: float = 0.2,
                           min_duration_s: float = 0.4):
    with wave.open(io.BytesIO(wav_bytes), "rb") as wf:
        sr = wf.getframerate()
        ch = wf.getnchannels()
        n = wf.getnframes()
        pcm = wf.readframes(n)

    if n <= 0:
        return False, {"reason": "empty"}

    x = np.frombuffer(pcm, dtype=np.int16).astype(np.float32) / 32768.0
    if ch > 1:
        x = x.reshape(-1, ch)[:, 0]

    dur = n / float(sr)
    if dur < min_duration_s:
        return False, {"reason": "too_short", "dur": dur}

    rms = float(np.sqrt(np.mean(x * x)) + 1e-12)
    rms_db = 20.0 * math.log10(rms)
    clip_pct = 100.0 * float(np.mean(np.abs(x) >= 0.999))

    ok = (rms_db >= min_rms_dbfs) and (clip_pct <= max_clip_pct)
    return ok, {"dur": dur, "rms_dbfs": rms_db, "clip_pct": clip_pct}

def _wav_bytes_to_int16_mono(wav_bytes: bytes):
    with wave.open(io.BytesIO(wav_bytes), "rb") as wf:
        ch = wf.getnchannels()
        sr = wf.getframerate()
        sw = wf.getsampwidth()
        n  = wf.getnframes()
        raw = wf.readframes(n)

    if sw != 2:
        raise ValueError(f"Esperado WAV 16-bit PCM. Veio sampwidth={sw}.")

    x = np.frombuffer(raw, dtype=np.int16)
    if ch > 1:
        x = x.reshape(-1, ch)[:, 0]
    return x, sr

def _preprocess_for_asr(x_int16: np.ndarray, target_rms_dbfs: float = -23.0, max_gain_db: float = 30.0):
    x = x_int16.astype(np.float32)
    x -= np.mean(x)
    rms = np.sqrt(np.mean(x * x) + 1e-12)
    rms_dbfs = 20.0 * np.log10(rms / 32768.0 + 1e-12)
    gain_db = float(np.clip(target_rms_dbfs - rms_dbfs, -6.0, max_gain_db))
    g = 10.0 ** (gain_db / 20.0)
    x *= g
    peak = np.max(np.abs(x)) + 1e-12
    if peak > 30000:
        x *= (30000.0 / peak)
    x = np.clip(x, -32768, 32767).astype(np.int16)
    return x, gain_db, rms_dbfs

def _int16_to_wav_bytes(x_int16: np.ndarray, sr: int = AUDIO_RATE) -> bytes:
    x_int16 = np.asarray(x_int16, dtype=np.int16)
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sr)
        wf.writeframes(x_int16.tobytes())
    return buf.getvalue()

def _wav_fingerprint(wav_bytes: bytes, bins: int = 128) -> Optional[np.ndarray]:
    """
    Fingerprint simples e barato para detectar áudio quase idêntico.
    Retorna vetor normalizado (abs envelope) com tamanho fixo.
    """
    try:
        x_i16, _ = _wav_bytes_to_int16_mono(wav_bytes)
    except Exception:
        return None

    if x_i16 is None or len(x_i16) < 64:
        return None

    x = x_i16.astype(np.float32)
    x = np.abs(x)
    peak = float(np.max(x) + 1e-9)
    x = x / peak

    idx = np.linspace(0, len(x) - 1, int(bins)).astype(np.int32)
    fp = x[idx]
    return fp

def _fp_distance(a: Optional[np.ndarray], b: Optional[np.ndarray]) -> float:
    if a is None or b is None:
        return 1.0
    if a.shape != b.shape:
        return 1.0
    return float(np.mean(np.abs(a - b)))

def is_internet_online(timeout_s: float = 1.0) -> bool:
    """
    Checa conectividade real com a internet.
    - DNS resolve (1.1.1.1 é IP, então DNS é opcional, mas checamos hostname também)
    - Conexão TCP em 1.1.1.1:53 (Cloudflare DNS)
    """
    try:
        # 1) resolve um hostname (pega falhas de DNS/captive portal)
        socket.getaddrinfo("one.one.one.one", 443, type=socket.SOCK_STREAM)

        # 2) tenta abrir TCP rápido (sem mexer em defaulttimeout global)
        with socket.create_connection(("1.1.1.1", 53), timeout=timeout_s):
            pass

        return True
    except Exception:
        return False

# --- debounce simples (evita repetir mesma frase em sequência) ---
_DEBOUNCE_LAST = {"t": 0.0, "txt": ""}

def debounce_text(text: str, window_s: float = 2.0) -> bool:
    """
    Retorna True se 'text' repetiu dentro de window_s.
    """
    now = time.time()
    txt = (text or "").strip().lower()
    if not txt:
        return True
    if txt == _DEBOUNCE_LAST["txt"] and (now - _DEBOUNCE_LAST["t"]) <= float(window_s):
        _DEBOUNCE_LAST["t"] = now
        return True
    _DEBOUNCE_LAST["txt"] = txt
    _DEBOUNCE_LAST["t"] = now
    return False


def should_call_llm(text: str) -> bool:
    """
    Gate barato para NÃO chamar LLM à toa.
    True = parece comando/pergunta útil.
    """
    t = (text or "").strip()
    if not t:
        return False

    tl = t.lower()

    # muito curto geralmente é ruído
    if len(tl) < 3:
        return False

    # só pontuação / lixo
    if re.fullmatch(r"[\W_]+", tl):
        return False

    # se tiver formato de pergunta ou intenção (PT/EN)
    if any(ch in tl for ch in ["?", " como ", " o que ", " por que ", " pq ", " qual ", " onde ", " quando ",
                               " me diga", " explica", " explique", " ajuda", " pode ", " consegue ", " quero ", " faça "]):
        return True

    # 2+ palavras tende a ser válido
    if len(tl.split()) >= 2:
        return True

    # uma palavra única: só se for algo “forte”
    if tl in {"sim", "não", "nao", "ok", "certo", "pare", "para", "volta", "frente", "trás", "tras"}:
        return True

    return False


# ========================================
# KWS BACKENDS (openWakeWord / Porcupine)
# ========================================
class KWSBase:
    def process_block(self, audio_f32: np.ndarray, sr: int) -> tuple[bool, dict]:
        raise NotImplementedError
    def close(self):
        pass

class KWSBothBackend(KWSBase):
    """
    Roda openWakeWord e Porcupine ao mesmo tempo.
    Dispara wake se QUALQUER um disparar.
    """
    def __init__(self, oww_backend: Optional[KWSBase], pico_backend: Optional[KWSBase],
                 renew_min_sec: float = 0.8):
        self.oww = oww_backend
        self.pico = pico_backend
        self.renew_min_sec = float(renew_min_sec)

    def close(self):
        for b in (self.oww, self.pico):
            try:
                if b is not None:
                    b.close()
            except Exception:
                pass

    def process_block(self, audio_f32: np.ndarray, sr: int) -> tuple[bool, dict]:
        fired_any = False
        info_out = {"backend": "both", "fired": []}

        if self.oww is not None:
            f1, i1 = self.oww.process_block(audio_f32, sr)
            if f1:
                fired_any = True
                info_out["fired"].append({"backend": "openwakeword", "info": i1})
            else:
                # opcional: manter scores p/ debug
                info_out["oww_scores"] = i1

        if self.pico is not None:
            f2, i2 = self.pico.process_block(audio_f32, sr)
            if f2:
                fired_any = True
                info_out["fired"].append({"backend": "porcupine", "info": i2})
            else:
                info_out["pico_info"] = i2

        return fired_any, info_out
class KWSOpenWakeWordBackend(KWSBase):
    def __init__(
        self,
        wakeword_models=None,
        threshold=0.70,
        hold_sec=1.0,
        inference_framework="tflite",
    ):
        if not _OWW_AVAILABLE:
            raise RuntimeError("openWakeWord não disponível. Rode: pip install openwakeword")

        if wakeword_models is None:
            wakeword_models = ["hey_rhasspy"]

        if isinstance(wakeword_models, str):
            wakeword_models = [wakeword_models]

        if not wakeword_models:
            raise RuntimeError("KWSOpenWakeWordBackend: wakeword_models vazio.")

        self.wakeword_models = list(wakeword_models)
        self.threshold = float(threshold)
        self.hold_sec = float(hold_sec)
        self.inference_framework = str(inference_framework)
        self._last_fire = 0.0

        try:
            self.model = OWWModel(
                wakeword_models=self.wakeword_models,
                inference_framework=self.inference_framework,
            )
        except TypeError:
            # fallback para versões diferentes da API
            self.model = OWWModel(
                wakeword_models=self.wakeword_models,
            )

        print(
            f"[KWS][OWW] init ok | models={self.wakeword_models} "
            f"| thr={self.threshold:.2f} | hold={self.hold_sec:.2f}s"
        )

    def process_block(self, audio_f32: np.ndarray, sr: int) -> tuple[bool, dict]:
        if audio_f32 is None:
            return (False, {})

        if sr != 16000:
            return (False, {})

        try:
            x = np.asarray(audio_f32, dtype=np.float32).reshape(-1)
        except Exception:
            return (False, {})

        if x.size == 0:
            return (False, {})

        x16 = (np.clip(x, -1.0, 1.0) * 32767.0).astype(np.int16)

        try:
            scores = self.model.predict(x16)
            if scores is None:
                scores = {}
        except Exception as e:
            print(f"[KWS][OWW] predict error: {e}")
            return (False, {})

        now = time.time()
        if (now - self._last_fire) < self.hold_sec:
            return (False, scores)

        fired = False
        best_name = None
        best_score = -1.0

        for name, val in scores.items():
            try:
                score = float(val)
            except Exception:
                continue

            if score > best_score:
                best_score = score
                best_name = name

            if score >= self.threshold:
                fired = True

        if fired:
            self._last_fire = now
            dbg = dict(scores)
            dbg["_fired_model"] = best_name
            dbg["_fired_score"] = best_score
            return (True, dbg)

        return (False, scores)

class KWSPorcupineBackend(KWSBase):
    """
    Porcupine precisa de frames de tamanho fixo (porcupine.frame_length).
    Como seu áudio vem em blocos (FRAME_SAMPLES), acumulamos em buffer e processamos em janelas exatas.
    """
    def __init__(self, access_key: str, keyword_paths: list[str], model_path: str,
                 sensitivity: float = 0.65, hold_sec: float = 1.0):
        if not _PORCUPINE_AVAILABLE:
            raise RuntimeError("pvporcupine não disponível. Rode: pip install pvporcupine")
        if not access_key:
            raise RuntimeError("PICO_ACCESS_KEY vazio. Exporte: export PICO_ACCESS_KEY='...'")
        if not keyword_paths:
            raise RuntimeError("PICO_KEYWORD_PATHS vazio.")

        self.porcupine = pvporcupine.create(
            access_key=access_key,
            keyword_paths=keyword_paths,
            model_path=model_path,
            sensitivities=[float(sensitivity)] * len(keyword_paths),
        )
        self.frame_length = int(self.porcupine.frame_length)
        self.hold_sec = float(hold_sec)
        self._last_fire = 0.0
        self._buf = np.zeros(0, dtype=np.int16)

    def close(self):
        try:
            self.porcupine.delete()
        except Exception:
            pass

    def process_block(self, audio_f32: np.ndarray, sr: int) -> tuple[bool, dict]:
        if sr != 16000:
            return (False, {})

        x16 = (np.clip(audio_f32, -1.0, 1.0) * 32767.0).astype(np.int16)
        if x16.ndim > 1:
            x16 = x16[:, 0]
        self._buf = np.concatenate([self._buf, x16])

        details = {"backend": "porcupine", "keyword_index": -1}
        now = time.time()

        # Sempre consome frames para não acumular infinito
        def _consume_until_fire(allow_fire: bool) -> bool:
            fired_local = False
            while self._buf.size >= self.frame_length:
                frame = self._buf[:self.frame_length]
                self._buf = self._buf[self.frame_length:]
                k = self.porcupine.process(frame.tolist())
                if allow_fire and k >= 0:
                    details["keyword_index"] = int(k)
                    fired_local = True
                    break
            return fired_local

        if (now - self._last_fire) < self.hold_sec:
            _consume_until_fire(False)
            return (False, details)

        fired = _consume_until_fire(True)
        if fired:
            self._last_fire = now
        return (fired, details)

# ========================================
# AudioStream
# ========================================
class AudioStream:
    def __init__(self, samplerate=AUDIO_RATE, channels=1, blocksize=FRAME_SAMPLES,
                 device=None, queue_max=120, force_mono=True):
        self.samplerate = int(samplerate)
        self.channels = int(channels)
        self.blocksize = int(blocksize)
        self.device = device
        self.force_mono = bool(force_mono)

        self.queue = queue.Queue(maxsize=int(queue_max))
        self.stream = None
        self._lock = threading.Lock()
        self._running = False
        self._dropped = 0
        self._device_index = None
        self._overflows = 0

    def find_xvf3800_device(self):
        devices = sd.query_devices()
        for idx, dev in enumerate(devices):
            name = (dev.get("name") or "").lower()
            if ("xvf3800" in name) or ("respeaker" in name) or ("4-mic" in name):
                if dev.get("max_input_channels", 0) >= 1:
                    return idx
        return None

    def _callback(self, indata, frames, time_info, status):
        if status:
            s = str(status).lower()
            if "overflow" in s:
                self._overflows += 1
            if PRINT_DEBUG:
                print(f"[AudioStream] status: {status}")
        if not self._running:
            return
        try:
            x = indata
            if x.ndim == 1:
                x = x.reshape(-1, 1)
            if x.shape[1] > 1:
                x = x[:, 0:1]
            x = x.astype(np.float32, copy=False)

            if self.queue.full():
                try:
                    self.queue.get_nowait()
                    self._dropped += 1
                except queue.Empty:
                    pass
            self.queue.put_nowait(x.copy())
        except Exception:
            pass

    def start(self):
        with self._lock:
            if self.stream is not None:
                return
            if self.device is None:
                idx = self.find_xvf3800_device()
                self._device_index = idx if idx is not None else sd.default.device[0]
            else:
                self._device_index = int(self.device)
            dev_info = sd.query_devices(self._device_index)
            print(f"[AudioStream] Usando device {self._device_index}: {dev_info['name']}")

            self._running = True
            self._dropped = 0
            self._overflows = 0
            self.flush()

            self.stream = sd.InputStream(
                samplerate=self.samplerate,
                channels=1,
                blocksize=self.blocksize,
                dtype="float32",
                callback=self._callback,
                device=self._device_index,
                latency="high",
            )
            self.stream.start()
            if PRINT_DEBUG:
                ms = self.blocksize / self.samplerate * 1000.0
                print(f"[AudioStream] ✓ Iniciado: {self.samplerate}Hz, block={self.blocksize} ({ms:.0f}ms)")

    def stop(self):
        with self._lock:
            self._running = False
            if self.stream is not None:
                try:
                    self.stream.stop()
                    self.stream.close()
                except Exception as e:
                    if PRINT_DEBUG:
                        print(f"[AudioStream] Erro ao parar: {e}")
                self.stream = None
            if self._overflows:
                print(f"[AudioStream] overflows={self._overflows} dropped_blocks={self._dropped}")
            self.flush()

    def get_block(self, timeout=0.01):
        try:
            return self.queue.get(timeout=timeout)
        except queue.Empty:
            return None

    def flush(self):
        while True:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                break

# ========================================
# RaspiVoiceSystem
# ========================================
class RaspiVoiceSystem:
    def __init__(self, doa_reader, voice, autoplay_debug: bool = False):
        self.doa_reader = doa_reader
        self.voice = voice
        self.autoplay_debug = bool(autoplay_debug)

        self.audio = AudioStream(device=None, blocksize=FRAME_SAMPLES, queue_max=120, force_mono=True)

        self._preroll = deque()
        self._preroll_samples = 0
        self._preroll_max_samples = int(AUDIO_RATE * (PREROLL_MS / 1000.0))

        self.wake_word_ativo = False
        self.wake_word_timestamp = 0.0

        self._stop = threading.Event()
        self._thread_audio = None
        self._thread_worker = None
        self.ctx = zmq.Context.instance()

        # PUB para o PC voice agent (se o PC faz SUB.connect)
        self.pub_pc = self.ctx.socket(zmq.PUB)
        self.pub_pc.bind(f"tcp://*:{PUB_PC_PORT}")
        print(f"[Raspi] PUB em tcp://*:{PUB_PC_PORT}")

        # PUSH para o robot_server (robot_server faz PULL.bind em 5557)
        self.push_robot = self.ctx.socket(zmq.PUSH)
        self.push_robot.connect(f"tcp://127.0.0.1:{ROBOT_PULL_PORT}")
        print(f"[Raspi] PUSH conectado em tcp://127.0.0.1:{ROBOT_PULL_PORT}")


        # ---- KWS backend selection ----
        self.kws: Optional[KWSBase] = None

        if KWS_ENABLED:
            try:
                oww = None
                pico = None

                # -----------------------------
                # OpenWakeWord (SEM arquivo .tflite)
                # -----------------------------
                if KWS_BACKEND in ("openwakeword", "both"):
                    try:
                        oww = KWSOpenWakeWordBackend(
                            wakeword_models=["hey_rhasspy"],   # 🔥 mudança principal
                            threshold=OWW_THRESHOLD,
                            hold_sec=OWW_HOLD_SEC,
                        )
                        print("[Raspi] ✅ KWS openWakeWord ativo (hey_rhasspy)")
                    except Exception as e:
                        print(f"[Raspi] ⚠️ openWakeWord falhou: {e}")
                        oww = None

                # -----------------------------
                # Porcupine
                # -----------------------------
                if KWS_BACKEND in ("porcupine", "both"):
                    try:
                        pico = KWSPorcupineBackend(
                            access_key=PICO_ACCESS_KEY,
                            keyword_paths=PICO_KEYWORD_PATHS,
                            model_path=PICO_MODEL_PATH,
                            sensitivity=PICO_SENSITIVITY,
                            hold_sec=PICO_HOLD_SEC,
                        )
                        print("[Raspi] ✅ KWS Porcupine ativo")
                    except Exception as e:
                        print(f"[Raspi] ⚠️ Porcupine falhou: {e}")
                        pico = None

                # -----------------------------
                # Seleção final
                # -----------------------------
                if KWS_BACKEND == "both":
                    if oww or pico:
                        self.kws = KWSBothBackend(
                            oww_backend=oww,
                            pico_backend=pico,
                            renew_min_sec=KWS_RENEW_MIN_SEC,
                        )
                        print("[Raspi] ✅ KWS BOTH ativo")
                    else:
                        print("[Raspi] ⚠️ Nenhum backend KWS disponível")
                        self.kws = None

                elif KWS_BACKEND == "openwakeword":
                    self.kws = oww

                elif KWS_BACKEND == "porcupine":
                    self.kws = pico

            except Exception as e:
                print(f"[Raspi] ⚠️ Falha ao iniciar KWS ({KWS_BACKEND}): {e}")
                self.kws = None     

   
        # OpenAI client (lazy)
        self._openai_client: Optional[OpenAI] = None

        # Online cache
        self._online_cache = None
        self._online_cache_ts = 0.0

        # worker queue (wav_bytes)
        self._utt_q: "queue.Queue[bytes]" = queue.Queue(maxsize=10)
        
        self._alias2key = self._build_alias2key()

        self.stats = dict(
            total_utterances=0,
            wake_words=0,
            comandos_locais=0,
            perguntas_llm=0,
            rejected=0,
            sent_to_pc=0,
            stt_openai=0,
            kws_fires=0
        )
        # =========================
        # No __init__ do mic_proxy
        # =========================

        self._wake_cut_remaining_samples = 0
        self._segment_total_samples = 0
        self._segment_kept_samples = 0
        self._kws_last_fire_ts = 0.0   # timestamp do último fired (ou renew válido)

        # anti-duplicação (fila/raw)
        self._last_queue_crc = 0
        self._last_queue_ts = 0.0

        # anti-duplicação (worker/fingerprint)
        self._last_worker_crc = 0
        self._last_worker_fp: Optional[np.ndarray] = None
        self._last_worker_ts = 0.0


    # ---------- online/stt ----------
    def _is_online_cached(self) -> bool:
        now = time.time()
        if (now - getattr(self, "_online_cache_ts", 0.0)) < ONLINE_CHECK_CACHE_S and getattr(self, "_online_cache", None) is not None:
            return bool(self._online_cache)

        online = is_internet_online(timeout_s=0.8)
        self._online_cache = bool(online)
        self._online_cache_ts = now
        return bool(self._online_cache)

    def _openai_stt(self, wav_bytes: bytes) -> str:
        if not _OPENAI_AVAILABLE:
            return ""
        if self._openai_client is None:
            self._openai_client = OpenAI()
        f = io.BytesIO(wav_bytes)
        f.name = "audio.wav"
        try:
            tr = self._openai_client.audio.transcriptions.create(
                model=OPENAI_STT_MODEL,
                file=f,
                language=OPENAI_STT_LANGUAGE,
            )
            return _safe_text(getattr(tr, "text", "") or "")
        except Exception as e:
            print(f"[Raspi] OpenAI STT falhou: {e}")
            return ""
    def _set_awake_led(self, on: bool):
        """
        Liga/desliga o LED ao acordar usando SEMPRE commands_v2 via _enviar_comando_local_v2.
        """
        cmd_v2 = {"type": "led", "payload": {"color": "arco iris" if on else "Off"}}

        # sem fala / sem transcrição (é só ação)
        self._enviar_comando_local_v2(
            cmd_v2,
            response_text="",
            transcribed_text=""
        )

        if PRINT_DEBUG:
            print(f"[mic_proxy] awake_led={'ON' if on else 'OFF'}")

    def _enviar_comando_local_v2(self, action_or_key, response_text: str, transcribed_text: str):
        """
        Envia SEMPRE commands_v2.
        - action_or_key: pode ser:
            a) key canônica do COMANDOS_BASE ("frente", "parar"...)
            b) alias ("stop", "led_branco"...)
            c) dict v2 {"type":..., "payload":...}
            d) legado "LED:Branco" / "MOVER:frente,15" (encapsula como legacy.raw)
        """
        if not action_or_key:
            return

        # 1) já veio pronto (dict v2)
        if isinstance(action_or_key, dict) and action_or_key.get("type"):
            cmd_v2 = {"type": str(action_or_key["type"]), "payload": dict(action_or_key.get("payload") or {})}
            commands_v2 = [cmd_v2]
        else:
            s = str(action_or_key).strip().lower()
            if not s:
                return

            # 2) resolve alias -> key canônica
            key = self._alias2key.get(s, s)

            # 3) busca cmd_v2 no COMANDOS_BASE
            info = COMANDOS_BASE.get(key)
            if info and isinstance(info.get("cmd_v2"), dict) and info["cmd_v2"].get("type"):
                commands_v2 = [info["cmd_v2"]]
            else:
                # 4) fallback: não reconhecido (ou comando legado)
                # Se parece "NOME:param", encapsula como legado para o robot_server tratar (ou logar)
                if ":" in s:
                    commands_v2 = [{"type": "legacy.raw", "payload": {"command": str(action_or_key).strip()}}]
                else:
                    commands_v2 = [{"type": "legacy.raw", "payload": {"action": str(action_or_key).strip()}}]

        # 5) envia
        out = {
            "type": "voice_agent",
            "payload": {
                "transcribed_text": transcribed_text or "",
                "response_text": response_text or "",
                "commands_v2": commands_v2,
                "llm_was_called": False,
                "response_time_ms": 50.0,
            },
        }

        raw = msgpack.packb(out, use_bin_type=True)

        try:
            self.pub_pc.send(raw)
        except Exception as e:
            print(f"[Raspi] ⚠️ Falha PUB PC: {e}")

        try:
            self.push_robot.send(raw)
        except Exception as e:
            print(f"[Raspi] ⚠️ Falha PUSH robot: {e}")
    
    def _send_commands_v2(self, commands_v2, response_text: str, transcribed_text: str,
                          llm_was_called: bool, response_time_ms: float):
        """
        Envia envelope voice_agent com commands_v2 para PC e robot.
        Usa o mesmo caminho de saída do _enviar_comando_local_v2, mas com lista pronta.
        """
        if not commands_v2:
            commands_v2 = []

        out = {
            "type": "voice_agent",
            "payload": {
                "transcribed_text": transcribed_text or "",
                "response_text": response_text or "",
                "commands_v2": list(commands_v2),
                "commands": [],
                "llm_was_called": bool(llm_was_called),
                "response_time_ms": float(response_time_ms),
            },
        }

        raw = msgpack.packb(out, use_bin_type=True)

        try:
            self.pub_pc.send(raw)
        except Exception as e:
            print(f"[Raspi] ⚠️ Falha PUB PC: {e}")

        try:
            self.push_robot.send(raw)
        except Exception as e:
            print(f"[Raspi] ⚠️ Falha PUSH robot: {e}")

    def _build_alias2key(self):
        m = {}
        for key, info in COMANDOS_BASE.items():
            m[key.lower()] = key
            for a in info.get("aliases", []) or []:
                m[str(a).strip().lower()] = key

        # aliases “técnicos” que você já usa em outros lugares
        m.update({
            "stop": "parar",
            "parar": "parar",
            "forward": "frente",
            "backward": "trás",
            "back": "trás",
            "tras": "trás",
            "trás": "trás",
            "left": "esquerda",
            "right": "direita",
            "led_off": "apaga",
            "ledoff": "apaga",
            "beep": "beep",
            "battery": "bateria",
        })
        return m

    def _enviar_para_pc_llm(self, transcribed_text: str, wav_bytes: bytes, raspi_online: bool):
        payload = {
            "type": "audio",
            "transcribed_text": transcribed_text,
            "wav_bytes": wav_bytes,
            "sample_rate": AUDIO_RATE,
            "requires_thinking_feedback": True,
            "raspi_online": bool(raspi_online),
        }
        self.pub_pc.send(msgpack.packb(payload, use_bin_type=True))

    # ---------- audio util ----------
    def _float_to_wav_bytes(self, frames) -> bytes:
        if not frames:
            return b""
        audio = np.concatenate(frames, axis=0)
        if audio.ndim == 2:
            audio = audio[:, 0]
        audio = np.clip(audio, -1.0, 1.0)
        i16 = (audio * 32767.0).astype(np.int16)

        buf = io.BytesIO()
        with wave.open(buf, "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(AUDIO_RATE)
            wf.writeframes(i16.tobytes())
        return buf.getvalue()

# ---------- worker ----------
    def _worker_loop(self):
        while not self._stop.is_set():
            try:
                pkt = self._utt_q.get(timeout=0.2)
            except queue.Empty:
                if self.wake_word_ativo and (time.time() - self.wake_word_timestamp) > WAKE_WORD_TIMEOUT:
                    self.wake_word_ativo = False
                    self._set_awake_led(False)

                continue

            if isinstance(pkt, (bytes, bytearray)):
                pkt = {
                    "wav_bytes": bytes(pkt),
                    "utt_start_ts": 0.0,
                    "kws_last_fire_ts": 0.0,
                    "wake_word_ativo": False,
                }

            wav_bytes = pkt.get("wav_bytes", b"")
            utt_start_ts = float(pkt.get("utt_start_ts", 0.0))
            kws_last_fire_ts = float(pkt.get("kws_last_fire_ts", 0.0))
            pkt_wake = bool(pkt.get("wake_word_ativo", False))
          
            #print(self.wake_word_ativo,(time.time() - self.wake_word_timestamp))

            if not wav_bytes:
                continue

            now = time.time()
            # 0) gate awake (modo conversa)
            if not self.wake_word_ativo:
                if not pkt_wake:
                    continue
                self.wake_word_ativo = True
                self.wake_word_timestamp = now
                self.stats["wake_words"] += 1
                self._set_awake_led(True)
            else:
                if (now - self.wake_word_timestamp) > WAKE_WORD_TIMEOUT:
                    self.wake_word_ativo = False
                    self._set_awake_led(False)
                    continue

            # # 1) trim wake
            # WAKE_WITHIN_UTT_SEC = 2.0
            # do_cut = (
                # (kws_last_fire_ts > 0.0)
                # and (utt_start_ts > 0.0)
                # and ((kws_last_fire_ts - utt_start_ts) <= WAKE_WITHIN_UTT_SEC)
            # )
            # if do_cut:
                # wav_bytes = trim_wav_head_seconds(wav_bytes, WAKE_CUT_SEC)

            # 2) gate pré-AGC
            ok0, _ = wav_bytes_quality_gate(wav_bytes, min_rms_dbfs=-50.0, min_duration_s=0.35)
            if not ok0:
                self.stats["rejected"] += 1
                continue

            # 3) AGC
            x_i16, sr = _wav_bytes_to_int16_mono(wav_bytes)
            x_i16_agc, _, _ = _preprocess_for_asr(x_i16, target_rms_dbfs=-23.0, max_gain_db=30.0)
            wav_bytes = _int16_to_wav_bytes(x_i16_agc, sr)

            # 4) gate pós-AGC
            ok1, _ = wav_bytes_quality_gate(wav_bytes, min_rms_dbfs=-42.0, min_duration_s=0.5)
            if not ok1:
                self.stats["rejected"] += 1
                continue

            # 4.1) anti-duplicação no worker (evita reenvio do mesmo áudio)
            now_dup = time.time()
            crc_now = int(zlib.crc32(wav_bytes) & 0xFFFFFFFF)
            dup_in_window = (now_dup - self._last_worker_ts) <= AUDIO_DUP_WORKER_WINDOW_S
            if dup_in_window:
                # match exato por CRC
                if crc_now == self._last_worker_crc:
                    if PRINT_DEBUG:
                        print("[Dedup] drop worker: CRC repetido")
                    self.stats["rejected"] += 1
                    continue

                # match aproximado por fingerprint de envelope
                fp_now = _wav_fingerprint(wav_bytes)
                dist = _fp_distance(fp_now, self._last_worker_fp)
                if dist <= AUDIO_DUP_FP_THRESHOLD:
                    if PRINT_DEBUG:
                        print(f"[Dedup] drop worker: fp dist={dist:.4f}")
                    self.stats["rejected"] += 1
                    continue

            # atualiza referência de dedupe do worker
            self._last_worker_crc = crc_now
            self._last_worker_fp = _wav_fingerprint(wav_bytes)
            self._last_worker_ts = now_dup

            # “atividade” mantém diálogo aberto
            self.wake_word_timestamp = time.time()

            # 5) online/offline
            raspi_online = self._is_online_cached()
            if not raspi_online:
                self.stats["sent_to_pc"] += 1
                self._enviar_para_pc_llm("", wav_bytes, raspi_online=False)
                continue

            # 6) STT no Raspi
            t_start = time.time()
            try:
                txt = (self._openai_stt(wav_bytes) or "").strip()
                self.stats["stt_openai"] += 1
            except Exception as e:
                if PRINT_DEBUG:
                    print(f"[Transcribe] erro: {e}")
                self.stats["rejected"] += 1
                continue

            if not txt:
                self.stats["rejected"] += 1
                continue

            if PRINT_DEBUG:
                print(f"[Receive] Texto: '{txt}'")

            # gates (se você já colou should_call_llm + debounce_text)
            if not should_call_llm(txt):
                continue
            if debounce_text(txt, window_s=2.0):
                continue

            # 7) comando local via encontrar_comando_similar (o que você já usa)
            comando, info, sim = encontrar_comando_similar(txt, MIN_SIMILARITY)
            if comando and isinstance(info, dict):
                cmd_v2 = info.get("cmd_v2")
                resp = info.get("response", "")
                self.stats["comandos_locais"] += 1
                self.wake_word_timestamp = time.time()

                # envia comando (usa seu sender existente)
                self._enviar_comando_local_v2(cmd_v2 or comando, resp or "", txt)

                if PRINT_DEBUG:
                    print(f"[Local] comando={comando} sim={sim:.2f} cmd_v2={cmd_v2}")
                continue

            # 8) LLM no Raspi
            try:
                response_text_raw = self.call_llm_on_raspi(txt)
            except Exception as e:
                if PRINT_DEBUG:
                    print(f"[LLM] erro: {e}")
                response_text_raw = "Ai! Eu buguei um pouquinho 😅"

            legacy_cmds, clean_response = extract_commands_and_clean_text(response_text_raw)
            commands_v2 = legacy_cmds_to_v2(legacy_cmds)

            total_time = (time.time() - t_start) * 1000.0
            self.stats["perguntas_llm"] += 1
            self.wake_word_timestamp = time.time()

            # envia resposta + commands_v2 (pode ser vazio)
            self._send_commands_v2(
                commands_v2=commands_v2,
                response_text=clean_response or "",
                transcribed_text=txt,
                llm_was_called=True,
                response_time_ms=total_time
            )

    # ------------------------------------------------------------------
    # Helpers que você precisa ter no Raspi (bem simples)
    # ------------------------------------------------------------------

    def _normalize_pt(self, s: str) -> str:
        s = (s or "").lower().strip()
        s = s.replace("á", "a").replace("à", "a").replace("â", "a").replace("ã", "a")
        s = s.replace("é", "e").replace("ê", "e")
        s = s.replace("í", "i")
        s = s.replace("ó", "o").replace("ô", "o").replace("õ", "o")
        s = s.replace("ú", "u")
        s = s.replace("ç", "c")
        return s

    def _looks_like_question_or_command(self, text: str) -> bool:
        """Gate conservador: só chama LLM se parecer pergunta/comando."""
        t = self._normalize_pt(text)

        if len(t) < 3:
            return False

        # Pergunta explícita
        if "?" in (text or ""):
            return True

        # Palavras típicas de pergunta
        if re.search(r"\b(qual|como|por que|porque|onde|quando|quanto|quem|me diz|fala|explique|ajuda)\b", t):
            return True

        # Palavras típicas de comando/ação no robô
        if re.search(r"\b(vai|anda|mover|frente|tras|re|direita|esquerda|para|pare|stop|liga|desliga|acende|apaga|led|som|beep|scan|explorar)\b", t):
            return True

        return False

    def _clamp_response(self, text: str, max_chars: int = 160) -> str:
        text = (text or "").strip()
        if len(text) <= max_chars:
            return text

        # tenta cortar no fim de frase
        cut = max(text.rfind(".", 0, max_chars),
                  text.rfind("!", 0, max_chars),
                  text.rfind("?", 0, max_chars))
        if cut >= 40:
            return text[:cut + 1].strip()

        return text[:max_chars].strip()


    # ------------------------------------------------------------------
    def call_llm_on_raspi(self, user_text: str) -> str:
        # 0) Gate: se não for pergunta nem comando, não chama LLM
        if not self._looks_like_question_or_command(user_text):
            return "Ok."

        # 1) System prompt mais “seco” (sem incentivar conversa extra)
        system_prompt = (
            "Você é o Raspi, um robô físico rodando em um Raspberry Pi. Você fala PT-BR.\n\n"
            "MODO DE RESPOSTA (CRÍTICO):\n"
            "- Responda SOMENTE o que foi perguntado.\n"
            "- Seja conciso: 1 frase. No máximo 2 frases se for necessário.\n"
            "- NÃO adicione sugestões, dicas extras, contexto, piadas, ou perguntas de volta,\n"
            "  a menos que o usuário tenha pedido OU falte informação essencial para executar uma ação.\n"
            "- Se a fala do usuário não contiver pergunta nem comando claro, responda apenas: \"Ok.\"\n"
            "- Emojis: não usar (a menos que o usuário use).\n\n"
            "AÇÕES NO ROBÔ:\n"
            "- Se o usuário pedir uma ação, inclua o(s) comando(s) no formato V2.\n"
            "- Coloque os comandos NO FINAL.\n"
            "- Se não tiver certeza do comando, faça UMA pergunta curta para esclarecer.\n\n"
            "FORMATO V2:\n"
            "[V2:{\"type\":\"<tipo>\",\"payload\":{...}}]\n\n"
            "REGRAS:\n"
            "- Se NÃO houver ação, NÃO escreva nenhum comando.\n"
            "- Não use listas longas. Não use parágrafos grandes.\n"
            "- Não repita o enunciado do usuário.\n"
        )

        # 2) Chamada OpenAI com parâmetros mais contidos
        resp = self._openai_client.chat.completions.create(
            model=LLM_MODEL,
            messages=[
                {"role": "system", "content": system_prompt},
                {"role": "user", "content": user_text},
            ],
            temperature=0.2,        # ↓ reduz criatividade
            max_tokens=80,          # ↓ reduz “fala demais”
            presence_penalty=0.0,
            frequency_penalty=0.2,
        )

        out = (resp.choices[0].message.content or "").strip()

        # 3) Clamp final (cinto de segurança)
        out = self._clamp_response(out, max_chars=180)

        # 4) Se saiu vazio (às vezes acontece), devolve OK
        if not out:
            out = "Ok."

        return out

    def _touch_awake(self):
        self.wake_word_timestamp = time.time()
        if not self.wake_word_ativo:
            self.wake_word_ativo = True
            self._set_awake_led(True)

    # ---------- audio ----------
    def _audio_loop(self):
        last_print = 0.0
        recording = False
        audio_frames = []
        start_ts = None
        last_speech_ts = None
        attack_count = 0
        xvf_period = 0.10
        next_xvf = 0.0
        last_d = {}

        try:
            while not self._stop.is_set():
                now = time.time()

                # XVF step (100ms)
                if now >= next_xvf:
                    next_xvf = now + xvf_period
                    try:
                        xcfg = cfg.XVF3800
                        last_d = self.doa_reader.step(
                            energy_threshold=xcfg.default_energy_threshold,
                            use_auto_threshold=xcfg.use_auto_threshold,
                            min_confidence_for_events=xcfg.min_confidence_for_servo,
                        )
                    except Exception as e:
                        print("[Raspi] Erro XVF:", e)
                        last_d = {}

                d = last_d or {}
                energy = float(d.get("energy", 0.0))
                threnergy = float(d.get("energy_threshold", 0.0))
                speech = bool(d.get("speech_detected", False)) or (energy >= threnergy * 0.6)

                doa_deg_raw = d.get("doa_deg")
                doa_centered = float(doa_deg_raw) if doa_deg_raw is not None else None

                if PRINT_DEBUG and (now - last_print) > 2.0:
                    print(f"[Raspi] Energia:{energy:9.0f} | Thr:{threnergy:9.0f} | Fala:{speech} | DoA:{doa_deg_raw}")
                    last_print = now

                # drena áudio (como era)
                blocks = []
                blk = self.audio.get_block(timeout=0.02)  # menor timeout = menor latência
                if blk is not None:
                    blocks.append(blk)
                for _ in range(4):  # menos dreno = menos burst
                    b2 = self.audio.get_block(timeout=0.0)
                    if b2 is None:
                        break
                    blocks.append(b2)

                # Processa blocos: KWS + preroll + gravação
                for blk in blocks:
                    b = np.asarray(blk, dtype=np.float32)
                    if b.ndim == 2:
                        b = b[:, 0]  # mono

                    # --- FIX 1: normalização (caso venha int16 dentro de float) ---
                    mx = float(np.max(np.abs(b)) + 1e-9)
                    if mx > 2.0:
                        b = b / 32768.0

                    # --- FIX 2: KWS streaming (SEM print por bloco) ---
                    if self.kws is not None:
                        fired, info = self.kws.process_block(b, AUDIO_RATE)
                        if fired:
                            self.stats["kws_fires"] += 1
                            tnow = time.time()
                    
                            if not self.wake_word_ativo:
                                self.wake_word_ativo = True
                                self._touch_awake()
                                self.stats["wake_words"] += 1
                                self._set_awake_led(True)

                            # sempre atualiza o "último fired" (serve pro trim no worker)
                            self._kws_last_fire_ts = tnow

                            if PRINT_DEBUG:
                                print(f"[KWS] fired info={info}")

                    # preroll (sempre)
                    self._preroll.append(b)
                    self._preroll_samples += b.shape[0]
                    while self._preroll_samples > self._preroll_max_samples and self._preroll:
                        drop = self._preroll[0]
                        extra = self._preroll_samples - self._preroll_max_samples
                        if drop.shape[0] <= extra:
                            self._preroll.popleft()
                            self._preroll_samples -= drop.shape[0]
                        else:
                            self._preroll[0] = drop[extra:]
                            self._preroll_samples -= extra

                    # gravação
                    if recording:
                        audio_frames.append(b)

                # Segmentação por energia + speech
                start_thr = threnergy * 0.8
                keep_thr  = threnergy * 0.5

                if not recording:
                    if energy >= start_thr:
                        attack_count += 1
                    else:
                        attack_count = 0

                    if attack_count >= 2 and speech:
                        if ENABLE_SPEAKER_REJECTION and doa_centered is not None:
                            dist = abs(((doa_centered - SPEAKER_DOA_CENTER + 180.0) % 360.0) - 180.0)
                            if dist <= SPEAKER_DOA_TOLERANCE:
                                self.stats["rejected"] += 1
                                attack_count = 0
                                continue

                        recording = True
                        attack_count = 0
                        start_ts = now
                        last_speech_ts = now

                        # começa com preroll (sem corte aqui!)
                        audio_frames = list(self._preroll)

                else:
                    if energy >= keep_thr and speech:
                        last_speech_ts = now

                    silence_time = now - last_speech_ts if last_speech_ts else 0.0
                    if start_ts and (now - start_ts) >= MAX_UTTERANCE_SEC:
                        silence_time = SILENCE_TIMEOUT

                    if silence_time >= SILENCE_TIMEOUT:
                        duration = (now - start_ts) if start_ts else 0.0
                        if duration < MIN_UTTERANCE_SEC:
                            self.stats["rejected"] += 1
                            recording = False
                            audio_frames = []
                            continue

                        # empacota WAV RAW e manda pro worker (rápido)
                        wav_bytes_raw = self._float_to_wav_bytes(audio_frames)

                        # anti-duplicação no enqueue (barato e rápido)
                        now_q = time.time()
                        crc_q = int(zlib.crc32(wav_bytes_raw) & 0xFFFFFFFF)
                        if (
                            (now_q - self._last_queue_ts) <= AUDIO_DUP_QUEUE_WINDOW_S
                            and crc_q == self._last_queue_crc
                        ):
                            self.stats["rejected"] += 1
                            recording = False
                            audio_frames = []
                            start_ts = None
                            last_speech_ts = None
                            continue

                        self._last_queue_crc = crc_q
                        self._last_queue_ts = now_q

                        pkt = {
                            "wav_bytes": wav_bytes_raw,
                            "utt_start_ts": start_ts or now,
                            "kws_last_fire_ts": getattr(self, "_kws_last_fire_ts", 0.0),
                            "wake_word_ativo": bool(self.wake_word_ativo),
                        }

                        try:
                            self._utt_q.put_nowait(pkt)
                            self.stats["total_utterances"] += 1
                        except queue.Full:
                            self.stats["rejected"] += 1

                        recording = False
                        audio_frames = []
                        start_ts = None
                        last_speech_ts = None

        except Exception as e:
            print("[Raspi] Audio loop caiu:", e)
        finally:
            try:
                self.audio.stop()
            except Exception:
                pass

     # ---------- lifecycle ----------
    def start(self, daemon: bool = True):
        if self._thread_audio and self._thread_audio.is_alive():
            return
        self._stop.clear()
        self.audio.start()

        self._thread_worker = threading.Thread(target=self._worker_loop, name="RaspiVoiceWorker", daemon=daemon)
        self._thread_worker.start()

        self._thread_audio = threading.Thread(target=self._audio_loop, name="RaspiVoiceAudio", daemon=daemon)
        self._thread_audio.start()

    def stop(self, timeout: float = 3.0):
        self._stop.set()
        for t in (self._thread_audio, self._thread_worker):
            if t and t.is_alive():
                t.join(timeout=timeout)
        self._thread_audio = None
        self._thread_worker = None
        try:
            self.audio.stop()
        except Exception:
            pass

        try:
            if self.kws is not None:
                self.kws.close()
        except Exception:
            pass

        try:
            self.pub_pc.close(0)
        except Exception:
            pass
   
def main():
    xcfg = cfg.XVF3800

    doa_reader = XVF3800DoaReader(
        xvf_host_path=XVF_HOST_PATH,
        default_energy_threshold=xcfg.default_energy_threshold,
        auto_threshold_factor=xcfg.auto_threshold_factor,
    )

    self.voice = TurboPiVoice(voice_type="robotic")
    raspi = RaspiVoiceSystem(doa_reader, self.voice, autoplay_debug=False)

    def _signal_handler(sig, frame):
        print("\n[Raspi] Encerrando...")
        raspi.stop()

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    print("[Raspi] Iniciando mic_proxy (KWS selecionável + híbrido online/offline)...")
    if not _OPENAI_AVAILABLE:
        print("[Raspi] ⚠️ OpenAI lib não encontrada. Rode: pip install openai")
    if KWS_ENABLED and KWS_BACKEND == "openwakeword" and not _OWW_AVAILABLE:
        print("[Raspi] ⚠️ openWakeWord não encontrado. Rode: pip install openwakeword")
    if KWS_ENABLED and KWS_BACKEND == "porcupine" and not _PORCUPINE_AVAILABLE:
        print("[Raspi] ⚠️ pvporcupine não encontrado. Rode: pip install pvporcupine")
    if KWS_ENABLED and KWS_BACKEND == "porcupine" and not PICO_ACCESS_KEY:
        print("[Raspi] ⚠️ PICO_ACCESS_KEY vazio. Exporte: export PICO_ACCESS_KEY='...'")

    raspi.start()

    while True:
        time.sleep(1)

if __name__ == "__main__":
    main()
