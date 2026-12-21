#!/usr/bin/env python3
"""
pc_voice_agent_v2.py - RaspBot Voice Agent MELHORADO & HUMANIZADO
==================================================================

MELHORIAS INCLUÍDAS EM V2.0:
✅ Comunicação humanizada (perguntas, confirmação, empatia)
✅ Especialista senior em propulsão/eletrificação com dados de mercado
✅ Interpretação avançada de comandos (contextual)
✅ Sistema de memória evolutivo com reconhecimento de usuário
✅ Aprendizado contínuo e sugestões proativas
✅ Prompt dinâmico baseado em perfil do usuário
✅ Intenções complexas e ambiguidades tratadas

Módulos utilizados:
- advanced_memory.py: Memória com perfis de usuário
- automotive_expert.py: Conhecimento técnico automotivo
- humanized_prompt_builder.py: Construção de prompts dinâmicos
- intent_interpreter.py: Interpretação de intenções
"""

import os
import sys
import time
import zmq
import msgpack
import tempfile
import signal
import threading
import socket
import json
import re
from difflib import SequenceMatcher
from typing import List, Dict, Any, Tuple, Optional
from datetime import datetime

from openai import OpenAI

# Importa módulos novos
from AI.Memory.advanced_memory import AdvancedMemory, UserProfile
from AI.Knowledge.automotive_expert import AutomotiveExpert
from AI.humanized_prompt_builder import HumanizedPromptBuilder
from AI.intent_interpreter import IntentInterpreter, IntentType

# ========================================
# Configuração
# ========================================

TRANSCRIBE_MODEL = os.getenv("TRANSCRIBE_MODEL", "gpt-4o-mini-transcribe")
TRANSCRIBE_RESPONSE_FORMAT = os.getenv("TRANSCRIBE_RESPONSE_FORMAT", "text")
LLM_MODEL = os.getenv("LLM_MODEL", "gpt-4o-mini")

ROBOT_PUB_PORT = int(os.getenv("ROBOT_PUB_PORT", "5556"))
ROBOT_PULL_PORT = int(os.getenv("ROBOT_PULL_PORT", "5557"))
MIC_PROXY_PORT = int(os.getenv("MIC_PROXY_PORT", "6000"))

THINKING_INTERVAL = float(os.getenv("THINKING_INTERVAL", "3.0"))

ALLOWED_LANGUAGES = set(
    lang.strip().lower()
    for lang in os.getenv("ALLOWED_LANGUAGES", "pt,en").split(",")
    if lang.strip()
)
LANGUAGE_DETECTION_MIN_WORDS = int(os.getenv("LANGUAGE_DETECTION_MIN_WORDS", "3"))
ECHO_GUARD_WINDOW_S = float(os.getenv("ECHO_GUARD_WINDOW_S", "10.0"))
ECHO_GUARD_SIM_THRESHOLD = float(os.getenv("ECHO_GUARD_SIM_THRESHOLD", "0.88"))
ECHO_GUARD_MIN_CHARS = int(os.getenv("ECHO_GUARD_MIN_CHARS", "25"))

ADVANCED_MEMORY_PATH = os.getenv("ADVANCED_MEMORY_PATH", 
                                 os.path.join(os.path.expanduser("~"), "raspi_memory_advanced.json"))

# Comandos base
COMANDOS_BASE = {
    "frente": {"cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 15.0, "w_rps": 0.0}}, "response": "Bora! Indo pra frente!"},
    "tras": {"cmd_v2": {"type": "joy_move", "payload": {"v_cmps": -10.0, "w_rps": 0.0}}, "response": "Beleza, ré!"},
    "parar": {"cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 0.0, "w_rps": 0.0}}, "response": "Ok! Parando!"},
    "virar_direita": {"cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 12.0, "w_rps": +1.0}}, "response": "Virando à direita!"},
    "virar_esquerda": {"cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 12.0, "w_rps": -1.0}}, "response": "Virando à esquerda!"},
    "girar_direita": {"cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 0.0, "w_rps": +1.2}}, "response": "Girando à direita!"},
    "girar_esquerda": {"cmd_v2": {"type": "joy_move", "payload": {"v_cmps": 0.0, "w_rps": -1.2}}, "response": "Girando à esquerda!"},
    "beep": {"cmd_v2": {"type": "sound", "payload": {"pattern": "beep"}}, "response": "Bip!"},
    "led_branco": {"cmd_v2": {"type": "led", "payload": {"color": "Branco"}}, "response": "Luz ligada!"},
    "led_off": {"cmd_v2": {"type": "led", "payload": {"color": "Off"}}, "response": "Luz apagada!"},
    "led_vermelho": {"cmd_v2": {"type": "led", "payload": {"color": "Vermelho"}}, "response": "LED vermelho!"},
    "led_verde": {"cmd_v2": {"type": "led", "payload": {"color": "Verde"}}, "response": "LED verde!"},
    "led_azul": {"cmd_v2": {"type": "led", "payload": {"color": "Azul"}}, "response": "LED azul!"},
    "scan": {"cmd_v2": {"type": "toggle_scan", "payload": {}}, "response": "Iniciando varredura!"},
    "explorar": {"cmd_v2": {"type": "toggle_explore", "payload": {}}, "response": "Modo exploração alternado!"},
}

# ========================================
# Resolução de IP (igual v1)
# ========================================

def resolve_host_to_ip(hostname: str) -> Optional[str]:
    try:
        return socket.gethostbyname(hostname)
    except socket.gaierror:
        return None

def find_raspberry_ip_robust() -> str:
    ROBOT_IP = os.getenv("ROBOT_IP", "raspberrypi.local")
    RASPBOT_PI_IP = os.getenv("RASPBOT_PI_IP", None)

    if RASPBOT_PI_IP:
        print(f"[IP] Usando RASPBOT_PI_IP: {RASPBOT_PI_IP}")
        return RASPBOT_PI_IP

    ip = resolve_host_to_ip(ROBOT_IP)
    if ip and ip != ROBOT_IP:
        print(f"[IP] '{ROBOT_IP}' → {ip}")
        return ip
    if ip:
        return ip

    try:
        from Find_Rasp import RaspberryDiscovery
        d = RaspberryDiscovery()
        ip = d.find_raspberry()
        if ip:
            print(f"[IP] Descoberto: {ip}")
            return ip
    except Exception:
        pass

    raise RuntimeError(f"Não consegui resolver '{ROBOT_IP}'")

# ========================================
# ZMQ
# ========================================

ctx = zmq.Context.instance()
push_to_robot = None

# ========================================
# Thinking Feedback (igual v1)
# ========================================

class ThinkingFeedback:
    def __init__(self, push_socket, interval=THINKING_INTERVAL):
        self.push_socket = push_socket
        self.interval = interval
        self.active = False
        self.thread = None
        self._stop = threading.Event()

    def start(self):
        if self.active:
            return
        self.active = True
        self._stop.clear()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        print("[Thinking] 💭 Iniciado")

    def stop(self):
        if not self.active:
            return
        self.active = False
        self._stop.set()
        if self.thread:
            self.thread.join(timeout=1.0)
        print("[Thinking] ✅ Parado")

    def _run(self):
        count = 0
        while not self._stop.is_set():
            time.sleep(self.interval)
            if self._stop.is_set():
                break
            count += 1

            if count == 1:
                msg = "Estou pensando..."
            elif count == 2:
                msg = "Hmm... deixa eu ver..."
            elif count == 3:
                msg = "Quase lá..."
            else:
                msg = "Só mais um momentinho..."

            try:
                payload = {
                    "type": "voice_agent",
                    "payload": {
                        "transcribed_text": "",
                        "response_text": msg,
                        "commands": [],
                        "llm_was_called": False,
                        "response_time_ms": 0,
                        "is_thinking_feedback": True,
                    }
                }
                self.push_socket.send(msgpack.packb(payload, use_bin_type=True))
                print(f"[Thinking] 💭 '{msg}'")
            except Exception as e:
                print(f"[Thinking] Erro: {e}")
                break

# ========================================
# Normalização e processamento
# ========================================

def normalize_pt(s: str) -> str:
    s = (s or "").lower().strip()
    s = s.replace("á", "a").replace("à", "a").replace("â", "a").replace("ã", "a")
    s = s.replace("é", "e").replace("ê", "e")
    s = s.replace("í", "i")
    s = s.replace("ó", "o").replace("ô", "o").replace("õ", "o")
    s = s.replace("ú", "u")
    s = s.replace("ç", "c")
    return s

def _tokenize_words(text: str) -> List[str]:
    return re.findall(r"[a-zA-ZÀ-ÿ']+", (text or "").lower())

# Palavras de wake word que o STT pode transcrever (todas variações)
_WAKE_WORD_TOKENS = {
    "raspi", "rasp", "raspe", "haspi", "haski", "rafi", "hasti", "haste",
    "hey", "ei", "ok", "jarvis",
}
# Padrão de prefixo a remover do texto antes de processar
_WAKE_PREFIX_RE = re.compile(
    r"^(?:hey|ei|ok)\s+(?:raspi|rasp|raspe|haspi|haski|rafi|hasti|haste|jarvis)\s*",
    re.IGNORECASE,
)

def strip_wake_prefix(text: str) -> str:
    """Remove 'hey raspi' / 'ei rasp' etc. do início do texto."""
    return _WAKE_PREFIX_RE.sub("", (text or "")).strip()

def is_only_wake_word(text: str) -> bool:
    """Retorna True se o texto é composto apenas por wake-word tokens."""
    words = _tokenize_words(text)
    return len(words) > 0 and all(w.lower() in _WAKE_WORD_TOKENS for w in words)

def detect_supported_language(text: str) -> Optional[str]:
    """Retorna 'pt', 'en' ou None para idioma não suportado/indefinido."""
    words = _tokenize_words(text)
    if len(words) < LANGUAGE_DETECTION_MIN_WORDS:
        # Textos curtos/ambíguos: se só wake word → ignorar; caso contrário, assumir pt
        if is_only_wake_word(text):
            return "_wake_only"  # sinal especial: ignorar sem responder
        return "pt"  # frases curtas em pt (ex.: "frente", "para") devem passar

    # Marcadores explícitos de idioma
    pt_markers = {
        "que", "como", "para", "pra", "voce", "você", "com", "uma", "um", "na", "no", "de", "do", "da",
        "direita", "esquerda", "frente", "tras", "trás", "acende", "apaga", "liga", "desliga", "status", "bateria",
        # wake-word tokens contam como pt
        "raspi", "rasp", "raspe", "haspi", "haski", "jarvis",
    }
    en_markers = {
        "the", "and", "with", "please", "can", "could", "you", "your", "turn", "right", "left", "forward",
        "back", "stop", "move", "light", "on", "off", "battery", "status",
    }

    pt_score = 0
    en_score = 0
    for w in words:
        if w in pt_markers:
            pt_score += 1
        if w in en_markers:
            en_score += 1

    if re.search(r"[ãõáéíóúâêôç]", (text or "").lower()):
        pt_score += 2

    # Se nenhum marcador → assume pt por padrão (robô é PT-BR)
    if pt_score == 0 and en_score == 0:
        return "pt"

    if pt_score >= en_score:
        return "pt"
    return "en"

def extract_commands_and_clean_text(text: str) -> Tuple[List[str], str]:
    CMD_RE = re.compile(r"\[([A-Z_]+)(?::([^\]]+))?\]")
    commands = []
    def repl(match):
        cmd = match.group(1) or ""
        args = match.group(2)
        if args is not None and str(args).strip():
            commands.append(f"{cmd}:{args.strip()}")
        else:
            commands.append(cmd)
        return ""

    clean = CMD_RE.sub(repl, text)
    clean = re.sub(r"\s{2,}", " ", clean).strip()
    clean = clean.strip(" -–—,.;:")
    return commands, clean

# ========================================
# Processamento híbrido com Intent
# ========================================

def local_commands_v2_from_intent(intent) -> Tuple[bool, List[dict], str]:
    """Resolve comandos locais baseado em Intent interpretado"""
    
    if intent.intent_type == IntentType.MOVEMENT:
        action = intent.action
        if action in COMANDOS_BASE:
            spec = COMANDOS_BASE[action]
            return True, [spec["cmd_v2"]], spec.get("response", "")
    
    elif intent.intent_type == IntentType.LIGHTING:
        action = intent.action
        if action in COMANDOS_BASE:
            spec = COMANDOS_BASE[action]
            return True, [spec["cmd_v2"]], spec.get("response", "")
    
    elif intent.intent_type == IntentType.SOUND:
        action = intent.action
        if action in COMANDOS_BASE:
            spec = COMANDOS_BASE[action]
            return True, [spec["cmd_v2"]], spec.get("response", "")
    
    elif intent.intent_type == IntentType.AUTOMATION:
        action = intent.action
        if action in COMANDOS_BASE:
            spec = COMANDOS_BASE[action]
            return True, [spec["cmd_v2"]], spec.get("response", "")
    
    return False, [], ""

# ========================================
# LLM com Prompts Dinâmicos
# ========================================

_last_llm_call_ts = 0.0
_last_text = ""
_last_assistant_response_norm = ""
_last_assistant_response_ts = 0.0

def should_call_llm(transcribed_text: str) -> bool:
    t = normalize_pt(transcribed_text)

    if len(t) < 3:
        return False

    intent_words = [
        "raspi", "robo", "robot",
        "liga", "acende", "apaga", "desliga",
        "vai", "anda", "frente", "tras", "direita", "esquerda", "para", "stop",
        "me diz", "fala", "qual", "como", "por que", "porque", "que horas", "bateria", "status"
    ]

    if "?" in transcribed_text:
        return True

    if any(w in t for w in intent_words):
        return True

    fillers = ["hum", "ah", "eh", "ta", "ok", "beleza", "isso", "ai"]
    if t in fillers:
        return False

    if len(t.split()) >= 3:
        return True

    return False

def debounce_text(transcribed_text: str, window_s: float = 2.0) -> bool:
    global _last_llm_call_ts, _last_text
    now = time.time()
    t = normalize_pt(transcribed_text)

    if _last_text and t == _last_text and (now - _last_llm_call_ts) < window_s:
        return True

    _last_text = t
    _last_llm_call_ts = now
    return False

def is_probable_tts_echo(transcribed_text: str) -> bool:
    global _last_assistant_response_norm, _last_assistant_response_ts
    if not _last_assistant_response_norm:
        return False

    now = time.time()
    if (now - _last_assistant_response_ts) > ECHO_GUARD_WINDOW_S:
        return False

    t_norm = normalize_pt(transcribed_text)
    if len(t_norm) < ECHO_GUARD_MIN_CHARS:
        return False

    sim = SequenceMatcher(None, t_norm, _last_assistant_response_norm).ratio()
    return sim >= ECHO_GUARD_SIM_THRESHOLD

def remember_last_assistant_response(response_text: str):
    global _last_assistant_response_norm, _last_assistant_response_ts
    _last_assistant_response_norm = normalize_pt(response_text or "")
    _last_assistant_response_ts = time.time()

def build_advanced_system_prompt(memory: AdvancedMemory, prompt_builder: HumanizedPromptBuilder) -> str:
    """Constrói prompt avançado dinâmico"""
    return prompt_builder.build_system_prompt_advanced(
        user_profile=memory.get_current_user(),
        show_expertise=True
    )

def call_llm_advanced(
    openai_client: OpenAI,
    memory: AdvancedMemory,
    prompt_builder: HumanizedPromptBuilder,
    user_text: str,
    intent,
    requires_confirmation: bool = False
) -> str:
    """Chama LLM com prompts avançados"""
    
    system_prompt = build_advanced_system_prompt(memory, prompt_builder)
    
    # Adiciona contexto de memória
    user_context = prompt_builder.build_memory_context_prompt(memory)
    system_prompt += "\n\n" + user_context
    
    # Mensagem do usuário
    user_message = user_text
    
    # Se requer confirmação, já avisa
    if requires_confirmation:
        system_prompt += "\n\n⚠️  ATENÇÃO: Essa ação requer confirmação do usuário ANTES de executar."
    
    resp = openai_client.chat.completions.create(
        model=LLM_MODEL,
        messages=[
            {"role": "system", "content": system_prompt},
            {"role": "user", "content": user_message},
        ],
        temperature=0.6,
        max_tokens=250,
    )
    
    response_raw = (resp.choices[0].message.content or "").strip()
    
    # Humaniza a resposta
    humanized = prompt_builder.build_humanized_response(
        base_response=response_raw,
        requires_confirmation=requires_confirmation,
        is_action_response=False,
        context=user_text,
        show_personality=True
    )
    
    return humanized

# ========================================
# Transcrição (igual v1)
# ========================================

def transcribe_openai(openai_client: OpenAI, audio_path: str) -> str:
    with open(audio_path, "rb") as audio_file:
        tr = openai_client.audio.transcriptions.create(
            model=TRANSCRIBE_MODEL,
            file=audio_file,
            response_format=TRANSCRIBE_RESPONSE_FORMAT,
        )
    text = tr
    if text is None and isinstance(tr, dict):
        text = tr.get("text")
    return (text or "").strip()

# ========================================
# Envio ao Robot
# ========================================

def send_to_robot(payload: dict):
    global push_to_robot
    if push_to_robot is None:
        raise RuntimeError("push_to_robot não inicializado")
    push_to_robot.send(msgpack.packb(payload, use_bin_type=True))

def send_commands_v2(commands_v2: List[dict], response_text: str, transcribed_text: str,
                     llm_was_called: bool, response_time_ms: float):
    send_payload = {
        "type": "voice_agent",
        "payload": {
            "transcribed_text": transcribed_text,
            "response_text": response_text,
            "commands_v2": list(commands_v2),
            "commands": [],
            "llm_was_called": bool(llm_was_called),
            "response_time_ms": float(response_time_ms),
        }
    }
    send_to_robot(send_payload)
    remember_last_assistant_response(response_text)

# ========================================
# Processamento Principal Melhorado
# ========================================

def handle_audio_message_v2(
    openai_client: OpenAI,
    memory: AdvancedMemory,
    prompt_builder: HumanizedPromptBuilder,
    intent_interpreter: IntentInterpreter,
    expert: AutomotiveExpert,
    payload: dict,
    thinking_feedback: ThinkingFeedback
):
    """Processamento principal com tudo integrado"""
    
    t_start = time.time()
    transcribed_text = (payload.get("transcribed_text") or "").strip()
    requires_thinking = bool(payload.get("requires_thinking_feedback", False))
    raspi_online = payload.get("raspi_online", None)

    # ========================================
    # Transcrição
    # ========================================
    if transcribed_text:
        print(f"[Receive] Texto: '{transcribed_text}'")
    else:
        wav_bytes = payload.get("wav_bytes", b"")
        if not wav_bytes:
            print("[VoiceAgent] ⚠️  Sem áudio")
            return

        with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as tmp:
            tmp.write(wav_bytes)
            tmp_path = tmp.name

        try:
            t_tr = time.time()
            transcribed_text = transcribe_openai(openai_client, tmp_path)
            print(f"[Transcribe] '{transcribed_text}'")

            if not should_call_llm(transcribed_text):
                print("[Gate] Não parece comando/pergunta → ignorando")
                return

            if debounce_text(transcribed_text, window_s=2.0):
                print("[Gate] Texto repetido → ignorando")
                return

            t_tr_ms = (time.time() - t_tr) * 1000
            print(f"[Transcribe:OpenAI] ({t_tr_ms:.0f}ms) '{transcribed_text}'")
        except Exception as e:
            print(f"[Transcribe] Erro: {e}")
            return
        finally:
            try:
                os.unlink(tmp_path)
            except Exception:
                pass

    if not transcribed_text:
        print("[VoiceAgent] ⚠️  Transcrição vazia")
        return

    detected_lang = detect_supported_language(transcribed_text)

    # Wake word isolada: ignora silenciosamente (não responde)
    if detected_lang == "_wake_only":
        print(f"[LangGate] Só wake word detectada, ignorando: '{transcribed_text}'")
        return

    # Idioma não suportado: avisa e sai
    if detected_lang not in ALLOWED_LANGUAGES:
        unsupported_resp = "Desculpe, só falo português ou inglês."
        send_commands_v2(
            commands_v2=[],
            response_text=unsupported_resp,
            transcribed_text=transcribed_text,
            llm_was_called=False,
            response_time_ms=(time.time() - t_start) * 1000,
        )
        print(f"[LangGate] Idioma não suportado: '{transcribed_text}'")
        return

    print(f"[LangGate] Idioma detectado: {detected_lang}")

    # Remove prefixo de wake word antes de processar (ex: "hey raspi frente" → "frente")
    transcribed_text_clean = strip_wake_prefix(transcribed_text)
    if transcribed_text_clean and transcribed_text_clean != transcribed_text:
        print(f"[LangGate] Wake prefix removido: '{transcribed_text}' → '{transcribed_text_clean}'")
        transcribed_text = transcribed_text_clean

    if is_probable_tts_echo(transcribed_text):
        print("[EchoGuard] Áudio parece eco da última resposta (TTS). Ignorando.")
        return

    # ========================================
    # INTERPRETAÇÃO DE INTENT
    # ========================================
    print(f"\n[Intent] Analisando: '{transcribed_text}'")
    intent = intent_interpreter.interpret(transcribed_text)
    print(f"[Intent] Detectado: {intent.intent_type.value} (conf={intent.confidence:.2f})")

    # ========================================
    # MODO HÍBRIDO: Tenta resolver localmente
    # ========================================
    if intent.confidence > 0.8 and intent.intent_type in [IntentType.MOVEMENT, IntentType.LIGHTING, IntentType.SOUND, IntentType.AUTOMATION]:
        handled, commands_v2, local_resp = local_commands_v2_from_intent(intent)
        
        if handled and commands_v2:
            # Se requer confirmação, não executa ainda
            if intent_interpreter.requires_confirmation_intent(intent):
                response = prompt_builder.build_confirmation_options(intent.action)
                send_commands_v2([], response, transcribed_text, False, (time.time() - t_start) * 1000)
                print(f"[Intent] Requer confirmação para: {intent.action}")
                return
            
            total_time = (time.time() - t_start) * 1000
            if local_resp:
                memory.record_interaction({
                    'user_text': transcribed_text,
                    'robot_response': local_resp,
                    'commands': [intent.action],
                    'success': True,
                })

            send_commands_v2(
                commands_v2=commands_v2,
                response_text=local_resp,
                transcribed_text=transcribed_text,
                llm_was_called=False,
                response_time_ms=total_time
            )
            print(f"[Local] → Executado: {intent.action}")
            return

    # ========================================
    # LLM: Para comandos complexos/perguntas
    # ========================================
    print(f"[LLM] Chamando OpenAI para: '{transcribed_text}'")

    if requires_thinking:
        thinking_feedback.start()

    try:
        t_llm = time.time()
        requires_confirmation = intent_interpreter.requires_confirmation_intent(intent)
        response_text_raw = call_llm_advanced(
            openai_client,
            memory,
            prompt_builder,
            transcribed_text,
            intent,
            requires_confirmation=requires_confirmation
        )
        t_llm_ms = (time.time() - t_llm) * 1000
        total_time = (time.time() - t_start) * 1000
        print(f"[LLM] ({t_llm_ms:.0f}ms) '{response_text_raw}'")
    except Exception as e:
        print(f"[LLM] Erro: {e}")
        response_text_raw = "Ops! Tive um problema. Pode tentar novamente?"
        total_time = (time.time() - t_start) * 1000
    finally:
        if requires_thinking:
            thinking_feedback.stop()

    # ========================================
    # Extrai comandos e envia
    # ========================================
    commands, clean_response = extract_commands_and_clean_text(response_text_raw)

    memory.record_interaction({
        'user_text': transcribed_text,
        'robot_response': clean_response,
        'commands': commands,
        'success': True,
    })

    send_commands_v2(
        commands_v2=[],  # Você pode converter se quiser
        response_text=clean_response,
        transcribed_text=transcribed_text,
        llm_was_called=True,
        response_time_ms=total_time
    )
    print(f"[Send] → '{clean_response}'")

# ========================================
# Main
# ========================================

def main():
    global push_to_robot

    # Inicializa componentes
    openai_client = OpenAI()
    print("[VoiceAgent] ✅ OpenAI configurado")

    memory = AdvancedMemory(ADVANCED_MEMORY_PATH)
    print(f"[Memory] ✅ Memória avançada: {ADVANCED_MEMORY_PATH}")

    expert = AutomotiveExpert()
    prompt_builder = HumanizedPromptBuilder(memory, expert)
    intent_interpreter = IntentInterpreter()
    
    print("[Modules] ✅ Todos os módulos carregados")

    # IP do Raspberry
    try:
        robot_ip = find_raspberry_ip_robust()
    except Exception as e:
        print(f"\n❌ Erro IP: {e}")
        sys.exit(1)

    print("\n" + "="*70)
    print("🤖 PC VOICE AGENT V2.0 - RASPBOT HUMANIZADO")
    print("="*70)
    print(f"Robot IP: {robot_ip}")
    print(f"Transcribe: {TRANSCRIBE_MODEL} | LLM: {LLM_MODEL}")
    print(f"Memory: {ADVANCED_MEMORY_PATH}")
    print("="*70 + "\n")

    # ZMQ
    sub_from_mic = ctx.socket(zmq.SUB)
    sub_from_mic.connect(f"tcp://{robot_ip}:{MIC_PROXY_PORT}")
    sub_from_mic.setsockopt_string(zmq.SUBSCRIBE, "")
    sub_from_mic.RCVTIMEO = 100
    print("[ZMQ] ✅ SUB conectado")

    push_to_robot = ctx.socket(zmq.PUSH)
    push_to_robot.connect(f"tcp://{robot_ip}:{ROBOT_PULL_PORT}")
    print("[ZMQ] ✅ PUSH conectado\n")

    thinking_feedback = ThinkingFeedback(push_to_robot)

    def shutdown():
        print("\n[Main] Encerrando...")
        memory.save()
        try:
            thinking_feedback.stop()
        except Exception:
            pass
        try:
            sub_from_mic.close(0)
        except Exception:
            pass
        try:
            push_to_robot.close(0)
        except Exception:
            pass
        try:
            ctx.term()
        except Exception:
            pass

    def signal_handler(sig, frame):
        shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    print("="*70)
    print("✅ PC VOICE AGENT V2.0 ATIVO")
    print("Aguardando áudio do Raspi...")
    print("="*70 + "\n")

    try:
        while True:
            try:
                msg_bytes = sub_from_mic.recv()
                payload = msgpack.unpackb(msg_bytes, raw=False)
                msg_type = payload.get("type", "")

                if msg_type == "audio":
                    print("\n[Receive] Áudio recebido")
                    handle_audio_message_v2(
                        openai_client, memory, prompt_builder,
                        intent_interpreter, expert, payload, thinking_feedback
                    )

            except zmq.Again:
                pass
            except Exception as e:
                print(f"[Receive] Erro: {e}")

            time.sleep(0.01)

    except KeyboardInterrupt:
        pass
    finally:
        shutdown()


if __name__ == "__main__":
    main()
