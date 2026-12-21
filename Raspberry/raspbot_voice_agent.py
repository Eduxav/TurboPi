#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Raspbot Voice Agent
- Roda no Raspberry Pi 5
- Escuta pelo XVF3800 (até silêncio)
- Transcreve com Whisper tiny (local)
- Chama LLM rápido (ex: gpt-3.5-turbo)
- Envia comandos para o robot_server via ZMQ (porta 5557)
- Personalidade: robô curioso, explorador, ajudante
"""

import os
import sys
import time
import re
from pathlib import Path
from typing import List, Dict, Any

import zmq
import msgpack

import whisper  # openai-whisper (modelo local)
from xvf3800_doa_reader import XVF3800DoaReader
from XVF3800AudioRecorder import XVF3800AudioRecorder  # sua classe anterior

# Se for usar OpenAI como LLM
try:
    import openai
except ImportError:
    openai = None


# ============================
# CONFIGURAÇÕES GERAIS
# ============================

AUDIO_DIR = Path("temp_audio")
AUDIO_DIR.mkdir(exist_ok=True)

WHISPER_MODEL_NAME = "tiny"      # rápido no Pi 5
LLM_MODEL_NAME = "gpt-3.5-turbo" # rápido e barato

# Threshold de energia para falar — ajuste depois com seu ambiente
ENERGIA_MIN_FALA = 80000.0
SILENCIO_TEMPO = 1.5
os.getenv("OPENAI_API_KEY")

# ============================
# PERSONALIDADE / PROMPT
# ============================

def build_system_prompt() -> str:
    """
    Prompt de sistema: personalidade + protocolo de comando de robô.
    """
    return """
Você é o RASPBOT, um robô físico rodando em um Raspberry Pi 5.

Características:
- Fala em português do Brasil.
- É curioso, divertido e gosta de explorar o ambiente.
- Ajuda o usuário com explicações, ideias e comentários sobre o que está acontecendo.
- Fala de forma objetiva, mas com personalidade (como um robô curioso).
- Não inventa coisas sobre o ambiente físico: só comenta com base no que o usuário diz.

## CONTROLE DO ROBÔ

Você pode controlar o robô incluindo COMANDOS ESPECIAIS entre colchetes, no formato:

- Movimento:
  - [MOVER:frente,15]    -> anda para frente a 15 cm/s
  - [MOVER:tras,10]      -> anda para trás
  - [MOVER:esquerda,12]  -> desloca para a esquerda
  - [MOVER:direita,12]   -> desloca para a direita
  - [RODAR:esquerda,1.0] -> gira no próprio eixo para esquerda (rad/s)
  - [RODAR:direita,1.0]  -> gira no próprio eixo para direita
  - [PARAR]              -> para o robô

- Câmera (pan/tilt):
  - [CAMERA:centro]          -> centraliza câmera
  - [CAMERA:olhar,x,y]       -> olha para direção X,Y (entre -1 e +1)
    - x > 0: direita, x < 0: esquerda
    - y > 0: cima, y < 0: baixo

- LED:
  - [LED:vermelho]
  - [LED:verde]
  - [LED:azul]
  - [LED:branco]
  - [LED:off]

- Exploração / modos:
  - [MODO:explorar_on]   -> ativa exploração (fronteiras)
  - [MODO:explorar_off]  -> desativa exploração
  - [MODO:scan_toggle]   -> liga/desliga modo scan da câmera

REGRAS IMPORTANTES:
- Sempre responda primeiro com uma frase natural, como se estivesse conversando.
- Só coloque comandos entre colchetes quando isso fizer sentido (usuário pediu uma ação física).
- Não abuse dos comandos; deixe o usuário no controle.
- Exemplo:

Usuário: "vai um pouco pra frente e acende o led verde"
Você: "Beleza, vou me aproximar um pouco e acender o LED verde. [MOVER:frente,12][LED:verde]"
""".strip()


# ============================
# CLIENTE LLM
# ============================

class LLMClient:
    """
    Cliente simples para um LLM via OpenAI.
    Usa histórico curto para manter contexto.
    """

    def __init__(self, model: str = LLM_MODEL_NAME, max_history: int = 8):
        if openai is None:
            raise RuntimeError("openai não instalado. Rode: pip install openai")

        api_key = os.getenv("OPENAI_API_KEY")
        if not api_key:
            raise RuntimeError("OPENAI_API_KEY não definido no ambiente.")
        openai.api_key = api_key

        self.model = model
        self.max_history = max_history
        self.system_prompt = build_system_prompt()
        self.history: List[Dict[str, str]] = []  # [{'role': 'user'|'assistant', 'content': str}, ...]

    def generate(self, user_text: str) -> str:
        """
        Gera resposta do LLM com contexto curto.
        """
        # Atualiza histórico (mantém só as últimas N interações)
        self.history.append({"role": "user", "content": user_text})
        if len(self.history) > 2 * self.max_history:
            self.history = self.history[-2 * self.max_history :]

        messages = [{"role": "system", "content": self.system_prompt}]
        messages.extend(self.history)

        resp = openai.ChatCompletion.create(
            model=self.model,
            messages=messages,
            temperature=0.6,
            max_tokens=300,
        )

        answer = resp["choices"][0]["message"]["content"].strip()
        # Coloca resposta no histórico
        self.history.append({"role": "assistant", "content": answer})
        return answer


# ============================
# PARSER DE COMANDOS DO ROBÔ
# ============================

class RobotCommandSender:
    """
    Envia comandos para o robot_server via ZMQ (porta 5557).
    """

    def __init__(self, address: str = "tcp://127.0.0.1:5557"):
        ctx = zmq.Context.instance()
        self.sock = ctx.socket(zmq.PUSH)
        self.sock.connect(address)
        print(f"✅ Conectado ao robot_server em {address} (PUSH -> PULL)")

    def send_cmd(self, cmd: Dict[str, Any]) -> None:
        """
        Envia um único comando pro robot_server.
        """
        try:
            packed = msgpack.packb(cmd, use_bin_type=True)
            self.sock.send(packed)
        except Exception as e:
            print(f"[RobotCommandSender] Erro ao enviar cmd: {e}, cmd={cmd}")

    def process_response_and_send(self, resposta: str) -> str:
        """
        Procura tags [COMANDO:...] na resposta,
        converte em comandos ZMQ e devolve o texto sem as tags.
        """
        # Encontra padrões [XYZ:...]
        pattern = re.compile(r'\[([A-Z]+):([^\]]+)\]')
        matches = pattern.findall(resposta)

        for cmd, params in matches:
            cmd = cmd.strip().upper()
            params = params.strip()

            try:
                if cmd == "MOVER":
                    # [MOVER:frente,15]
                    partes = [p.strip() for p in params.split(",")]
                    direcao = partes[0].lower()
                    speed = float(partes[1]) if len(partes) > 1 else 15.0

                    payload = {"v_cmps": 0.0, "w_rps": 0.0}
                    if direcao == "frente":
                        payload["v_cmps"] = speed
                    elif direcao == "tras":
                        payload["v_cmps"] = -speed
                    elif direcao == "esquerda":
                        # andar de lado (90°)
                        payload["v_cmps"] = speed
                        # direção é controlada no robot_server, mas
                        # hoje ele usa apenas direction_deg=0. Poderíamos
                        # evoluir depois com tipo novo.
                        # Por enquanto tratamos esquerda/direita como rodar+andar
                        payload["v_cmps"] = speed
                    elif direcao == "direita":
                        payload["v_cmps"] = speed

                    cmd_msg = {"type": "joy_move", "payload": payload}
                    self.send_cmd(cmd_msg)

                elif cmd == "RODAR":
                    # [RODAR:esquerda,1.0]
                    partes = [p.strip() for p in params.split(",")]
                    direcao = partes[0].lower()
                    ang = float(partes[1]) if len(partes) > 1 else 1.0

                    w = ang if direcao == "esquerda" else -ang
                    cmd_msg = {"type": "joy_move", "payload": {"v_cmps": 0.0, "w_rps": w}}
                    self.send_cmd(cmd_msg)

                elif cmd == "PARAR":
                    cmd_msg = {"type": "joy_move", "payload": {"v_cmps": 0.0, "w_rps": 0.0}}
                    self.send_cmd(cmd_msg)

                elif cmd == "LED":
                    # [LED:verde]
                    cor = params.lower()
                    # robot_server espera "Verde", "Vermelho" etc
                    map_cor = {
                        "vermelho": "Vermelho",
                        "verde": "Verde",
                        "azul": "Azul",
                        "branco": "Branco",
                        "off": "Off",
                    }
                    cor_robot = map_cor.get(cor, "Off")
                    cmd_msg = {"type": "led", "payload": {"color": cor_robot}}
                    self.send_cmd(cmd_msg)

                elif cmd == "CAMERA":
                    # [CAMERA:centro] ou [CAMERA:olhar,x,y]
                    partes = [p.strip() for p in params.split(",")]
                    acao = partes[0].lower()
                    if acao == "centro":
                        # pan/tilt = 0,0
                        cmd_msg = {"type": "joy_pan_tilt", "payload": {"x": 0.0, "y": 0.0}}
                        self.send_cmd(cmd_msg)
                    elif acao == "olhar" and len(partes) >= 3:
                        x = float(partes[1])
                        y = float(partes[2])
                        cmd_msg = {"type": "joy_pan_tilt", "payload": {"x": x, "y": y}}
                        self.send_cmd(cmd_msg)

                elif cmd == "MODO":
                    # [MODO:explorar_on], [MODO:explorar_off], [MODO:scan_toggle]
                    acao = params.lower()
                    if acao == "explorar_on" or acao == "explorar_off":
                        # toggle_explore alterna, então só chamamos 1x
                        cmd_msg = {"type": "toggle_explore", "payload": {}}
                        self.send_cmd(cmd_msg)
                    elif acao == "scan_toggle":
                        cmd_msg = {"type": "toggle_scan", "payload": {}}
                        self.send_cmd(cmd_msg)

            except Exception as e:
                print(f"[RobotCommandSender] Erro ao processar comando [{cmd}:{params}]: {e}")

        # Remove as tags da resposta para "falar"
        resposta_limpa = pattern.sub("", resposta).strip()
        return resposta_limpa


# ============================
# AGENTE DE VOZ PRINCIPAL
# ============================

class RaspbotVoiceAgent:
    def __init__(self):
        # 1) XVF3800 + gravador
        print("🎙️ Inicializando XVF3800...")
        self.doa = XVF3800DoaReader(
            default_energy_threshold=ENERGIA_MIN_FALA,
            smooth_alpha=0.5,
        )
        self.recorder = XVF3800AudioRecorder(
            doa_reader=self.doa,
            sample_rate=16000,
        )

        # 2) Whisper local (tiny)
        print("🧠 Carregando modelo Whisper local:", WHISPER_MODEL_NAME)
        self.whisper_model = whisper.load_model(WHISPER_MODEL_NAME)

        # 3) Cliente LLM
        print("🤖 Inicializando cliente LLM:", LLM_MODEL_NAME)
        self.llm = LLMClient(model=LLM_MODEL_NAME)

        # 4) Envio de comandos para robot_server
        self.cmd_sender = RobotCommandSender()

    def transcrever_uma_fala(self) -> str:
        """
        Usa o XVF3800AudioRecorder para gravar até silêncio e transcreve com Whisper.
        """
        audio_path = AUDIO_DIR / "fala_atual.wav"

        path = self.recorder.gravar_ate_silencio(
            output_path=str(audio_path),
            silencio_tempo=SILENCIO_TEMPO,
            energia_min_fala=ENERGIA_MIN_FALA,
            check_interval=0.1,
        )

        print("\n📝 Transcrevendo com Whisper...")
        result = self.whisper_model.transcribe(
            str(path),
            language="pt",
            fp16=False,
            verbose=False,
        )
        text = (result.get("text") or "").strip()

        print(f"   Você disse: {text!r}")
        return text


    def loop_conversa(self):
        """
        Loop principal:
        - Espera você falar
        - Transcreve
        - Manda pro LLM
        - Envia comandos pro robô
        - Imprime resposta (pode ligar TTS depois)
        """
        print("\n=======================================")
        print(" RASPBOT VOICE AGENT ATIVO")
        print(" - Fale algo, ele vai ouvir até silêncio,")
        print("   responder e mandar comandos pro robot_server.")
        print(" - Ctrl+C para sair.")
        print("=======================================\n")

        while True:
            try:
                print("\n🎧 Aguardando você falar...")
                texto_usuario = self.transcrever_uma_fala()

                if not texto_usuario:
                    print("   (Nada entendido, ignorando...)")
                    continue

                # Pequeno comando especial para encerrar
                if texto_usuario.lower() in ("tchau raspbot", "sair raspbot", "encerrar raspbot"):
                    print("Raspbot: Ok, encerrando por enquanto. Até mais! 👋")
                    break

                # Chama LLM
                print("🤖 Pensando resposta...")
                resposta = self.llm.generate(texto_usuario)
                print(f"   Resposta bruta do LLM: {resposta}")

                # Processa comandos e envia pro robot_server
                resposta_limpa = self.cmd_sender.process_response_and_send(resposta)

                # Aqui é onde você pode plugar TTS depois
                print(f"\nRaspbot: {resposta_limpa}\n")

            except KeyboardInterrupt:
                print("\n⚠️ Interrompido (Ctrl+C). Saindo...")
                break
            except Exception as e:
                print(f"\n❌ ERRO no loop de conversa: {e}")
                import traceback
                traceback.print_exc()
                time.sleep(1.0)


def main():
    agent = RaspbotVoiceAgent()
    agent.loop_conversa()


if __name__ == "__main__":
    main()
