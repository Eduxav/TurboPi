#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
TurboPi Voice System - VERSÃO CORRIGIDA
Sistema de voz robusto com fallback para espeak direto
"""

import subprocess
import os
import tempfile
from threading import Thread
from queue import Queue
import time
import re

def _run(cmd: list[str]) -> str:
    return subprocess.check_output(cmd, stderr=subprocess.STDOUT, text=True)

def alsa_set_volume_like_alsamixer(
    volume_percent: int,
    card: int | None = None,
    preferred_controls: tuple[str, ...] = ("PCM", "Speaker", "Master", "Digital", "Headphone"),
    debug: bool = True,
) -> bool:
    """
    Ajusta volume ALSA como você faria no alsamixer.
    - Usa amixer (mesmo mixer do alsamixer).
    - Se card=None, tenta escolher automaticamente um card "USB" se existir, senão card 0.
    - Procura controles comuns (PCM/Speaker/Master/...) e ajusta o primeiro encontrado.
    """

    vol = max(0, min(200, int(volume_percent)))

    # 1) Auto-detect card se não foi informado
    if card is None:
        try:
            cards_txt = _run(["aplay", "-l"])
            # tenta achar card de USB (por ex: XVF3800)
            m = re.search(r"card\s+(\d+):.*USB", cards_txt, re.IGNORECASE)
            if m:
                card = int(m.group(1))
            else:
                # fallback: pega o primeiro card listado
                m2 = re.search(r"card\s+(\d+):", cards_txt)
                card = int(m2.group(1)) if m2 else 0
        except Exception:
            card = 0

    # 2) Lista controles do card
    try:
        scontrols = _run(["amixer", "-c", str(card), "scontrols"])
    except Exception as e:
        if debug:
            print(f"[alsa] falha listando scontrols do card {card}: {e}")
        return False

    # Ex: Simple mixer control 'PCM',0
    controls = re.findall(r"Simple mixer control '([^']+)'", scontrols)

    if debug:
        print(f"[alsa] card={card} controls={controls}")

    # 3) Escolhe o melhor controle disponível
    chosen = None
    # tenta bater por nome “preferido” (case-insensitive)
    lower_map = {c.lower(): c for c in controls}
    for pref in preferred_controls:
        if pref.lower() in lower_map:
            chosen = lower_map[pref.lower()]
            break

    # se nenhum preferido, tenta o primeiro controle (às vezes é “Playback” etc.)
    if chosen is None and controls:
        chosen = controls[0]

    if chosen is None:
        if debug:
            print(f"[alsa] nenhum controle encontrado no card {card}")
        return False

    # 4) Ajusta volume
    try:
        out = _run(["amixer", "-c", str(card), "set", chosen, f"{vol}%"])
        if debug:
            print(f"[alsa] set {chosen} -> {vol}% (card {card})")
            # opcional: imprime 1 linha do retorno
            print(out.strip().splitlines()[-1] if out.strip().splitlines() else out.strip())
        return True
    except Exception as e:
        if debug:
            print(f"[alsa] falha setando {chosen} no card {card}: {e}")
        return False

class TurboPiVoice:
    """
    Sistema de voz para TurboPi com fallback robusto
    - Tenta pyttsx3 primeiro
    - Se falhar, usa espeak direto
    - Suporta múltiplos estilos
    """
    
    def __init__(self, voice_type='normal', lang='pt'):
        """
        Inicializa o sistema de voz
        
        Args:
            voice_type: 'normal', 'robotic', 'cute', 'serious'
            lang: 'pt' para português, 'en' para inglês
        """
        self.voice_type = voice_type
        self.lang = lang
        self.enabled = True
        
        # Tenta inicializar pyttsx3
        self.use_pyttsx3 = False
        self.engine = None
        
        try:
            import pyttsx3
            self.engine = pyttsx3.init(driverName='espeak')
            
            # Testa se consegue falar
            voices = self.engine.getProperty('voices')
            if voices and len(voices) > 0:
                # Usa primeira voz disponível (evita erro de voz específica)
                self.engine.setProperty('voice', voices[0].id)
                self._setup_pyttsx3_voice()
                self.use_pyttsx3 = True
                print(f"✓ pyttsx3 inicializado com sucesso (voz: {voices[0].name})")
            else:
                print("⚠️  pyttsx3: Nenhuma voz encontrada, usando espeak direto")
        except Exception as e:
            print(f"⚠️  pyttsx3 não disponível: {e}")
            print("   Usando espeak direto")
        
        # Configurações para espeak direto
        self.espeak_config = self._get_espeak_config()
        
        # Verifica se sox está disponível (para efeitos robóticos)
        self.sox_available = self._check_command('sox')
        if voice_type == 'robotic' and not self.sox_available:
            print("⚠️  Sox não disponível. Use: sudo apt-get install sox")
            print("   Usando voz normal ao invés de robotic")
            self.voice_type = 'normal'
        
        # Verifica espeak
        if not self._check_command('espeak'):
            print("❌ ERRO: espeak não está instalado!")
            print("   Execute: sudo apt-get install espeak")
            self.enabled = False
        
        # Fila para fala assíncrona
        self.speech_queue = Queue()
        self.speech_thread = Thread(target=self._speech_worker, daemon=True)
        self.speech_thread.start()
        self.pulse_sink = self._pick_sink(prefer_substr=("usb", "analog-stereo"))
        # se você tiver uma caixa USB separada, troque prefer_substr para bater nela
        # exemplo: ("JBL", "UAC", "C-Media", "speaker", "usb")

        print(f"✓ Modo: {'pyttsx3' if self.use_pyttsx3 else 'espeak direto'}, "
              f"Tipo: {voice_type}, Idioma: {lang}")
    
    def _pick_sink(self, prefer_substr=("speaker", "usb", "audio")) -> str | None:
        try:
            out = subprocess.check_output(["pactl", "list", "short", "sinks"], text=True)
            # formato: index \t name \t driver \t format \t state
            sinks = []
            for line in out.splitlines():
                parts = line.split("\t")
                if len(parts) >= 2:
                    sinks.append(parts[1])
            if not sinks:
                return None

            # prioridade: qualquer sink que contenha algum prefer_substr
            for sub in prefer_substr:
                for s in sinks:
                    if sub.lower() in s.lower():
                        return s

            # fallback: default sink
            info = subprocess.check_output(["pactl", "info"], text=True)
            for line in info.splitlines():
                if "Default Sink:" in line:
                    return line.split(":", 1)[1].strip()
            return sinks[0]
        except Exception:
            return None

    def _check_command(self, command: str) -> bool:
        """Verifica se um comando está disponível"""
        try:
            subprocess.run([command, '--version'], 
                         capture_output=True, 
                         check=True,
                         timeout=2)
            return True
        except (subprocess.CalledProcessError, FileNotFoundError, subprocess.TimeoutExpired):
            return False
    
    def _get_espeak_config(self) -> dict:
        """Retorna configuração do espeak baseado no tipo de voz"""
        
        # Mapeia idioma para código espeak
        lang_map = {
            'pt': 'pt-br',
            'pt-br': 'pt-br',
            'en': 'en',
            'es': 'es',
        }
        
        espeak_lang = lang_map.get(self.lang, 'pt-br')
        
        # Configurações por tipo
        configs = {
            'cute': {
                'speed': 180,      # Palavras por minuto
                'pitch': 70,       # 0-99, mais alto = mais agudo
                'volume': 100,     # 0-200
                'lang': espeak_lang,
            },
            'serious': {
                'speed': 140,
                'pitch': 30,       # Mais grave
                'volume': 90,
                'lang': espeak_lang,
            },
            'robotic': {
                'speed': 160,
                'pitch': 50,
                'volume': 100,
                'lang': espeak_lang,
            },
            'normal': {
                'speed': 160,
                'pitch': 50,
                'volume': 100,
                'lang': espeak_lang,
            }
        }
        
        return configs.get(self.voice_type, configs['normal'])
    
    def _setup_pyttsx3_voice(self):
        """Configura voz do pyttsx3"""
        if not self.engine:
            return
        
        configs = {
            'cute': {'rate': 180, 'volume': 0.95},
            'serious': {'rate': 140, 'volume': 0.85},
            'robotic': {'rate': 160, 'volume': 0.9},
            'normal': {'rate': 160, 'volume': 0.9}
        }
        
        config = configs.get(self.voice_type, configs['normal'])
        
        try:
            self.engine.setProperty('rate', config['rate'])
            self.engine.setProperty('volume', config['volume'])
        except Exception as e:
            print(f"⚠️  Erro ao configurar voz: {e}")
    
    def speak(self, text: str, blocking=False, priority=False):
        """
        Fala o texto
        
        Args:
            text: Texto para falar
            blocking: Se True, espera terminar antes de retornar
            priority: Se True, limpa fila e fala imediatamente
        """
        if not self.enabled or not text or not text.strip():
            return
        
        if priority:
            # Limpa fila e fala agora
            while not self.speech_queue.empty():
                try:
                    self.speech_queue.get_nowait()
                except:
                    break
            self._speak_now(text)
        elif blocking:
            self._speak_now(text)
        else:
            self.speech_queue.put(text)
    
    def _speak_now(self, text: str):
        """Fala imediatamente"""
        if self.voice_type == 'robotic' and self.sox_available:
            self._speak_robotic(text)
        elif self.use_pyttsx3:
            self._speak_pyttsx3(text)
        else:
            self._speak_espeak(text)
    
    def _speak_pyttsx3(self, text: str):
        """Fala usando pyttsx3"""
        try:
            self.engine.say(text)
            self.engine.runAndWait()
        except Exception as e:
            print(f"⚠️  Erro pyttsx3: {e}, usando espeak")
            self._speak_espeak(text)
    
    def _speak_espeak(self, text: str):
        """Fala usando espeak direto"""
        try:
            cfg = self.espeak_config
            
            cmd = [
                'espeak',
                '-v', cfg['lang'],
                '-s', str(cfg['speed']),
                '-p', str(cfg['pitch']),
                '-a', str(cfg['volume']),
                text
            ]
            
            subprocess.run(cmd, check=True, timeout=30)
            
        except subprocess.TimeoutExpired:
            print("⚠️  Timeout ao falar")
        except subprocess.CalledProcessError as e:
            print(f"⚠️  Erro espeak: {e}")
        except Exception as e:
            print(f"⚠️  Erro inesperado: {e}")
    
    def _speak_robotic(self, text: str):
        """Fala com efeito robótico usando sox"""
        temp_base = None
        temp_robot = None
        
        try:
            # Cria arquivos temporários
            with tempfile.NamedTemporaryFile(suffix='.wav', delete=False) as f:
                temp_base = f.name
            
            with tempfile.NamedTemporaryFile(suffix='.wav', delete=False) as f:
                temp_robot = f.name
            
            # Gera voz base com espeak
            cfg = self.espeak_config
            cmd_espeak = [
                'espeak',
                '-v', cfg['lang'],
                '-s', str(cfg['speed']),
                '-p', str(cfg['pitch']),
                '-a', str(cfg['volume']),
                '-w', temp_base,  # Salva em arquivo
                text
            ]
            
            subprocess.run(cmd_espeak, check=True, timeout=10)
            
            # Aplica efeito robótico
            cmd_sox = [
                'sox', temp_base, temp_robot,
                'echo', '0.8', '0.88', '60', '0.4',
                'pitch', '-80',
                'overdrive', '8',
            ]
            
            subprocess.run(cmd_sox, check=True, timeout=5)
            
            # Toca
            subprocess.run(['aplay', '-q', temp_robot], timeout=30)
            
        except subprocess.TimeoutExpired:
            print("⚠️  Timeout ao processar voz robótica")
            self._speak_espeak(text)
        except Exception as e:
            print(f"⚠️  Erro voz robótica: {e}")
            self._speak_espeak(text)
        finally:
            # Limpa arquivos temporários
            for temp_file in [temp_base, temp_robot]:
                if temp_file and os.path.exists(temp_file):
                    try:
                        os.remove(temp_file)
                    except:
                        pass
    
    def _speech_worker(self):
        """Worker thread para fala assíncrona"""
        while True:
            text = self.speech_queue.get()
            if text is None:
                break
            try:
                self._speak_now(text)
            except Exception as e:
                print(f"⚠️  Erro no worker: {e}")
            finally:
                self.speech_queue.task_done()
    
    def stop(self):
        """Para a fala"""
        if self.use_pyttsx3 and self.engine:
            try:
                self.engine.stop()
            except:
                pass
        
        # Para thread
        self.speech_queue.put(None)
        self.speech_thread.join(timeout=2.0)
    
    def wait_until_done(self):
        """Espera até terminar todas as falas"""
        self.speech_queue.join()
    
    def clear_queue(self):
        """Limpa fila de fala"""
        while not self.speech_queue.empty():
            try:
                self.speech_queue.get_nowait()
                self.speech_queue.task_done()
            except:
                break
    
    def set_enabled(self, enabled: bool):
        """Ativa/desativa voz"""
        self.enabled = enabled
        if not enabled:
            self.clear_queue()


# ========== VERSÃO SIMPLIFICADA (SEM THREADING) ==========

class SimpleTurboPiVoice:
    """
    Versão simplificada sem threading - mais fácil de debugar
    Usa apenas espeak direto
    """
    
    def __init__(self, voice_type='normal', lang='pt-br'):
        self.voice_type = voice_type
        self.lang = lang
        self.config = self._get_config()
        
        # Verifica espeak
        if not self._check_espeak():
            print("❌ espeak não instalado! Execute:")
            print("   sudo apt-get install espeak")
            self.enabled = False
        else:
            self.enabled = True
            print(f"✓ Voz inicializada: {voice_type}, {lang}")
    
    def _check_espeak(self) -> bool:
        """Verifica se espeak está disponível"""
        try:
            subprocess.run(['espeak', '--version'], 
                         capture_output=True, 
                         check=True,
                         timeout=2)
            return True
        except:
            return False
    
    def _get_config(self) -> dict:
        """Retorna configuração do espeak"""
        configs = {
            'cute': {'speed': 180, 'pitch': 70, 'volume': 100},
            'serious': {'speed': 140, 'pitch': 30, 'volume': 90},
            'robotic': {'speed': 160, 'pitch': 50, 'volume': 100},
            'normal': {'speed': 160, 'pitch': 50, 'volume': 100}
        }
        return configs.get(self.voice_type, configs['normal'])
    
    def speak(self, text: str):
        """Fala o texto"""
        if not self.enabled or not text:
            return
        
        try:
            cmd = [
                'espeak',
                '-v', self.lang,
                '-s', str(self.config['speed']),
                '-p', str(self.config['pitch']),
                '-a', str(self.config['volume']),
                text
            ]
            
            subprocess.run(cmd, check=True, timeout=30)
            
        except Exception as e:
            print(f"⚠️  Erro ao falar: {e}")


# ========== TESTES ==========

def test_espeak_direct():
    """Testa espeak diretamente"""
    print("\n" + "="*60)
    print("TESTE DIRETO DO ESPEAK")
    print("="*60 + "\n")
    
    test_configs = [
        ("Normal", "pt-br", 160, 50, 100),
        ("Rápido/Agudo", "pt-br", 200, 70, 100),
        ("Lento/Grave", "pt-br", 120, 30, 90),
    ]
    
    texto = "Olá! Sou o TurboPi!"
    
    for name, lang, speed, pitch, volume in test_configs:
        print(f"Testando: {name}")
        cmd = [
            'espeak',
            '-v', lang,
            '-s', str(speed),
            '-p', str(pitch),
            '-a', str(volume),
            texto
        ]
        
        try:
            subprocess.run(cmd, check=True, timeout=10)
            print(f"  ✓ {name} OK")
            time.sleep(0.5)
        except Exception as e:
            print(f"  ✗ {name} Erro: {e}")
    
    print("\n" + "="*60 + "\n")


def test_simple_voice():
    """Testa versão simplificada"""
    print("\n" + "="*60)
    print("TESTE VERSÃO SIMPLIFICADA")
    print("="*60 + "\n")
    
    for style in ['normal', 'cute', 'serious']:
        print(f"\nTestando estilo: {style.upper()}")
        voice = SimpleTurboPiVoice(voice_type=style)
        
        if voice.enabled:
            voice.speak("Olá! Teste de voz.")
            time.sleep(0.5)
        else:
            print(f"  ✗ Voz não disponível")
    
    print("\n" + "="*60 + "\n")


def test_full_voice():
    """Testa versão completa"""
    print("\n" + "="*60)
    print("TESTE VERSÃO COMPLETA")
    print("="*60 + "\n")
    
    for style in ['normal', 'cute', 'serious', 'robotic']:
        print(f"\n--- Testando estilo: {style.upper()} ---")
        voice = TurboPiVoice(voice_type=style)
        
        if voice.enabled:
            voice.speak("Olá! Sou o TurboPi!", blocking=True)
            time.sleep(0.5)
        
        voice.stop()
    
    print("\n" + "="*60 + "\n")


def diagnostic():
    """Diagnóstico do sistema"""
    print("\n" + "="*60)
    print("DIAGNÓSTICO DO SISTEMA DE VOZ")
    print("="*60 + "\n")
    
    checks = [
        ("espeak", "espeak --version"),
        ("aplay", "aplay --version"),
        ("sox", "sox --version"),
    ]
    
    for name, cmd in checks:
        print(f"Verificando {name}...", end=" ")
        try:
            result = subprocess.run(
                cmd.split(),
                capture_output=True,
                timeout=2
            )
            if result.returncode == 0:
                version = result.stdout.decode().split('\n')[0]
                print(f"✓ OK ({version[:50]})")
            else:
                print(f"⚠️  Instalado mas com erro")
        except FileNotFoundError:
            print(f"✗ NÃO INSTALADO")
            if name == "espeak":
                print("  → sudo apt-get install espeak")
            elif name == "sox":
                print("  → sudo apt-get install sox")
        except Exception as e:
            print(f"✗ Erro: {e}")
    
    print("\n" + "="*60 + "\n")


if __name__ == "__main__":
    import sys
    
    if len(sys.argv) > 1:
        command = sys.argv[1]
        
        if command == 'diagnostic':
            diagnostic()
        elif command == 'test-espeak':
            test_espeak_direct()
        elif command == 'test-simple':
            test_simple_voice()
        elif command == 'test-full':
            test_full_voice()
        elif command == 'say' and len(sys.argv) > 2:
            text = ' '.join(sys.argv[2:])
            voice = SimpleTurboPiVoice(voice_type='normal')
            voice.speak(text)
        else:
            print("Comandos disponíveis:")
            print("  diagnostic   - Verifica sistema")
            print("  test-espeak  - Testa espeak direto")
            print("  test-simple  - Testa versão simplificada")
            print("  test-full    - Testa versão completa")
            print("  say <texto>  - Fala um texto")
    else:
        # Diagnóstico automático
        diagnostic()
        
        print("\nTeste rápido:")
        voice = SimpleTurboPiVoice(voice_type='normal')
        voice.speak("Sistema de voz funcionando!")
