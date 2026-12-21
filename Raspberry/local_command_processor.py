#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
local_command_processor.py - Processador de Comandos Locais Inteligente

Processa comandos simples INSTANTANEAMENTE sem precisar do PC/LLM
Usa memória para aprender novos padrões
"""

import re
from typing import Tuple, Dict, Optional, List
from enum import Enum


class CommandType(Enum):
    """Tipos de comandos"""
    STOP = "stop"
    MOVEMENT = "movement"
    ROTATION = "rotation"
    SPEED = "speed"
    LED = "led"
    CAMERA = "camera"
    SOUND = "sound"
    STATUS = "status"
    BATTERY = "battery"
    UNKNOWN = "unknown"


class LocalCommandProcessor:
    """
    Processador inteligente de comandos locais
    
    Características:
    - Pattern matching otimizado com regex
    - Aprende com memória de usuário
    - Detecta variações e gírias
    - Ultra-rápido (<10ms)
    """
    
    def __init__(self, memory=None, enable_voice_feedback: bool = False):
        self.memory = memory
        self.enable_voice_feedback = enable_voice_feedback
        
        # Padrões compilados para performance
        self._compile_patterns()
        
        # Stats
        self.stats = {
            'total_processed': 0,
            'local_executed': 0,
            'sent_to_pc': 0,
        }
    
    def _compile_patterns(self):
        """Compila regex patterns para máxima performance"""
        
        # STOP - ULTRA PRIORITÁRIO
        self.stop_patterns = [
            re.compile(r'\b(para|parar|stop|pare|para[ír])\b', re.I),
        ]
        
        # MOVIMENTO FRENTE
        self.forward_patterns = [
            re.compile(r'\b(frente|avança|avan[cç]a|ir\s+(?:pra\s+)?frente)\b', re.I),
            re.compile(r'\b(vai?|anda|move?|segue?)\b.*\b(frente|pra\s+frente)\b', re.I),
        ]
        
        # MOVIMENTO TRÁS
        self.backward_patterns = [
            re.compile(r'\b(tr[aá]s|voltar?|r[eé]|volta)\b', re.I),
            re.compile(r'\b(vai?|anda)\b.*\b(tr[aá]s|pra\s+tr[aá]s)\b', re.I),
        ]
        
        # ROTAÇÃO ESQUERDA
        self.left_patterns = [
            re.compile(r'\b(esquerda|[àa]\s+esquerda)\b', re.I),
            re.compile(r'\b(vir[ae]?|gir[ae]?|rod[ae]?)\b.*\b(esquerda|[àa]\s+esquerda)\b', re.I),
        ]
        
        # ROTAÇÃO DIREITA
        self.right_patterns = [
            re.compile(r'\b(direita|[àa]\s+direita)\b', re.I),
            re.compile(r'\b(vir[ae]?|gir[ae]?|rod[ae]?)\b.*\b(direita|[àa]\s+direita)\b', re.I),
        ]
        
        # VELOCIDADE
        self.faster_patterns = [
            re.compile(r'\b(mais\s+r[aá]pido|acelera|r[aá]pido|depressa)\b', re.I),
        ]
        
        self.slower_patterns = [
            re.compile(r'\b(mais\s+devagar|desacelera|devagar|lento|piano)\b', re.I),
        ]
        
        # LED - CORES
        self.led_patterns = {
            'branco': re.compile(r'\b(branca?|branco)\b', re.I),
            'vermelho': re.compile(r'\b(vermelha?|vermelho)\b', re.I),
            'verde': re.compile(r'\b(verde)\b', re.I),
            'azul': re.compile(r'\b(azul)\b', re.I),
            'amarelo': re.compile(r'\b(amarela?|amarelo)\b', re.I),
            'roxo': re.compile(r'\b(roxa?|roxo|violeta)\b', re.I),
        }
        
        # LED - AÇÃO
        self.led_on_pattern = re.compile(
            r'\b(liga|acende|ativa|luz|led|l[ei]de?)\b', re.I
        )
        self.led_off_pattern = re.compile(
            r'\b(desliga|apaga|desativa)\b.*\b(luz|led)\b', re.I
        )
        
        # STATUS/BATERIA
        self.battery_patterns = [
            re.compile(r'\b(bateria|carga|energia)\b', re.I),
        ]
        
        self.status_patterns = [
            re.compile(r'\b(como\s+voc[eê]\s+est[aá]|status|tudo\s+bem)\b', re.I),
        ]
        
        # CÂMERA
        self.camera_yes_pattern = re.compile(r'\b(sim|concord[oa]|positivo)\b', re.I)
        self.camera_no_pattern = re.compile(r'\b(n[ãa]o|discord[oa]|negativo)\b', re.I)
        self.camera_center_pattern = re.compile(r'\b(centr[oa]|olha|ver)\b', re.I)
        
        # SOM
        self.sound_patterns = [
            re.compile(r'\b(beep|bip|apito|som)\b', re.I),
        ]
    
    def process(self, text: str) -> Tuple[bool, Dict]:
        """
        Processa texto e tenta executar comando local
        
        Args:
            text: Texto transcrito do usuário
        
        Returns:
            (processed, result_dict)
            - processed: True se executou localmente
            - result_dict: {
                'type': CommandType,
                'action': str,
                'response_text': str,
                'command': str  # Formato [COMANDO:...]
              }
        """
        
        self.stats['total_processed'] += 1
        
        text_clean = text.strip()
        
        # 1. VERIFICA PADRÕES APRENDIDOS NA MEMÓRIA
        if self.memory:
            learned = self.memory.get_pattern_interpretation(text_clean)
            if learned:
                # Reprocessa com interpretação aprendida
                return self.process(learned)
        
        # 2. STOP (MÁXIMA PRIORIDADE)
        if self._match_any(text_clean, self.stop_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.STOP,
                'action': 'stop',
                'response_text': 'Parando!',
                'command': 'PARAR',
            }
        
        # 3. MOVIMENTO
        if self._match_any(text_clean, self.forward_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.MOVEMENT,
                'action': 'forward',
                'response_text': 'Indo!',
                'command': 'MOVER:frente,15',
            }
        
        if self._match_any(text_clean, self.backward_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.MOVEMENT,
                'action': 'backward',
                'response_text': 'Voltando!',
                'command': 'MOVER:tras,10',
            }
        
        # 4. ROTAÇÃO
        if self._match_any(text_clean, self.left_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.ROTATION,
                'action': 'left',
                'response_text': 'Girando à esquerda!',
                'command': 'RODAR:esquerda,1.0',
            }
        
        if self._match_any(text_clean, self.right_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.ROTATION,
                'action': 'right',
                'response_text': 'Girando à direita!',
                'command': 'RODAR:direita,1.0',
            }
        
        # 5. VELOCIDADE
        if self._match_any(text_clean, self.faster_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.SPEED,
                'action': 'faster',
                'response_text': 'Acelerando!',
                'command': 'VELOCIDADE:+5',
            }
        
        if self._match_any(text_clean, self.slower_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.SPEED,
                'action': 'slower',
                'response_text': 'Mais devagar!',
                'command': 'VELOCIDADE:-5',
            }
        
        # 6. LED
        led_result = self._process_led(text_clean)
        if led_result:
            self.stats['local_executed'] += 1
            return True, led_result
        
        # 7. BATERIA
        if self._match_any(text_clean, self.battery_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.BATTERY,
                'action': 'battery',
                'response_text': 'Verificando bateria...',
                'command': 'STATUS:bateria',
            }
        
        # 8. STATUS
        if self._match_any(text_clean, self.status_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.STATUS,
                'action': 'status',
                'response_text': '100% operacional!',
                'command': 'STATUS:geral',
            }
        
        # 9. SOM
        if self._match_any(text_clean, self.sound_patterns):
            self.stats['local_executed'] += 1
            return True, {
                'type': CommandType.SOUND,
                'action': 'beep',
                'response_text': 'Beep!',
                'command': 'SOM:beep',
            }
        
        # NÃO É COMANDO LOCAL - Enviar para PC
        self.stats['sent_to_pc'] += 1
        return False, {}
    
    def _process_led(self, text: str) -> Optional[Dict]:
        """Processa comandos de LED com cores"""
        
        # Verifica se está falando de LED
        if not (self.led_on_pattern.search(text) or 
                any(pattern.search(text) for pattern in self.led_patterns.values())):
            return None
        
        # OFF
        if self.led_off_pattern.search(text):
            return {
                'type': CommandType.LED,
                'action': 'off',
                'response_text': 'Luz apagada!',
                'command': 'LED:off',
            }
        
        # Detecta cor
        detected_color = None
        for color, pattern in self.led_patterns.items():
            if pattern.search(text):
                detected_color = color
                break
        
        # Se não detectou cor, assume branco (padrão)
        if not detected_color:
            detected_color = 'branco'
        
        return {
            'type': CommandType.LED,
            'action': f'led_{detected_color}',
            'response_text': f'LED {detected_color}!',
            'command': f'LED:{detected_color}',
        }
    
    def _match_any(self, text: str, patterns: List[re.Pattern]) -> bool:
        """Verifica se texto casa com algum pattern"""
        return any(pattern.search(text) for pattern in patterns)
    
    def add_custom_pattern(self, phrase: str, command_dict: Dict):
        """
        Adiciona padrão customizado aprendido
        
        Args:
            phrase: Frase do usuário
            command_dict: Dicionário de comando (igual retorno de process)
        """
        if self.memory:
            self.memory.add_correction(
                wrong_text=phrase,
                correct_text=command_dict['command']
            )
    
    def get_stats(self) -> Dict:
        """Retorna estatísticas de uso"""
        total = self.stats['total_processed']
        if total == 0:
            return self.stats
        
        return {
            **self.stats,
            'local_rate': self.stats['local_executed'] / total,
            'pc_rate': self.stats['sent_to_pc'] / total,
        }


# ==========================
# PROCESSADOR AVANÇADO (para PC, pós-Whisper)
# ==========================

class EnhancedCommandProcessor:
    """
    Processador mais sofisticado que roda NO PC após Whisper
    Usa NLP mais pesado para detectar intenções
    """
    
    def __init__(self, memory=None):
        self.memory = memory
        self.local_proc = LocalCommandProcessor(memory)
    
    def process(self, text: str) -> Tuple[bool, Dict]:
        """
        Tenta processar com técnicas avançadas
        
        Returns:
            (is_command, command_dict)
        """
        
        # 1. Tenta processamento local primeiro
        is_local, result = self.local_proc.process(text)
        if is_local:
            result['source'] = 'pattern_match'
            result['confidence'] = 0.9
            return True, result
        
        # 2. Análise contextual baseada em histórico
        if self.memory:
            contextual = self._contextual_analysis(text)
            if contextual:
                return True, contextual
        
        # 3. Detecção fuzzy de intenção
        fuzzy = self._fuzzy_intent_detection(text)
        if fuzzy:
            return True, fuzzy
        
        # Não é comando
        return False, {}
    
    def _contextual_analysis(self, text: str) -> Optional[Dict]:
        """Analisa intenção baseado no contexto histórico"""
        
        # Exemplo: "de novo" → repete último comando
        if re.search(r'\b(de\s+novo|repete|novamente|outra\s+vez)\b', text, re.I):
            history = self.memory.memory["context"]["conversation_history"]
            if history:
                last = history[-1]
                if last.get('commands'):
                    return {
                        'type': CommandType.UNKNOWN,
                        'action': 'repeat',
                        'response_text': 'Repetindo!',
                        'command': last['commands'][0],
                        'source': 'context',
                        'confidence': 0.8,
                    }
        
        # "o mesmo" / "igual antes"
        if re.search(r'\b(o\s+mesmo|igual|como\s+antes)\b', text, re.I):
            # Similar ao acima
            pass
        
        return None
    
    def _fuzzy_intent_detection(self, text: str) -> Optional[Dict]:
        """Detecta intenção com matching fuzzy"""
        
        text_lower = text.lower()
        
        # Detecta pedidos implícitos de movimento
        if any(word in text_lower for word in ['lá', 'ali', 'aqui']):
            if 'vem' in text_lower or 'chega' in text_lower:
                return {
                    'type': CommandType.MOVEMENT,
                    'action': 'forward',
                    'response_text': 'Indo!',
                    'command': 'MOVER:frente,15',
                    'source': 'fuzzy',
                    'confidence': 0.7,
                }
        
        # "dá uma luz" → LED
        if re.search(r'd[aá]\s+uma\s+luz', text_lower):
            return {
                'type': CommandType.LED,
                'action': 'led_branco',
                'response_text': 'Iluminando!',
                'command': 'LED:branco',
                'source': 'fuzzy',
                'confidence': 0.8,
            }
        
        return None
