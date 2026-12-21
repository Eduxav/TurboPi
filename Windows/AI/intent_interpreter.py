"""
intent_interpreter.py - Interpretador Avançado de Intenções
===========================================================

Detecta intenções complexas do usuário:
✅ Comandos com múltiplas ações
✅ Expressões vagas (requer esclarecimento)
✅ Contexto e histórico
✅ Sentimento e emoção
✅ Urgência (implícita)
"""

import re
from typing import Dict, List, Tuple, Optional
from enum import Enum


class IntentType(Enum):
    """Tipos de intenção do sistema"""
    MOVEMENT = "movement"          # Mover, virar, explorar
    LIGHTING = "lighting"          # LED, luz
    SOUND = "sound"                # Beep, som
    INFORMATION = "information"    # Perguntas, status
    AUTOMATION = "automation"      # Scan, modo autônomo
    CONFIRMATION = "confirmation"  # Sim, não, talvez
    CLARIFICATION = "clarification" # Ambíguo, precisa esclarecer
    KNOWLEDGE = "knowledge"        # Perguntas técnicas
    FEEDBACK = "feedback"          # Avaliação, sugestão
    IDLE = "idle"                  # Sem intenção clara


class Intent:
    """Representa uma intenção interpretada"""
    
    def __init__(self, intent_type: IntentType, confidence: float, 
                 action: Optional[str] = None, parameters: Optional[Dict] = None,
                 requires_clarification: bool = False, clarification_message: Optional[str] = None):
        self.intent_type = intent_type
        self.confidence = confidence  # 0.0 - 1.0
        self.action = action
        self.parameters = parameters or {}
        self.requires_clarification = requires_clarification
        self.clarification_message = clarification_message
        self.is_complex = False  # True se combina múltiplas ações
        self.requires_confirmation = False  # True se ação crítica
    
    def __repr__(self):
        return f"Intent({self.intent_type.value}, conf={self.confidence:.2f}, action={self.action})"


class IntentInterpreter:
    """Interpreta texto do usuário em intenções estruturadas"""
    
    def __init__(self):
        # Padrões de movimentação
        self.movement_patterns = {
            'frente': {
                'keywords': ['frente', 'pra frente', 'para frente', 'vai', 'andar', 'forward', 'ahead'],
                'parameters': {'direction': 'forward', 'speed': 'normal'}
            },
            'trás': {
                'keywords': ['trás', 'trasé', 'para trás', 'pra trás', 'ré', 're', 'back', 'backward'],
                'parameters': {'direction': 'backward', 'speed': 'normal'}
            },
            'direita': {
                'keywords': ['direita', 'pra direita', 'para direita', 'right', 'virar direita'],
                'parameters': {'direction': 'right'}
            },
            'esquerda': {
                'keywords': ['esquerda', 'pra esquerda', 'para esquerda', 'left', 'virar esquerda'],
                'parameters': {'direction': 'left'}
            },
            'girar': {
                'keywords': ['girar', 'rodar', 'spin', 'rotacionar'],
                'parameters': {'action': 'rotate'}
            },
            'parar': {
                'keywords': ['parar', 'para', 'pare', 'stop', 'freia', 'congela', 'quieto'],
                'parameters': {'action': 'stop'}
            },
        }
        
        # Padrões de lighting
        self.lighting_patterns = {
            'branco': ['luz', 'branco', 'white', 'ligabanda', 'acende'],
            'vermelho': ['vermelho', 'red', 'danger', 'alerta'],
            'verde': ['verde', 'green', 'ok', 'sucesso'],
            'azul': ['azul', 'blue', 'info'],
            'off': ['apaga', 'desliga', 'off', 'luz off'],
        }
        
        # Padrões de som
        self.sound_patterns = {
            'beep': ['bip', 'beep', 'apita', 'som', 'som simples'],
            'ok': ['ok', 'confirmar', 'tá bom', 'som ok'],
            'erro': ['erro', 'erroalarm', 'alarme', 'som erro'],
        }
        
        # Padrões de informação
        self.info_patterns = {
            'status': ['como você está', 'status', 'diagnostico', 'tudo bem'],
            'battery': ['bateria', 'carga', 'quanto', 'energy', 'power'],
            'capabilities': ['o que você faz', 'quais são seus comandos', 'me mostre'],
        }
        
        # Palavras indicadoras de emoção/urgência
        self.urgency_words = {
            'high': ['rápido', 'rápida', 'urgente', 'já', 'agora', 'agora mesmo'],
            'low': ['depois', 'quando tiver tempo', 'lentamente', 'devagar'],
        }
        
        # Palavras de confirmação
        self.confirmation_words = {
            'yes': ['sim', 'yes', 'vou', 'gogo', 'bora', 'claro', 'pode ser'],
            'no': ['não', 'nao', 'nem', 'nada disso'],
            'maybe': ['talvez', 'depois', 'mais tarde', 'mais tarde não sei'],
        }

    def _normalize_spaces(self, text: str) -> str:
        return re.sub(r"\s+", " ", (text or "").strip().lower())

    def _contains_phrase(self, text: str, phrase: str) -> bool:
        phrase = (phrase or "").strip().lower()
        if not phrase:
            return False
        if " " in phrase:
            pattern = r"(?<!\w)" + re.escape(phrase).replace(r"\ ", r"\s+") + r"(?!\w)"
            return re.search(pattern, text) is not None
        return re.search(r"(?<!\w)" + re.escape(phrase) + r"(?!\w)", text) is not None
    
    def interpret(self, user_text: str, context: Optional[Dict] = None) -> Intent:
        """
        Interpreta o texto do usuário em uma intenção
        
        Args:
            user_text: Texto do usuário
            context: Contexto anterior (histórico, preferências, etc)
        
        Returns:
            Intent com tipo, ação e confiança
        """
        text = user_text.lower().strip()
        
        if not text or len(text) < 2:
            return Intent(IntentType.IDLE, 0.0)
        
        # 1) Verifica tipos de intenção em ordem de prioridade
        
        # Confirmação (alta prioridade)
        result = self._check_confirmation(text)
        if result:
            return result
        
        # Movimento
        result = self._check_movement(text)
        if result and result.confidence > 0.7:
            return result
        
        # Lighting
        result = self._check_lighting(text)
        if result and result.confidence > 0.7:
            return result
        
        # Som
        result = self._check_sound(text)
        if result and result.confidence > 0.7:
            return result
        
        # Informação/conhecimento
        result = self._check_information(text)
        if result and result.confidence > 0.7:
            return result
        
        # Automação
        result = self._check_automation(text)
        if result and result.confidence > 0.7:
            return result
        
        # Feedback
        result = self._check_feedback(text)
        if result:
            return result
        
        # Se chegou aqui, é ambíguo - requer esclarecimento
        return Intent(
            IntentType.CLARIFICATION,
            0.3,
            requires_clarification=True,
            clarification_message="Não entendi bem o que você quer. Pode ser mais específico?"
        )
    
    def _check_confirmation(self, text: str) -> Optional[Intent]:
        """Detecta confirmações yes/no/maybe"""
        text_n = self._normalize_spaces(text)
        token_count = len(re.findall(r"[a-zA-ZÀ-ÿ']+", text_n))

        # Evita falso positivo em frases longas (ex.: "... no Twitter ...").
        # Confirmação costuma ser curta (sim/não/talvez etc.).
        if token_count > 6:
            return None

        for yes_word in self.confirmation_words['yes']:
            if self._contains_phrase(text_n, yes_word):
                return Intent(IntentType.CONFIRMATION, 0.95, action='yes')
        
        for no_word in self.confirmation_words['no']:
            if self._contains_phrase(text_n, no_word):
                return Intent(IntentType.CONFIRMATION, 0.95, action='no')
        
        for maybe_word in self.confirmation_words['maybe']:
            if self._contains_phrase(text_n, maybe_word):
                return Intent(IntentType.CONFIRMATION, 0.7, action='maybe')
        
        return None
    
    def _check_movement(self, text: str) -> Optional[Intent]:
        """Detecta intenções de movimento"""
        best_match = None
        best_score = 0.0
        best_params = {}
        
        for action, pattern in self.movement_patterns.items():
            for keyword in pattern['keywords']:
                if keyword in text:
                    score = 0.85 + (0.1 if len(keyword) > 3 else 0)  # Bonus para keywords longas
                    if score > best_score:
                        best_score = score
                        best_match = action
                        best_params = pattern['parameters'].copy()
        
        if best_match:
            # Detecta modificadores (rápido, lento)
            if any(word in text for word in self.urgency_words['high']):
                best_params['speed'] = 'fast'
            elif any(word in text for word in self.urgency_words['low']):
                best_params['speed'] = 'slow'
            
            return Intent(
                IntentType.MOVEMENT,
                best_score,
                action=best_match,
                parameters=best_params
            )
        
        return None
    
    def _check_lighting(self, text: str) -> Optional[Intent]:
        """Detecta intenções de lighting"""
        for color, keywords in self.lighting_patterns.items():
            for keyword in keywords:
                if keyword in text:
                    confidence = 0.8 + (0.1 if 'luz' in text or 'led' in text else 0)
                    return Intent(
                        IntentType.LIGHTING,
                        confidence,
                        action=f'led_{color}',
                        parameters={'color': color}
                    )
        
        return None
    
    def _check_sound(self, text: str) -> Optional[Intent]:
        """Detecta intenções de som"""
        for sound, keywords in self.sound_patterns.items():
            for keyword in keywords:
                if keyword in text:
                    return Intent(
                        IntentType.SOUND,
                        0.85,
                        action=f'sound_{sound}',
                        parameters={'sound': sound}
                    )
        
        return None
    
    def _check_information(self, text: str) -> Optional[Intent]:
        """Detecta perguntas de informação/conhecimento"""
        # Padrões de pergunta
        if '?' in text or any(word in text for word in 
                             ['qual', 'como', 'por que', 'porque', 'quanto', 'when', 'what', 'how']):
            
            # Perguntas técnicas/automotivas
            if any(word in text for word in ['bateria', 'motor', 'eletrific', 'tesla', 'byd', 'mercado']):
                return Intent(
                    IntentType.KNOWLEDGE,
                    0.9,
                    action='answer_technical',
                    parameters={'topic': self._extract_topic(text)}
                )
            
            # Perguntas de status
            for pattern, action in self.info_patterns.items():
                if any(keyword in text for keyword in action):
                    return Intent(
                        IntentType.INFORMATION,
                        0.85,
                        action=pattern,
                        parameters={'query': pattern}
                    )
        
        return None
    
    def _check_automation(self, text: str) -> Optional[Intent]:
        """Detecta automação (scan, explorar)"""
        if 'scan' in text or 'varredura' in text or 'varrer' in text:
            return Intent(IntentType.AUTOMATION, 0.9, action='scan')
        
        if 'explorar' in text or 'exploração' in text or 'autonomo' in text or 'autônomo' in text:
            return Intent(IntentType.AUTOMATION, 0.9, action='explore')
        
        return None
    
    def _check_feedback(self, text: str) -> Optional[Intent]:
        """Detecta feedback/avaliação do usuário"""
        if any(word in text for word in ['obrigado', 'obrigada', 'valeu', 'thanks', 'bom', 'legal']):
            return Intent(IntentType.FEEDBACK, 0.8, action='positive_feedback')
        
        if any(word in text for word in ['ruim', 'bad', 'problema', 'erro', 'quebrou', 'não gostei']):
            return Intent(IntentType.FEEDBACK, 0.8, action='negative_feedback')
        
        if any(word in text for word in ['sugestão', 'melhoria', 'melhorar', 'deveria', 'precisa']):
            return Intent(IntentType.FEEDBACK, 0.7, action='suggestion')
        
        return None
    
    def _extract_topic(self, text: str) -> str:
        """Extrai o tópico principal de um texto"""
        topics = {
            'bateria': ['bateria', 'lítio', 'lfp', 'kWh'],
            'motor': ['motor', 'propulsão', 'engine'],
            'mercado': ['tesla', 'byd', 'volkswagen', 'mercado'],
            'eletrificação': ['eletrific', 'elétrico', 'bev'],
        }
        
        text_lower = text.lower()
        for topic, keywords in topics.items():
            if any(kw in text_lower for kw in keywords):
                return topic
        
        return 'geral'
    
    def is_command_like(self, text: str) -> bool:
        """Retorna True se o texto parece ser um comando"""
        # Remove pontuação
        text = text.strip('.,!?')
        
        # Começa com verbo de ação?
        action_verbs = ['mova', 'vire', 'acenda', 'apague', 'liga', 'desliga', 'faz', 'corre', 'sai']
        if any(text.lower().startswith(verb) for verb in action_verbs):
            return True
        
        # Contém keywords de comando?
        command_keywords = ['frente', 'trás', 'luz', 'led', 'parar', 'virar', 'girar']
        if any(kw in text.lower() for kw in command_keywords):
            return True
        
        return False
    
    def is_question_like(self, text: str) -> bool:
        """Retorna True se o texto parece ser uma pergunta"""
        return '?' in text or any(word in text.lower() for word in 
                                 ['qual', 'como', 'por que', 'quando', 'onde', 'quem'])
    
    def requires_confirmation_intent(self, intent: Intent) -> bool:
        """Retorna True se essa intenção requer confirmação do usuário"""
        critical_actions = [IntentType.AUTOMATION, IntentType.MOVEMENT]
        if intent.intent_type in critical_actions:
            return intent.parameters.get('requires_confirm', True)
        return False
