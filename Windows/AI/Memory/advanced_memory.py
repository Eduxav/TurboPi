"""
advanced_memory.py - Sistema de Memória Avançado para RaspBot
============================================================

Funcionalidades:
✅ Reconhecimento de usuários (por padrão de voz / ID de câmera)
✅ Histórico persistente com contexto
✅ Aprendizado de preferências e padrões
✅ Personalidade evolutiva
✅ Sugestões de ações baseadas em histórico
"""

import json
import os
import time
from typing import Dict, List, Any, Optional, Tuple
from datetime import datetime, timedelta
from collections import defaultdict
import hashlib


class UserProfile:
    """Perfil de um usuário identificado"""
    
    def __init__(self, user_id: str, name: Optional[str] = None):
        self.user_id = user_id  # hash da voz ou ID de câmera
        self.name = name or f"Usuário_{user_id[:8]}"
        self.first_seen = time.time()
        self.last_seen = time.time()
        self.interaction_count = 0
        
        # Preferências aprendidas
        self.preferred_commands = defaultdict(int)  # comando -> frequência
        self.preferred_topics = defaultdict(int)  # tópico -> frequência
        self.voice_patterns = []  # padrões de voz do usuário
        self.camera_features = []  # features de detecção facial
        
        # Contexto pessoal
        self.personality_traits = {}  # traços de personalidade detectados
        self.interests = []  # tópicos de interesse
        self.recent_interactions = []  # últimas interações
        self.goals = []  # objetivos mencionados
        
        # Aprendizado
        self.command_success_rate = {}  # comando -> taxa de sucesso
        self.feedback_history = []  # avaliações do usuário
        self.improvements = {}  # melhorias sugeridas pelo usuário
        
    def add_interaction(self, interaction: Dict[str, Any]):
        """Registra uma nova interação e aprende com ela"""
        self.interaction_count += 1
        self.last_seen = time.time()
        
        # Atualiza histórico
        self.recent_interactions.append({
            'timestamp': time.time(),
            'user_text': interaction.get('user_text', ''),
            'robot_response': interaction.get('robot_response', ''),
            'commands': interaction.get('commands', []),
            'success': interaction.get('success', True),
            'user_satisfaction': interaction.get('satisfaction', None)
        })
        
        # Mantém apenas últimas 100 interações
        if len(self.recent_interactions) > 100:
            self.recent_interactions = self.recent_interactions[-100:]
        
        # Aprende preferências
        for cmd in interaction.get('commands', []):
            self.preferred_commands[cmd] += 1
        
        # Aprende tópicos
        for topic in interaction.get('topics', []):
            self.preferred_topics[topic] += 1
        
        # Aprende padrões de sucesso
        if 'commands' in interaction:
            for cmd in interaction['commands']:
                if cmd not in self.command_success_rate:
                    self.command_success_rate[cmd] = []
                self.command_success_rate[cmd].append(interaction.get('success', True))
    
    def get_preferences_summary(self) -> str:
        """Retorna um sumário das preferências do usuário"""
        lines = []
        
        if self.preferred_commands:
            top_cmds = sorted(self.preferred_commands.items(), key=lambda x: x[1], reverse=True)[:3]
            commands_str = ", ".join([f"{cmd} ({count}x)" for cmd, count in top_cmds])
            lines.append(f"Comandos favoritos: {commands_str}")
        
        if self.preferred_topics:
            top_topics = sorted(self.preferred_topics.items(), key=lambda x: x[1], reverse=True)[:3]
            topics_str = ", ".join([f"{topic} ({count}x)" for topic, count in top_topics])
            lines.append(f"Tópicos de interesse: {topics_str}")
        
        if self.interests:
            lines.append(f"Interesses mencionados: {', '.join(self.interests)}")
        
        if lines:
            return "\n".join(lines)
        return f"Usuário: {self.name} (interações: {self.interaction_count})"
    
    def should_suggest_action(self) -> Optional[str]:
        """Retorna uma ação sugerida baseada em padrões"""
        # Se usuário frequentemente pede para explorar, sugerir scan
        if self.preferred_commands.get('explorar', 0) > 2:
            return "explorar"
        
        # Se frequentemente liga LED, perguntar cor preferida
        if self.preferred_commands.get('led_branco', 0) + self.preferred_commands.get('led_azul', 0) > 1:
            return "led"
        
        return None
    
    def to_dict(self) -> Dict:
        """Serializa para JSON"""
        return {
            'user_id': self.user_id,
            'name': self.name,
            'first_seen': self.first_seen,
            'last_seen': self.last_seen,
            'interaction_count': self.interaction_count,
            'preferred_commands': dict(self.preferred_commands),
            'preferred_topics': dict(self.preferred_topics),
            'interests': self.interests,
            'goals': self.goals,
            'recent_interactions': self.recent_interactions[-20:],  # últimas 20
            'improvements': self.improvements,
        }
    
    @staticmethod
    def from_dict(data: Dict) -> 'UserProfile':
        """Desserializa de JSON"""
        profile = UserProfile(data['user_id'], data.get('name'))
        profile.first_seen = data.get('first_seen', time.time())
        profile.last_seen = data.get('last_seen', time.time())
        profile.interaction_count = data.get('interaction_count', 0)
        profile.preferred_commands = defaultdict(int, data.get('preferred_commands', {}))
        profile.preferred_topics = defaultdict(int, data.get('preferred_topics', {}))
        profile.interests = data.get('interests', [])
        profile.goals = data.get('goals', [])
        profile.recent_interactions = data.get('recent_interactions', [])
        profile.improvements = data.get('improvements', {})
        return profile


class AdvancedMemory:
    """Sistema de memória avançado com múltiplos usuários"""
    
    def __init__(self, memory_path: str):
        self.memory_path = memory_path
        self.users: Dict[str, UserProfile] = {}
        self.current_user_id: Optional[str] = None
        self.global_stats = {
            'total_interactions': 0,
            'total_commands_executed': 0,
            'total_users': 0,
            'system_uptime_start': time.time(),
        }
        self.knowledge_base = {
            'propulsion_topics': [],  # tópicos de propulsão aprendidos
            'market_trends': [],  # trends do mercado
            'competitor_data': [],  # dados de concorrentes
            'learned_patterns': [],  # padrões aprendidos
        }
        self._load()
    
    def _load(self):
        """Carrega memória do disco"""
        try:
            if os.path.exists(self.memory_path):
                with open(self.memory_path, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                    
                # Carrega usuários
                for user_data in data.get('users', []):
                    profile = UserProfile.from_dict(user_data)
                    self.users[profile.user_id] = profile
                
                self.global_stats = data.get('global_stats', self.global_stats)
                self.knowledge_base = data.get('knowledge_base', self.knowledge_base)
                
                print(f"[Memory] Carregou {len(self.users)} perfis de usuário")
        except Exception as e:
            print(f"[Memory] Erro ao carregar: {e}")
    
    def save(self):
        """Salva memória no disco"""
        try:
            data = {
                'users': [profile.to_dict() for profile in self.users.values()],
                'global_stats': self.global_stats,
                'knowledge_base': self.knowledge_base,
                'last_saved': time.time(),
            }
            with open(self.memory_path, 'w', encoding='utf-8') as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
        except Exception as e:
            print(f"[Memory] Erro ao salvar: {e}")
    
    def identify_user(self, voice_hash: Optional[str] = None, 
                     camera_id: Optional[str] = None,
                     user_name: Optional[str] = None) -> str:
        """
        Identifica ou cria um perfil de usuário
        Retorna o user_id
        """
        # Tenta identificar por voz
        if voice_hash:
            if voice_hash in self.users:
                self.current_user_id = voice_hash
                return voice_hash
        
        # Tenta identificar por câmera
        if camera_id:
            if camera_id in self.users:
                self.current_user_id = camera_id
                return camera_id
        
        # Cria novo perfil
        user_id = voice_hash or camera_id or f"user_{int(time.time())}"
        if user_id not in self.users:
            profile = UserProfile(user_id, user_name)
            self.users[user_id] = profile
            self.global_stats['total_users'] += 1
            print(f"[Memory] Novo usuário identificado: {user_name or user_id}")
        
        self.current_user_id = user_id
        return user_id
    
    def get_current_user(self) -> Optional[UserProfile]:
        """Retorna o perfil do usuário atual"""
        if self.current_user_id and self.current_user_id in self.users:
            return self.users[self.current_user_id]
        return None
    
    def record_interaction(self, interaction: Dict[str, Any]):
        """Registra uma interação do usuário atual"""
        user = self.get_current_user()
        if user:
            user.add_interaction(interaction)
        
        self.global_stats['total_interactions'] += 1
        self.global_stats['total_commands_executed'] += len(interaction.get('commands', []))
    
    def ask_user_info(self) -> str:
        """Pergunta ao usuário informações adicionais"""
        user = self.get_current_user()
        if not user:
            return ""
        
        # Se é primeira vez, perguntar nome
        if user.interaction_count == 0:
            return f"Oi! Qual é o seu nome? Quero te reconhecer melhor."
        
        # Se não tem interesses registrados, perguntar
        if not user.interests and user.interaction_count > 2:
            return "Vi que você gosta de trabalhar comigo! Qual é seu principal interesse: veículos autônomos, eletrificação, ou tecnologia de controle?"
        
        return ""
    
    def get_context_block(self, max_interactions: int = 10) -> str:
        """Retorna um bloco de contexto para o LLM"""
        user = self.get_current_user()
        if not user:
            return "(nenhum usuário identificado)"
        
        lines = [f"=== Contexto do usuário: {user.name} ==="]
        lines.append(f"Interações com você: {user.interaction_count}")
        lines.append(f"Último contato: {datetime.fromtimestamp(user.last_seen).strftime('%H:%M de hoje')}")
        
        # Preferências
        if user.preferred_commands:
            top_cmds = sorted(user.preferred_commands.items(), key=lambda x: x[1], reverse=True)[:3]
            lines.append(f"Comandos frequentes: {', '.join([cmd for cmd, _ in top_cmds])}")
        
        if user.interests:
            lines.append(f"Interesses: {', '.join(user.interests)}")
        
        # Histórico recente
        if user.recent_interactions:
            lines.append("\n--- Últimas interações ---")
            for interaction in user.recent_interactions[-max_interactions:]:
                lines.append(f"Você: {interaction['user_text'][:60]}")
                lines.append(f"Raspi: {interaction['robot_response'][:60]}")
        
        return "\n".join(lines)
    
    def suggest_action(self) -> Optional[str]:
        """Sugere uma ação próxima baseada em padrões"""
        user = self.get_current_user()
        if user:
            return user.should_suggest_action()
        return None
    
    def learn_topic(self, topic: str, category: str = 'propulsion'):
        """Registra um novo tópico aprendido"""
        if category == 'propulsion':
            if topic not in self.knowledge_base['propulsion_topics']:
                self.knowledge_base['propulsion_topics'].append(topic)
        elif category == 'market':
            if topic not in self.knowledge_base['market_trends']:
                self.knowledge_base['market_trends'].append(topic)
        elif category == 'competitor':
            if topic not in self.knowledge_base['competitor_data']:
                self.knowledge_base['competitor_data'].append(topic)
    
    def set_user_goal(self, goal: str):
        """Define um objetivo do usuário"""
        user = self.get_current_user()
        if user and goal not in user.goals:
            user.goals.append(goal)
    
    def record_feedback(self, rating: int, comment: str = ""):
        """Registra feedback do usuário (1-5 stars)"""
        user = self.get_current_user()
        if user:
            user.feedback_history.append({
                'timestamp': time.time(),
                'rating': rating,
                'comment': comment
            })
    
    def get_uptime_str(self) -> str:
        """Retorna tempo de atividade formatado"""
        uptime_seconds = time.time() - self.global_stats['system_uptime_start']
        hours = int(uptime_seconds // 3600)
        minutes = int((uptime_seconds % 3600) // 60)
        return f"{hours}h {minutes}m"
