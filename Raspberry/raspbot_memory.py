#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
raspbot_memory.py - Sistema de Memória Evolutiva Completo

Funcionalidades:
- Memória persistente de todas as conversas
- Aprendizado com correções do usuário
- Contexto ambiental (onde está, o que vê)
- Estatísticas de uso e padrões
- Personalidade evolutiva
- Detecção inteligente de intenções
"""

import json
import os
import time
from datetime import datetime, timedelta
from collections import Counter, defaultdict
from typing import Dict, List, Tuple, Optional
import hashlib


class EnvironmentalContext:
    """Contexto ambiental do robô"""
    
    def __init__(self):
        self.current_location = "desconhecido"
        self.known_locations = {}  # location_hash: {name, features, visits}
        self.last_movements = []   # Últimos 10 movimentos
        self.obstacles_detected = []
        self.people_nearby = []
        self.light_level = "normal"
        self.battery_history = []
    
    def update_location(self, features: Dict):
        """
        Atualiza localização baseado em features ambientais
        
        Args:
            features: {
                'colors': [r, g, b],
                'brightness': 0-255,
                'dominant_direction': DoA,
                'energy_level': float
            }
        """
        # Cria hash único da localização
        location_hash = self._hash_features(features)
        
        if location_hash not in self.known_locations:
            # Nova localização descoberta
            self.known_locations[location_hash] = {
                'discovered_at': datetime.now().isoformat(),
                'features': features,
                'visits': 1,
                'name': None,  # Usuário pode nomear depois
                'events': []
            }
            self.current_location = location_hash
            return True  # Nova localização
        else:
            # Localização conhecida
            self.known_locations[location_hash]['visits'] += 1
            self.current_location = location_hash
            return False
    
    def _hash_features(self, features: Dict) -> str:
        """Gera hash único para features"""
        # Simplifica features para criar assinatura
        signature = f"{features.get('brightness', 0)//50}"
        return hashlib.md5(signature.encode()).hexdigest()[:8]
    
    def add_movement(self, command: str, success: bool = True):
        """Registra movimento executado"""
        self.last_movements.append({
            'command': command,
            'timestamp': datetime.now().isoformat(),
            'success': success,
            'location': self.current_location
        })
        
        # Mantém apenas últimos 10
        if len(self.last_movements) > 10:
            self.last_movements.pop(0)
    
    def get_location_name(self) -> str:
        """Retorna nome da localização atual ou descrição"""
        if self.current_location == "desconhecido":
            return "área desconhecida"
        
        loc_data = self.known_locations.get(self.current_location, {})
        return loc_data.get('name') or f"local {self.current_location[:4]}"


class RaspBotMemory:
    """
    Sistema de memória completo e evolutivo
    """
    
    def __init__(self, memory_file: str = "/home/pi/raspbot_memory.json"):
        self.memory_file = memory_file
        self.memory = self._load_memory()
        self.env_context = EnvironmentalContext()
        self._load_env_context()
    
    def _load_memory(self) -> Dict:
        """Carrega memória do disco ou cria nova"""
        if os.path.exists(self.memory_file):
            try:
                with open(self.memory_file, 'r', encoding='utf-8') as f:
                    mem = json.load(f)

                    # ========================================
                    # CORRIGIDO: Converte dicts para Counter
                    # ========================================
                    if "stats" in mem:
                        stats = mem["stats"]
                        # Converte dicts para Counter
                        if isinstance(stats.get("commands_executed"), dict):
                            stats["commands_executed"] = Counter(stats["commands_executed"])
                        if isinstance(stats.get("common_phrases"), dict):
                            stats["common_phrases"] = Counter(stats["common_phrases"])
                        if isinstance(stats.get("favorite_topics"), dict):
                            stats["favorite_topics"] = Counter(stats["favorite_topics"])
                    # ========================================
                    
                    print(f"[Memory] 📖 Carregado: {mem['stats']['total_interactions']} interações")
                    return mem
            except Exception as e:
                print(f"[Memory] ⚠️  Erro ao carregar: {e}")
        
        print("[Memory] 🆕 Criando nova memória")
        return self._create_new_memory()
    
    def _create_new_memory(self) -> Dict:
        """Cria estrutura de memória nova"""
        return {
            "version": "2.0",
            "created_at": datetime.now().isoformat(),
            "last_updated": datetime.now().isoformat(),
            
            # Estatísticas de uso
            "stats": {
                "total_interactions": 0,
                "commands_executed": Counter(),
                "failed_commands": Counter(),
                "common_phrases": Counter(),
                "user_corrections": [],
                "favorite_topics": Counter(),
                "session_count": 0,
                "total_time_active_minutes": 0,
            },
            
            # Contexto do usuário
            "context": {
                "user_name": None,
                "user_preferences": {},
                "conversation_history": [],  # Últimas 50 interações
                "important_memories": [],     # Memórias marcadas como importantes
                "relationships": {},          # Pessoas conhecidas
            },
            
            # Padrões aprendidos
            "learned_patterns": {
                # "frase_usuario": {
                #     "interpretation": "interpretação correta",
                #     "confidence": 0.9,
                #     "learned_at": "timestamp",
                #     "usage_count": 5
                # }
            },
            
            # Contexto ambiental
            "environment": {
                "known_locations": {},
                "typical_schedule": {},  # horários de maior atividade
                "weather_preferences": {},
            },
            
            # Personalidade (evolui com uso)
            "personality": {
                "humor_level": 0.7,      # 0-1
                "formality": 0.3,        # 0-1 (baixo = casual)
                "verbosity": 0.3,        # 0-1 (baixo = sucinto)
                "curiosity": 0.8,        # 0-1
                "proactivity": 0.6,      # 0-1 (faz sugestões)
                "confidence": 0.7,       # 0-1 (aceita tarefas)
            },
            
            # Performance
            "performance": {
                "avg_response_time_ms": 0,
                "success_rate": 1.0,
                "user_satisfaction_score": 0.5,  # 0-1
            }
        }
    
    def _load_env_context(self):
        """Carrega contexto ambiental da memória"""
        env_data = self.memory.get("environment", {})
        self.env_context.known_locations = env_data.get("known_locations", {})
    
    def save(self):
        """Salva memória no disco"""
        try:
            # Atualiza timestamp
            self.memory["last_updated"] = datetime.now().isoformat()
            
            # Salva contexto ambiental
            self.memory["environment"]["known_locations"] = self.env_context.known_locations
            
            # ========================================
            # CORRIGIDO: Converte Counter para dict antes de salvar
            # ========================================
            mem_to_save = self.memory.copy()
            if "stats" in mem_to_save:
                stats = mem_to_save["stats"]
                # Converte Counter para dict simples
                if isinstance(stats.get("commands_executed"), Counter):
                    stats["commands_executed"] = dict(stats["commands_executed"])
                if isinstance(stats.get("common_phrases"), Counter):
                    stats["common_phrases"] = dict(stats["common_phrases"])
                if isinstance(stats.get("favorite_topics"), Counter):
                    stats["favorite_topics"] = dict(stats["favorite_topics"])
            # ========================================
            
            # Escreve arquivo
            with open(self.memory_file, 'w', encoding='utf-8') as f:
                json.dump(mem_to_save, f, indent=2, ensure_ascii=False, default=str)
            
        except Exception as e:
            print(f"[Memory] ❌ Erro ao salvar: {e}")
    
    def add_interaction(self, 
                       user_text: str, 
                       bot_response: str, 
                       commands: List[str],
                       success: bool = True,
                       response_time_ms: float = 0,
                       doa: Optional[float] = None,
                       energy: Optional[float] = None):
        """
        Registra uma interação completa
        
        Args:
            user_text: O que o usuário disse
            bot_response: Resposta do bot (com comandos)
            commands: Lista de comandos executados
            success: Se os comandos foram executados com sucesso
            response_time_ms: Tempo de resposta em ms
            doa: Direction of Arrival
            energy: Energia do áudio
        """
        
        # Atualiza estatísticas
        self.memory["stats"]["total_interactions"] += 1
        for cmd in commands:
            # --- normaliza cmd/cmd_type para sempre virar string ---
            if isinstance(cmd, dict):
                # tenta extrair um tipo estável
                cmd_type = cmd.get("type") or cmd.get("cmd") or cmd.get("name") or "dict_cmd"
            else:
                cmd = str(cmd)
                cmd_type = cmd.split(':', 1)[0] if ':' in cmd else cmd

            if success:
                self.memory["stats"]["commands_executed"][cmd_type] = self.memory["stats"]["commands_executed"].get(cmd_type, 0) + 1
            else:
                self.memory["stats"]["failed_commands"][cmd_type] = self.memory["stats"]["failed_commands"].get(cmd_type, 0) + 1
          
        # Extrai e conta palavras-chave
        keywords = self._extract_keywords(user_text)
        for kw in keywords:
            self.memory["stats"]["common_phrases"][kw] += 1
            self.memory["stats"]["favorite_topics"][kw] += 1
        
        # Adiciona ao histórico
        interaction = {
            "timestamp": datetime.now().isoformat(),
            "user": user_text,
            "bot": bot_response,
            "commands": commands,
            "success": success,
            "response_time_ms": response_time_ms,
            "location": self.env_context.current_location,
        }
        
        if doa is not None:
            interaction["doa"] = doa
        if energy is not None:
            interaction["energy"] = energy
        
        self.memory["context"]["conversation_history"].append(interaction)
        
        # Limita histórico a 50 interações
        if len(self.memory["context"]["conversation_history"]) > 50:
            self.memory["context"]["conversation_history"].pop(0)
        
        # Atualiza performance
        self._update_performance(response_time_ms, success)
        
        # --- normaliza commands para lista de strings ---
        norm_commands = []
        for c in (commands or []):
            if isinstance(c, dict):
                ctype = c.get("type") or c.get("cmd") or c.get("name") or "dict_cmd"
                ctext = c.get("text") or c.get("value") or ""
                norm_commands.append(f"{ctype}:{ctext}" if ctext else str(ctype))
            else:
                norm_commands.append(str(c))

        commands = norm_commands

        # Auto-save a cada 10 interações
        if self.memory["stats"]["total_interactions"] % 10 == 0:
            self.save()
    
    def add_correction(self, wrong_text: str, correct_text: str, context: str = ""):
        """
        Aprende com correção do usuário
        
        Args:
            wrong_text: O que o bot entendeu errado
            correct_text: O que o usuário realmente quis dizer
            context: Contexto adicional
        """
        
        # Adiciona à lista de correções
        correction = {
            "timestamp": datetime.now().isoformat(),
            "wrong": wrong_text,
            "correct": correct_text,
            "context": context,
        }
        
        self.memory["stats"]["user_corrections"].append(correction)
        
        # Mantém só últimas 50 correções
        if len(self.memory["stats"]["user_corrections"]) > 50:
            self.memory["stats"]["user_corrections"].pop(0)
        
        # Adiciona ou atualiza padrão aprendido
        key = wrong_text.lower().strip()
        
        if key in self.memory["learned_patterns"]:
            # Atualiza padrão existente
            pattern = self.memory["learned_patterns"][key]
            pattern["usage_count"] += 1
            pattern["confidence"] = min(0.95, pattern["confidence"] + 0.1)
            pattern["last_used"] = datetime.now().isoformat()
        else:
            # Novo padrão
            self.memory["learned_patterns"][key] = {
                "interpretation": correct_text,
                "confidence": 0.7,
                "learned_at": datetime.now().isoformat(),
                "last_used": datetime.now().isoformat(),
                "usage_count": 1,
                "context": context,
            }
        
        print(f"[Memory] 📚 Aprendido: '{wrong_text}' → '{correct_text}'")
        self.save()
    
    def get_pattern_interpretation(self, text: str) -> Optional[str]:
        """
        Busca padrão aprendido para um texto
        
        Returns:
            Interpretação aprendida ou None
        """
        key = text.lower().strip()
        
        pattern = self.memory["learned_patterns"].get(key)
        if pattern and pattern["confidence"] > 0.6:
            return pattern["interpretation"]
        
        # Busca parcial
        for learned_key, pattern in self.memory["learned_patterns"].items():
            if learned_key in key or key in learned_key:
                if pattern["confidence"] > 0.7:
                    return pattern["interpretation"]
        
        return None
    
    def _extract_keywords(self, text: str) -> List[str]:
        """Extrai palavras-chave relevantes"""
        stopwords = {
            'o', 'a', 'de', 'da', 'do', 'e', 'para', 'um', 'uma', 
            'que', 'por', 'com', 'em', 'no', 'na', 'os', 'as'
        }
        
        words = text.lower().split()
        keywords = [w for w in words if len(w) > 3 and w not in stopwords]
        
        return keywords[:5]
    
    def _update_performance(self, response_time_ms: float, success: bool):
        """Atualiza métricas de performance"""
        perf = self.memory["performance"]
        
        # Média móvel do tempo de resposta
        if perf["avg_response_time_ms"] == 0:
            perf["avg_response_time_ms"] = response_time_ms
        else:
            # Média ponderada (80% histórico, 20% novo)
            perf["avg_response_time_ms"] = (
                0.8 * perf["avg_response_time_ms"] + 
                0.2 * response_time_ms
            )
        
        # Taxa de sucesso
        total = self.memory["stats"]["total_interactions"]
        if total > 0:
            success_count = sum(self.memory["stats"]["commands_executed"].values())
            perf["success_rate"] = success_count / total
    
    def get_context_summary(self) -> str:
        """Gera resumo textual do contexto"""
        stats = self.memory["stats"]
        context = self.memory["context"]
        
        parts = []
        
        # Interações totais
        total = stats["total_interactions"]
        if total > 0:
            parts.append(f"{total} interações anteriores")
        
        # Comandos favoritos
        top_cmds = stats["commands_executed"].most_common(3)
        if top_cmds:
            cmds_str = ", ".join([f"{cmd}({n}x)" for cmd, n in top_cmds])
            parts.append(f"Comandos favoritos: {cmds_str}")
        
        # Tópicos de interesse
        top_topics = stats["favorite_topics"].most_common(3)
        if top_topics:
            topics = ", ".join([t for t, _ in top_topics])
            parts.append(f"Interesses: {topics}")
        
        # Nome do usuário
        if context.get("user_name"):
            parts.append(f"Usuário: {context['user_name']}")
        
        # Localização atual
        loc_name = self.env_context.get_location_name()
        if loc_name != "área desconhecida":
            parts.append(f"Local: {loc_name}")
        
        # Últimos movimentos
        if self.env_context.last_movements:
            last_move = self.env_context.last_movements[-1]
            parts.append(f"Último movimento: {last_move['command']}")
        
        return " | ".join(parts) if parts else "Primeira interação"
    
    def get_learned_patterns_text(self) -> str:
        """Retorna padrões aprendidos formatados"""
        patterns = self.memory["learned_patterns"]
        
        if not patterns:
            return ""
        
        # Ordena por confiança e uso
        sorted_patterns = sorted(
            patterns.items(),
            key=lambda x: (x[1]["confidence"], x[1]["usage_count"]),
            reverse=True
        )
        
        lines = ["PADRÕES APRENDIDOS (correções do usuário):"]
        
        for text, data in sorted_patterns[:10]:  # Top 10
            conf = int(data["confidence"] * 100)
            lines.append(
                f'- "{text}" → interpretar como "{data["interpretation"]}" '
                f'(confiança: {conf}%, usado {data["usage_count"]}x)'
            )
        
        return "\n".join(lines)
    
    def get_conversation_context(self, n: int = 5) -> str:
        """Retorna últimas N conversas formatadas"""
        history = self.memory["context"]["conversation_history"][-n:]
        
        if not history:
            return ""
        
        lines = [f"ÚLTIMAS {len(history)} CONVERSAS:"]
        
        for i, conv in enumerate(history, 1):
            user_text = conv['user'][:60]
            bot_text = conv['bot'][:60]
            success_mark = "✅" if conv.get('success', True) else "❌"
            
            lines.append(f"{i}. User: \"{user_text}...\"")
            lines.append(f"   Bot: \"{bot_text}...\" {success_mark}")
            
            if conv.get('commands'):
                cmds = ", ".join(conv['commands'][:3])
                lines.append(f"   → Comandos: {cmds}")
        
        return "\n".join(lines)
    
    def detect_intent_from_history(self, text: str) -> Optional[str]:
        """
        Detecta intenção baseado no histórico
        
        Exemplo:
        - Se usuário sempre pede "luz" e depois "branca", 
          da próxima vez "luz" pode assumir "branca"
        """
        text_lower = text.lower()
        
        # Busca padrões no histórico recente
        recent = self.memory["context"]["conversation_history"][-20:]
        
        # Detecta sequências comuns
        for i in range(len(recent) - 1):
            prev_user = recent[i]['user'].lower()
            next_user = recent[i + 1]['user'].lower()
            
            # Se encontrar sequência similar
            if prev_user in text_lower:
                # Pode ser que queira o que normalmente vem depois
                return f"Baseado no histórico, após '{prev_user}' você geralmente diz '{next_user}'"
        
        return None
    
    def mark_important_memory(self, text: str, category: str = "geral"):
        """Marca uma memória como importante"""
        self.memory["context"]["important_memories"].append({
            "text": text,
            "category": category,
            "timestamp": datetime.now().isoformat(),
        })
        
        # Limita a 20 memórias importantes
        if len(self.memory["context"]["important_memories"]) > 20:
            self.memory["context"]["important_memories"].pop(0)
        
        self.save()
    
    def get_stats_summary(self) -> str:
        """Retorna resumo de estatísticas"""
        stats = self.memory["stats"]
        perf = self.memory["performance"]
        
        return f"""
📊 ESTATÍSTICAS DO RASPBOT:
  • Total de interações: {stats['total_interactions']}
  • Taxa de sucesso: {perf['success_rate']:.1%}
  • Tempo médio de resposta: {perf['avg_response_time_ms']:.0f}ms
  • Padrões aprendidos: {len(self.memory['learned_patterns'])}
  • Correções recebidas: {len(stats['user_corrections'])}
  • Comandos mais usados: {dict(stats['commands_executed'].most_common(3))}
"""


# ==========================
# FUNÇÕES AUXILIARES
# ==========================

def cleanup_old_memories(memory: RaspBotMemory, days: int = 30):
    """Remove memórias muito antigas"""
    cutoff = datetime.now() - timedelta(days=days)
    
    history = memory.memory["context"]["conversation_history"]
    memory.memory["context"]["conversation_history"] = [
        conv for conv in history
        if datetime.fromisoformat(conv["timestamp"]) > cutoff
    ]
    
    memory.save()
    print(f"[Memory] 🧹 Limpeza: removidas conversas > {days} dias")


if __name__ == "__main__":
    # Teste
    memory = RaspBotMemory()
    
    # Simula interação
    memory.add_interaction(
        user_text="acende a luz branca",
        bot_response="Feito! [LED:branco]",
        commands=["LED:branco"],
        success=True,
        response_time_ms=150
    )
    
    # Simula correção
    memory.add_correction(
        wrong_text="girar",
        correct_text="gira para esquerda"
    )
    
    print(memory.get_context_summary())
    print("\n" + memory.get_stats_summary())
