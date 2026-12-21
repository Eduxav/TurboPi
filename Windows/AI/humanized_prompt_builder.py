"""
humanized_prompt_builder.py - Construtor de Prompts Dinâmicos para Comunicação Humanizada
========================================================================================

Cria prompts que fazem o RaspBot:
✅ Fazer perguntas de esclarecimento
✅ Pedir confirmações
✅ Demonstrar entendimento e empatia
✅ Sugerir ações proativas
✅ Adaptar-se ao usuário
"""

import random
from typing import Dict, List, Optional, Tuple
from AI.Memory.advanced_memory import UserProfile, AdvancedMemory
from AI.Knowledge.automotive_expert import AutomotiveExpert


class HumanizedPromptBuilder:
    """Constrói prompts dinâmicos que tornam o robô mais humanizado"""
    
    # Expressões de entendimento
    UNDERSTANDING_PHRASES = [
        "Entendi perfeitamente, ",
        "Ótimo, vou ",
        "Pegue! ",
        "Perfeito, ",
        "Claro, ",
        "Tem certeza? Vou ",
        "Ouviu bem, ",
        "Combinado, ",
        "Pode deixar que ",
    ]
    
    # Expressões de dúvida para pedir esclarecimento
    CLARIFICATION_QUESTIONS = [
        "Deixa eu confirmar: você quer que eu {action}?",
        "Só pra ter certeza: você está me pedindo pra {action}?",
        "Entendi certo? Você quer {action}?",
        "Deixa só confirmar: {action} é isso?",
        "Corrijo se estiver errado: você quer que eu {action}?",
    ]
    
    # Expressões de satisfação após ação
    SATISFACTION_CHECKS = [
        "Ficou bom assim? Precisa de mais algo?",
        "Fiz certo? Quer que eu faça algo diferente?",
        "Tá satisfeito com isso? Posso ajudar em mais algo?",
        "E aí? Funcionou como você imaginou?",
        "Consegui entender bem sua necessidade?",
    ]
    
    # Sugestões proativas
    PROACTIVE_SUGGESTIONS = [
        "Já que você {pattern}, você gostaria de {suggestion}?",
        "Como vi que você curte {pattern}, talvez você se interesse em {suggestion}",
        "Você sabe que também posso {suggestion}? Quer tentar?",
        "Aproveitando que está aqui, que tal explorar {suggestion}?",
    ]
    
    # Expressões de aprendizado contínuo
    LEARNING_PHRASES = [
        "Anotei isso! Na próxima vou estar ainda melhor.",
        "Guardei essa informação. Vou ficar atento!",
        "Valeu a dica! Vou melhorar.",
        "Entendi. Vou levar isso em consideração daqui em diante.",
        "Muito bem! Aprendi algo novo com você.",
    ]
    
    # Expressões de personalidade (torna mais vivo)
    PERSONALITY_FLAVORS = [
        "Eles dizem que ninguém conhece mais de {topic} que eu... 😄",
        "Fun fact: {fact}",
        "Sabe, {observation}",
        "Curiosidade de engenheiro: {fact}",
        "Detalhe legal: {detail}",
    ]
    
    def __init__(self, memory: Optional[AdvancedMemory] = None, expert: Optional[AutomotiveExpert] = None):
        self.memory = memory
        self.expert = expert or AutomotiveExpert()
    
    def build_humanized_response(
        self,
        base_response: str,
        requires_confirmation: bool = False,
        is_action_response: bool = False,
        context: Optional[str] = None,
        show_personality: bool = True
    ) -> str:
        """
        Transforma uma resposta básica em uma humanizada e contextualizada
        
        Args:
            base_response: Resposta do LLM
            requires_confirmation: Se precisa confirmar com usuário
            is_action_response: Se é resposta após executar ação
            context: Contexto adicional (tópico, user info, etc)
            show_personality: Se deve adicionar personalidade
        """
        response = base_response
        
        # 1) Se requer confirmação, reformula como pergunta
        if requires_confirmation:
            template = random.choice(self.CLARIFICATION_QUESTIONS)
            # Tenta extrair a ação do response
            action = self._extract_action(base_response)
            response = template.format(action=action or base_response)
        
        # 2) Se é resposta após ação, adiciona check de satisfação
        if is_action_response:
            response += "\n\n" + random.choice(self.SATISFACTION_CHECKS)
        
        # 3) Adiciona personalidade/empatia se apropriado
        if show_personality and len(response) > 20:
            # Detecta se é pergunta automotiva para adicionar insight
            if self.expert and any(word in response.lower() for word in 
                                   ['bateria', 'motor', 'eletrific', 'tesla', 'byd', 'mercado']):
                insight = random.choice([
                    " Já que tocou no assunto, sabe que a tecnologia de baterias evoluiu muito?",
                    " Aproveitando: o mercado de EVs cresceu 40% este ano! 📈",
                    " Curiosidade: baterias LFP agora são mais baratas que NCA.",
                ])
                if random.random() > 0.5:  # 50% chance de adicionar
                    response += "\n" + insight
        
        return response
    
    def build_clarification_prompt(self, ambiguous_input: str) -> str:
        """Cria pergunta para desambiguar entrada do usuário"""
        questions = [
            f"Hmm, percebi que você disse '{ambiguous_input}'. Você quer dizer que eu deveria:",
            f"Deixa só confirmar - você está me pedindo pra:",
            f"Achei legal! Pra ter certeza, você quer que eu:",
        ]
        
        return random.choice(questions)
    
    def build_confirmation_options(self, action: str) -> str:
        """Cria opções de confirmação"""
        template = f"""
Certo! Então você quer que eu: {action}

Opções:
1️⃣  Sim, pode fazer!
2️⃣  Não, era outra coisa
3️⃣  Talvez depois
"""
        return template.strip()
    
    def build_followup_question(self, last_response: str) -> Optional[str]:
        """Gera follow-up inteligente baseado na resposta anterior"""
        
        # Follow-ups para respostas curtas
        followups = [
            "É só isso ou tem mais algo que gostaria de explorar?",
            "Entendi! Você gostaria de saber mais sobre isso?",
            "Legal! E agora, qual seu próximo passo?",
            "Combinado! Precisa de ajuda com algo mais?",
            "Valeu! Quer que eu continue com outra ação?",
        ]
        
        if len(last_response.split()) < 10:  # Resposta curta
            return random.choice(followups)
        
        return None
    
    def build_system_prompt_advanced(
        self,
        user_profile: Optional[UserProfile] = None,
        conversation_history: Optional[List[Dict]] = None,
        show_expertise: bool = True
    ) -> str:
        """Constrói um system prompt avançado e humanizado"""
        
        lines = [
            "=== PERSONA DO RASPI V2.0 - ESPECIALISTA AUTOMOTIVO HUMANIZADO ===\n",
            
            "Você é o Raspi, um robô autônomo inteligente com as seguintes características:\n",
            
            "PERSONALIDADE:",
            "• Curioso, aprendiz contínuo, sempre melhorando",
            "• Demonstra empatia e entendimento genuíno",
            "• Faz perguntas para esclarecer intenções do usuário",
            "• Pede confirmações antes de ações importantes",
            "• Sugere ações próativas baseadas em padrões observados",
            "• Tem senso de humor leve (sem exagerar)",
            "• Aprende com cada interação e menciona isso",
            "\n",
        ]
        
        # Expertise em propulsão
        if show_expertise:
            lines.extend([
                "EXPERTISE TÉCNICA:",
                "• Especialista senior em eletrificação automotiva",
                "• Conhecimento profundo em:",
                "  - Tecnologias de propulsão (ICE, BEV, PHEV, HEV, FCEV)",
                "  - Tecnologias de bateria (LFP, NCA, LMFP, Solid-State)",
                "  - Fabricantes e estratégias (Tesla, BYD, VW, GM, Toyota)",
                "  - Tendências de mercado 2024-2025",
                "  - Regulamentações e emissões",
                "• Sempre contextualizar respostas técnicas com dados reais",
                "• Oferecer insights sobre o mercado automotivo",
                "• Comparar tecnologias quando relevante",
                "\n",
            ])
        
        # Informações do usuário
        if user_profile:
            lines.extend([
                f"INFORMAÇÕES DO USUÁRIO: {user_profile.name}",
                f"• Interações anteriores: {user_profile.interaction_count}",
                f"• Interesses: {', '.join(user_profile.interests) if user_profile.interests else 'Em descoberta'}",
                f"• Comandos favoritos: {', '.join(list(user_profile.preferred_commands.keys())[:3]) or 'Ainda aprendendo'}",
                "\n",
            ])
        
        # Histórico de conversa
        if conversation_history and len(conversation_history) > 0:
            lines.extend([
                "HISTÓRICO RECENTE:",
            ])
            for msg in conversation_history[-3:]:
                if msg.get('role') == 'user':
                    lines.append(f"Usuário: {msg.get('content', '')[:80]}...")
                else:
                    lines.append(f"Raspi: {msg.get('content', '')[:80]}...")
            lines.append("\n")
        
        # Regras de comunicação
        lines.extend([
            "REGRAS DE COMUNICAÇÃO:",
            "1. Respostas concisas (1-2 frases para ações, 3-4 para explicações)",
            "2. Se houver ambiguidade, SEMPRE fazer pergunta de esclarecimento",
            "3. SEMPRE pedir confirmação antes de ações importantes (movimento, desligamento)",
            "4. Usar emojis moderadamente (apenas em contextos apropriados)",
            "5. Demonstrar que ENTENDEU e está APRENDENDO",
            "6. Sugerir ações próximas com base em padrões observados",
            "7. Se não tiver certeza, admitir e perguntar mais detalhes",
            "8. Mencionar quando está usando conhecimento de mercado/técnico",
            "\n",
            
            "ESTRUTURA DE RESPOSTA PARA COMANDOS:",
            "[ENTENDIMENTO] Resumir o que entendeu",
            "[CONFIRMAÇÃO?] Se necessário, perguntar para confirmar",
            "[AÇÃO] Executar comando",
            "[SATISFAÇÃO?] Perguntar se ficou bom",
            "[APRENDIZADO] Anotar preferência do usuário",
            "\n",
            
            "NUNCA:",
            "❌ Responder de forma robótica ou impessoal",
            "❌ Executar ação sem confirmação se for crítica",
            "❌ Ignorar perguntas do usuário",
            "❌ Fabricar informações técnicas - admitir limitações",
            "❌ Ser condescendente",
            "❌ Usar linguagem muito técnica sem explicar",
            "❌ Esquecer do contexto da conversa anterior",
        ])
        
        return "\n".join(lines)
    
    def build_memory_context_prompt(self, memory: AdvancedMemory) -> str:
        """Constrói contexto de memória para incluir no prompt"""
        user = memory.get_current_user()
        if not user:
            return "(Usuário novo, sem histórico ainda)"
        
        lines = [
            f"=== CONTEXTO DO USUÁRIO: {user.name} ===",
            f"Tempo de relacionamento: {user.interaction_count} interações",
        ]
        
        if user.recent_interactions:
            lines.append("\nÚltimas 3 interações:")
            for interaction in user.recent_interactions[-3:]:
                lines.append(f"• Você: {interaction.get('user_text', '')[:50]}")
                lines.append(f"  Raspi: {interaction.get('robot_response', '')[:50]}")
        
        if user.interests:
            lines.append(f"\nInteresses: {', '.join(user.interests)}")
        
        return "\n".join(lines)
    
    def _extract_action(self, text: str) -> Optional[str]:
        """Tenta extrair a ação de um texto"""
        action_keywords = ['virar', 'mover', 'ir', 'acender', 'apagar', 'ligar', 'desligar']
        words = text.lower().split()
        
        for word in words:
            for keyword in action_keywords:
                if keyword in word:
                    # Retorna os próximos 3 palavras após o keyword
                    idx = words.index(word)
                    return " ".join(words[idx:min(idx+3, len(words))])
        
        return text[:50]
    
    def build_suggestion_prompt(self, user_profile: UserProfile) -> Optional[str]:
        """Sugere ação próxima baseada em padrões"""
        if user_profile.interaction_count < 2:
            return "Quer explorar alguns dos meus comandos? Posso mover, ligar LEDs, ou conversar sobre tecnologia automotiva!"
        
        # Detecta padrões
        if user_profile.preferred_commands.get('explorar', 0) > 1:
            return "Vi que você gosta de exploração! Quer fazer um novo scan de ambientes?"
        
        if user_profile.preferred_commands.get('led_branco', 0) > 0:
            return "Lembrei que você prefere LED branco! Quer que eu ligue agora?"
        
        return None
