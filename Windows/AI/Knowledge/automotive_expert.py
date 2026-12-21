"""
automotive_expert.py - Especialista em Propulsão, Eletrificação e Mercado Automotivo
====================================================================================

O RaspBot agora é um especialista senior em:
✅ Propulsão (ICE, Eletrificação, Híbridos)
✅ Tecnologias de mercado (Tesla, BYD, Volkswagen, GM, etc.)
✅ Tendências de mercado e regulamentação
✅ Dados técnicos e competitivos
✅ Contexto histórico e futuro
"""

import json
import os
import random
from typing import Dict, List, Optional
from datetime import datetime


class AutomotiveKnowledgeBase:
    """Base de conhecimento sobre o mercado automotivo"""
    
    def __init__(self):
        self.knowledge = {
            # Tecnologias de propulsão
            'propulsion_technologies': {
                'ICE': {
                    'name': 'Motor de Combustão Interna',
                    'description': 'Motores a gasolina/diesel tradicionais',
                    'efficiency': '30-35%',
                    'co2_emissions': 'Até 250g CO2/km',
                    'status': 'Dominante mas em declínio',
                    'future': 'Fase-out em 2040-2050',
                },
                'BEV': {
                    'name': 'Veículo Totalmente Elétrico',
                    'description': 'Bateria + Motor Elétrico',
                    'efficiency': '85-95%',
                    'co2_emissions': '0g CO2/km (emissões do grid dependem da fonte)',
                    'status': 'Crescimento acelerado',
                    'future': 'Será dominante até 2040',
                    'technologies': ['Battery Management System', 'Regenerative Braking', 'On-board Charger']
                },
                'PHEV': {
                    'name': 'Veículo Híbrido Plug-in',
                    'description': 'Motor ICE + Bateria + Motor Elétrico',
                    'efficiency': '40-60%',
                    'co2_emissions': '50-150g CO2/km (dependendo uso)',
                    'status': 'Tecnologia de transição',
                    'future': 'Gradual fadeout após 2035',
                },
                'HEV': {
                    'name': 'Veículo Híbrido Convencional',
                    'description': 'Motor ICE + Motor Elétrico (sem plug)',
                    'efficiency': '50-60%',
                    'co2_emissions': '100-150g CO2/km',
                    'status': 'Estável, alternativa para resistentes',
                    'future': 'Nicho de mercado',
                },
                'FCEV': {
                    'name': 'Veículo de Célula de Combustível',
                    'description': 'Hidrogênio + Célula de Combustível',
                    'efficiency': '60-70%',
                    'co2_emissions': '0g CO2/km (H2 verde)',
                    'status': 'Emergente, nicho premium',
                    'future': 'Aplicações específicas (pesados, comerciais)',
                },
            },
            
            # Fabricantes e estratégias
            'manufacturers': {
                'Tesla': {
                    'strategy': 'BEV puro, liderança em inovação',
                    'models': ['Model S', 'Model 3', 'Model X', 'Model Y', 'Cybertruck'],
                    'specialty': 'Software, baterias, supercharging',
                    'market_position': 'Líder global em BEV',
                    'latest': '2024: Cybertruck em produção, Semi truck em expansão'
                },
                'BYD': {
                    'strategy': 'BEV e PHEV, liderança em volume',
                    'models': ['Qin', 'Song', 'Yuan Plus', 'Han EV'],
                    'specialty': 'Fabricação de baterias (LFP), custo-efetividade',
                    'market_position': 'Maior produtor de EVs mundial',
                    'latest': '2024: +50% crescimento YoY, bateria blade inovadora'
                },
                'Volkswagen': {
                    'strategy': 'Transição ICE → BEV, massificação',
                    'models': ['ID.3', 'ID.4', 'ID.5', 'ID.Buzz'],
                    'specialty': 'MEB platform, produção em escala',
                    'market_position': 'Segundo maior produtor de EVs',
                    'latest': '2024: Meta de 50% vendas BEV, redução de custos'
                },
                'General Motors': {
                    'strategy': 'BEV all-in até 2035',
                    'models': ['Chevy Bolt', 'Lyriq', 'Ultium platform'],
                    'specialty': 'Ultium battery platform, manufatura',
                    'market_position': 'Agressiva inovação, transição rápida',
                    'latest': '2024: Ultium costs approaching ICE parity'
                },
                'Toyota': {
                    'strategy': 'Multi-tecnologia: HEV, PHEV, BEV, FCEV',
                    'models': ['Prius', 'bZ4X', 'Mirai (FCEV)'],
                    'specialty': 'Híbridos maduros, segurança bateria',
                    'market_position': 'Híbridos dominantes, BEV crescendo',
                    'latest': '2024: Prisma novo, FCEV expandindo no Japão'
                },
            },
            
            # Tecnologias críticas
            'battery_technologies': {
                'LFP': {
                    'name': 'Lithium Iron Phosphate',
                    'energy_density': '150-160 Wh/kg',
                    'cost': '60-80 $/kWh (tendência: queda)',
                    'lifespan': '3000+ ciclos',
                    'pros': 'Segura, barata, longa vida',
                    'cons': 'Menor densidade energética',
                    'adoption': 'Tesla Model 3, BYD, crescimento acelerado'
                },
                'NCA': {
                    'name': 'Nickel-Cobalt-Aluminum',
                    'energy_density': '200-220 Wh/kg',
                    'cost': '120-150 $/kWh',
                    'lifespan': '1000-2000 ciclos',
                    'pros': 'Alta densidade, performance',
                    'cons': 'Cara, cobalt supply chain',
                    'adoption': 'Tesla premium, aplicações premium'
                },
                'LMFP': {
                    'name': 'Lithium Manganese Iron Phosphate',
                    'energy_density': '170-180 Wh/kg',
                    'cost': '80-100 $/kWh (em redução)',
                    'lifespan': '2500+ ciclos',
                    'pros': 'Balanço perfeito, alta performance',
                    'cons': 'Ainda em escalonamento',
                    'adoption': 'CATL, BYD, futuro promissor'
                },
                'Solid-State': {
                    'name': 'Bateria com eletrólito sólido',
                    'energy_density': '400+ Wh/kg (teórico)',
                    'cost': 'Sob desenvolvimento',
                    'lifespan': '1000+ ciclos esperados',
                    'pros': 'Revolução potencial, segura',
                    'cons': 'Ainda em pesquisa/protótipo',
                    'adoption': 'Toyota, QuantumScape, Sony - lançamento 2025-2027'
                },
            },
            
            # Tendências de mercado (atualizar 2024)
            'market_trends': {
                'global_sales_2023': '13.6 milhões BEVs (~14% de market share)',
                'global_sales_2024': 'Projetado: +25-30% vs 2023',
                'china_share': 'China: ~60% das vendas globais de BEV',
                'eu_regulations': 'CO2 de 93.6g/km por 2025, 49.5g/km por 2030',
                'usa_incentives': 'EV tax credit $7,500, charging infrastructure',
                'cost_parity': 'BEV será paridade de preço com ICE em 2025-2026',
                'battery_costs': 'Down 89% desde 2010, now ~$132/kWh avg',
                'charging_network': 'Crescimento exponencial: 2.7M chargers globalmente',
                'supply_chain': 'Crítico: lítio, cobalto, níquel - investimentos em mining',
            },
            
            # Dados de emissões
            'emissions_data': {
                'well_to_wheel': {
                    'BEV_grid_europeu': '50-100g CO2/km (grid mix)',
                    'BEV_grid_us': '80-150g CO2/km (coal-heavy states)',
                    'BEV_grid_br': '30-50g CO2/km (hydro-heavy)',
                    'ICE_gasolina': '230-280g CO2/km',
                    'Hybrid_HEV': '120-160g CO2/km',
                },
                'manufacturing': {
                    'BEV_bateria': '80-150g CO2/kWh produção',
                    'break_even_point': 'BEV amortiza bateria em 30k-50k km vs ICE',
                },
            },
            
            # Políticas e regulamentações
            'regulations': {
                'EU': 'Combustion engines phase-out by 2035, stricter CO2 targets',
                'USA': 'Aggressive EV targets, state regulations vary',
                'China': 'NEV mandates by 2030, domestic innovation focus',
                'India': 'Growing EV push, affordability key',
                'Brazil': 'Flex-fuel and ethanol still dominant, EV growing',
            }
        }
    
    def get_tech_comparison(self, tech1: str, tech2: str) -> str:
        """Compara duas tecnologias"""
        pass
    
    def get_manufacturer_info(self, brand: str) -> Optional[Dict]:
        """Retorna informações sobre um fabricante"""
        return self.knowledge.get('manufacturers', {}).get(brand)
    
    def get_propulsion_tech(self, tech: str) -> Optional[Dict]:
        """Retorna informações sobre tipo de propulsão"""
        return self.knowledge.get('propulsion_technologies', {}).get(tech)
    
    def get_market_trends_summary(self) -> str:
        """Retorna sumário das tendências de mercado"""
        trends = self.knowledge.get('market_trends', {})
        lines = ["📊 TENDÊNCIAS DE MERCADO AUTOMOTIVO 2024:"]
        for key, value in trends.items():
            lines.append(f"• {key}: {value}")
        return "\n".join(lines)
    
    def get_battery_comparison(self, batt1: str, batt2: str) -> str:
        """Compara tecnologias de bateria"""
        batteries = self.knowledge.get('battery_technologies', {})
        info1 = batteries.get(batt1, {})
        info2 = batteries.get(batt2, {})
        
        if not info1 or not info2:
            return f"Desculpe, não tenho dados de comparação para {batt1} vs {batt2}"
        
        lines = [
            f"\n🔋 COMPARAÇÃO: {info1.get('name')} vs {info2.get('name')}",
            f"\n{info1.get('name')}:",
            f"  • Densidade energética: {info1.get('energy_density')}",
            f"  • Custo: {info1.get('cost')}",
            f"  • Pontos fortes: {info1.get('pros')}",
            f"\n{info2.get('name')}:",
            f"  • Densidade energética: {info2.get('energy_density')}",
            f"  • Custo: {info2.get('cost')}",
            f"  • Pontos fortes: {info2.get('pros')}",
        ]
        return "\n".join(lines)


class AutomotiveExpert:
    """Especialista em propulsão e eletrificação que dá respostas contextualizadas"""
    
    def __init__(self):
        self.knowledge = AutomotiveKnowledgeBase()
        self.expertise_level = "Senior Engineer"
        self.topics_discussed = []
    
    def format_expert_response(self, base_response: str, add_technical_info: bool = True) -> str:
        """Enriquece uma resposta com conhecimento especializado"""
        lines = [base_response]
        
        if add_technical_info and random.random() > 0.6:  # 40% chance
            trend = random.choice(list(self.knowledge.knowledge.get('market_trends', {}).items()))
            lines.append(f"\n💡 Fun fact do mercado: {trend[0]} = {trend[1]}")
        
        return "\n".join(lines)
    
    def answer_propulsion_question(self, question: str) -> str:
        """Responde perguntas sobre tipos de propulsão"""
        q_lower = question.lower()
        
        responses = {
            'eletricação': f"""
Eletrificação é a transformação do transporte para motores elétricos. Principais tecnologias:

🔋 BEV (Totalmente Elétrico): Eficiência 85-95%, zero emissões locais
   - Exemplo: Tesla Model 3, BYD Yuan Plus
   - Vantagem: Baixo custo operacional, performance

⚡ PHEV (Híbrido Plug-in): Motor ICE + Elétrico
   - Exemplo: BMW X1 PHEV
   - Vantagem: Flexibilidade, zero emissões em curtas distâncias

🏎️ HEV (Híbrido): Motor ICE + Elétrico (sem bateria grande)
   - Exemplo: Toyota Prius
   - Vantagem: Sem plug, tecnologia madura

Meu palpite: BEV será 60%+ do mercado até 2030. O futuro é elétrico! ⚡
""",
            'bateria': self.knowledge.get_battery_comparison('LFP', 'NCA'),
            'tesla': self.format_expert_response("Tesla lidera em inovação BEV e software. Modelo 3 é o best-seller global."),
            'byd': self.format_expert_response("BYD é o maior produtor de EVs mundialmente. Conhecida por baterias LFP de custo-efetividade."),
            'mercado': self.knowledge.get_market_trends_summary(),
        }
        
        for keyword, response in responses.items():
            if keyword in q_lower:
                return response
        
        return self.format_expert_response(
            "Ótima pergunta sobre tecnologia automotiva! Tenho conhecimento sobre eletrificação, "
            "tecnologias de bateria, fabricantes principais e mercado automotivo. O que específico gostaria de saber?"
        )
    
    def interpret_automotive_context(self, text: str) -> List[str]:
        """Identifica tópicos automotivos mencionados"""
        topics = []
        
        keywords = {
            'eletricação': ['elétrico', 'bev', 'ev', 'eletrificacao', 'eletrificação'],
            'baterias': ['bateria', 'lítio', 'lifepo', 'lfp', 'kWh', 'wh/kg'],
            'propulsão': ['motor', 'motor', 'propulsão', 'propulsao', 'engine', 'ice'],
            'mercado': ['tesla', 'byd', 'volkswagen', 'gm', 'toyota', 'vendas', 'market', 'share'],
            'regulamentação': ['co2', 'emissões', 'phase-out', 'euro', 'wltp', 'nedc'],
            'tecnologia': ['software', 'infotainment', 'ota', 'autonômo', 'autonomo', 'ia', 'ai'],
        }
        
        text_lower = text.lower()
        for topic, keywords_list in keywords.items():
            if any(kw in text_lower for kw in keywords_list):
                topics.append(topic)
        
        return list(set(topics))  # Remove duplicatas
    
    def suggest_technical_insight(self) -> str:
        """Sugere um insight técnico relevante"""
        insights = [
            "Sabia que as baterias LFP agora têm melhor relação custo-benefício que NCA em muitos cenários?",
            "A China representa 60% das vendas de BEV globalmente - a Ásia define o futuro!",
            "Baterias sólidas da Toyota chegarão em 2025-2027. Será uma revolução!",
            "Estudos mostram que BEV amortiza sua bateria em 30-50k km vs um ICE equivalente.",
            "O custo da eletricidade é 70% menor que gasolina por km em média. Gigantesco!",
            "Superchargers Tesla carregam 80% em 20 min. Rede de 50k+ estações globalmente.",
        ]
        return random.choice(insights)
