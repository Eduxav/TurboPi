"""
SLAM 2.0 - Detector de Situações Especiais (Enhanced)
======================================================

Foco: Detecção de degraus, linhas, levantamento
Estados: STATIONARY, MOVING, ROTATING, STUCK, AIRBORNE, LANDING, 
         CLIFF_DETECTED, LINE_DETECTED

Ground IR Layout:
  [0]  [1]  [2]  [3]
  FL   FC   FC   FR    (Front-Left, Front-Center x2, Front-Right)
  
Lógica:
- [0,1,2,3] = True → AIRBORNE (levantado)
- [1,2] = True, [0,3] = False → LINE_DETECTED (linha no centro)
- Qualquer = False → CLIFF_DETECTED (degrau/queda)
"""

import numpy as np
import time
from typing import Tuple, Optional, List
from dataclasses import dataclass
from enum import Enum
from collections import deque


# ============================================================================
# ESTADOS DO ROBÔ (EXPANDIDOS)
# ============================================================================

class RobotState(Enum):
    """Estados possíveis do robô."""
    STATIONARY = "stationary"
    MOVING = "moving"
    ROTATING = "rotating"
    STUCK = "stuck"
    AIRBORNE = "airborne"           # Levantado (todos os 4 sensores)
    LANDING = "landing"             # Retornando ao chão
    CLIFF_DETECTED = "cliff_detected"  # Degrau/queda detectada
    LINE_DETECTED = "line_detected"    # Linha detectada (sensores centrais)


# ============================================================================
# DADOS DE ENTRADA
# ============================================================================

@dataclass
class SensorData:
    """
    Estrutura de dados com foco em detecção de situações.
    
    Ground IR Layout: [FL, FC1, FC2, FR]
    - True = sensor detecta algo (chão ou linha)
    - False = sensor não detecta nada (cliff/ar)
    """
    accel_linear: np.ndarray = None    # m/s²
    yaw: float = 0.0                   # graus
    heading_deg: float = 0.0           # graus
    gyro: np.ndarray = None            # graus/s
    lidar_scan: any = None             # metros
    speed_cmd: float = 0.0             # cm/s
    angrate_cmd: float = 0.0           # rad/s
    is_moving: bool = False
    is_ground: any = None              # [FL, FC1, FC2, FR] - 4 sensores
    timestamp: float = 0.0


# ============================================================================
# DETECTOR DE SITUAÇÕES ESPECIAIS
# ============================================================================

class SituationDetector:
    """
    Detecta situações especiais baseado em sensores Ground IR.
    
    Situações detectadas:
    1. AIRBORNE: Todos os 4 sensores não detectam chão
    2. LINE_DETECTED: Sensores centrais (1,2) detectam linha
    3. CLIFF_DETECTED: Qualquer sensor não detecta chão (exceto se AIRBORNE)
    4. NORMAL: Todos detectam chão normalmente
    """
    
    def __init__(self, config: dict = None):
        """
        Args:
            config: Configuração do detector
        """
        if config is None:
            config = {}
        
        # Thresholds de detecção
        self.airborne_threshold = config.get('airborne_threshold', 4)  # 4/4 sensores
        self.line_confidence_threshold = config.get('line_confidence', 3)  # 3/5 leituras
        self.cliff_confidence_threshold = config.get('cliff_confidence', 3)  # 3/5 leituras
        
        # Histórico para histerese
        self.airborne_history = deque(maxlen=5)
        self.line_history = deque(maxlen=5)
        self.cliff_history = deque(maxlen=5)
        
        # Estado atual
        self.current_situation = "normal"
        self.cliff_sensor_index = None  # Qual sensor detectou cliff
        
        # Estatísticas
        self.airborne_count = 0
        self.line_detections = 0
        self.cliff_detections = 0
        
    def detect(self, is_ground: any) -> Tuple[str, dict]:
        """
        Detecta situação atual baseado em sensores Ground IR.
        
        Args:
            is_ground: [FL, FC1, FC2, FR] - True = detecta, False = não detecta
            
        Returns:
            (situation, details)
            
            situation: "normal", "airborne", "line", "cliff"
            details: {
                'sensors': [bool, bool, bool, bool],
                'confidence': float,
                'cliff_sensor': int or None,
                'line_position': str or None
            }
        """
        # Converte para array
        if isinstance(is_ground, bool):
            # Bool único → assume todos iguais
            sensors = [is_ground] * 4
        elif isinstance(is_ground, (list, tuple)):
            sensors = list(is_ground)
        elif isinstance(is_ground, np.ndarray):
            sensors = is_ground.tolist()
        else:
            # Dados inválidos
            return "unknown", {'sensors': [True]*4, 'confidence': 0.0}
        
        # Garante 4 sensores
        while len(sensors) < 4:
            sensors.append(True)
        sensors = sensors[:4]
        
        # ===== DETECÇÃO 1: AIRBORNE (levantado) =====
        # Todos os 4 sensores detectado no chão
        if sensors.count(False) == 4:
            self.airborne_history.append(True)
            
            if sum(self.airborne_history) >= self.airborne_threshold:
                self.airborne_count += 1
                self.current_situation = "airborne"
                return "airborne", {
                    'sensors': sensors,
                    'confidence': sum(self.airborne_history) / len(self.airborne_history),
                    'cliff_sensor': None,
                    'line_position': None
                }
        else:
            self.airborne_history.append(False)
        
        # ===== DETECÇÃO 2: LINE (linha no centro) =====
        # Sensores centrais (índices 1 e 2) detectam, laterais não
        if sensors.count(False)==1:
            self.line_history.append(True)
            
            if sum(self.line_history) >= self.line_confidence_threshold:
                self.line_detections += 1
                self.current_situation = "line"
                return "line", {
                    'sensors': sensors,
                    'confidence': sum(self.line_history) / len(self.line_history),
                    'cliff_sensor': None,
                    'line_position': 'center'
                }
        else:
            self.line_history.append(False)
        
        # ===== DETECÇÃO 3: CLIFF (degrau/queda) =====
        # Qualquer sensor não detecta chão (mas não é AIRBORNE)
        if sensors.count(False) > 1 and sensors.count(False) < 4:
            # Identifica qual sensor
            cliff_sensors = [i for i, s in enumerate(sensors) if not s]
            self.cliff_history.append(True)
            
            if sum(self.cliff_history) >= self.cliff_confidence_threshold:
                self.cliff_detections += 1
                self.current_situation = "cliff"
                
                # Nome dos sensores
                sensor_names = ['front_left', 'front_center_1', 'front_center_2', 'front_right']
                cliff_positions = [sensor_names[i] for i in cliff_sensors]
                
                return "cliff", {
                    'sensors': sensors,
                    'confidence': sum(self.cliff_history) / len(self.cliff_history),
                    'cliff_sensor': cliff_sensors[0],
                    'cliff_positions': cliff_positions,
                    'line_position': None
                }
        else:
            self.cliff_history.append(False)
        
        # ===== NORMAL: Todos detectam chão =====
        self.current_situation = "normal"
        return "normal", {
            'sensors': sensors,
            'confidence': 1.0,
            'cliff_sensor': None,
            'line_position': None
        }
    
    def get_statistics(self) -> dict:
        """Retorna estatísticas de detecção."""
        return {
            'airborne_events': self.airborne_count,
            'line_detections': self.line_detections,
            'cliff_detections': self.cliff_detections,
            'current_situation': self.current_situation
        }
    
    def reset(self):
        """Reseta histórico."""
        self.airborne_history.clear()
        self.line_history.clear()
        self.cliff_history.clear()


# ============================================================================
# STATE MANAGER (Gerencia estados do robô)
# ============================================================================

class StateManager:
    """
    Gerencia estado geral do robô baseado em múltiplos sensores.
    """
    
    def __init__(self):
        self.current_state = RobotState.STATIONARY
        self.previous_state = RobotState.STATIONARY
        
        # Histórico de velocidades para detectar STUCK
        self.velocity_history = deque(maxlen=20)  # 2 segundos @ 10Hz
        self.command_history = deque(maxlen=20)
        
        # Contador de tempo no estado atual
        self.state_time = 0.0
        self.last_state_change = time.time()
        
    def update(
        self, 
        speed_cmd: float, 
        angrate_cmd: float,
        is_moving: bool,
        situation: str
    ) -> RobotState:
        """
        Atualiza estado do robô.
        
        Args:
            speed_cmd: Velocidade comandada (cm/s)
            angrate_cmd: Velocidade angular comandada (rad/s)
            is_moving: Flag de movimento
            situation: Situação detectada ("normal", "airborne", "line", "cliff")
            
        Returns:
            Estado atual do robô
        """
        # Salva estado anterior
        self.previous_state = self.current_state
        
        # Atualiza histórico
        self.velocity_history.append(speed_cmd)
        self.command_history.append((speed_cmd, angrate_cmd))
        
        # ===== PRIORIDADE 1: Situações especiais =====
        if situation == "airborne":
            new_state = RobotState.AIRBORNE
        elif situation == "cliff":
            new_state = RobotState.CLIFF_DETECTED
        elif situation == "line":
            new_state = RobotState.LINE_DETECTED
        
        # ===== PRIORIDADE 2: Movimento =====
        elif abs(speed_cmd) < 1.0 and abs(angrate_cmd) < 0.05:
            # Parado
            new_state = RobotState.STATIONARY
        
        elif abs(angrate_cmd) > 0.2:
            # Girando
            new_state = RobotState.ROTATING
        
        elif abs(speed_cmd) >= 1.0:
            # Movendo
            if self._is_stuck(speed_cmd, is_moving):
                new_state = RobotState.STUCK
            else:
                new_state = RobotState.MOVING
        
        else:
            # Mantém estado anterior
            new_state = self.current_state
        
        # ===== DETECÇÃO DE LANDING (retornando ao chão) =====
        if self.current_state == RobotState.AIRBORNE and situation == "normal":
            new_state = RobotState.LANDING
        
        # Atualiza estado
        if new_state != self.current_state:
            self.last_state_change = time.time()
            self.state_time = 0.0
        else:
            self.state_time = time.time() - self.last_state_change
        
        self.current_state = new_state
        return new_state
    
    def _is_stuck(self, speed_cmd: float, is_moving: bool) -> bool:
        """
        Detecta se robô está travado.
        
        Lógica: Comando de movimento presente mas robô não se move.
        """
        if len(self.velocity_history) < 10:
            return False
        
        # Tem comando de movimento?
        last10 = list(self.command_history)[-10:]
        has_command = any(abs(cmd[0]) > 1.0 for cmd in last10)

        
        # Mas não está se movendo?
        not_moving = not is_moving
        
        # Stuck se comando presente por >1s mas não move
        return has_command and not_moving and self.state_time > 1.0


# ============================================================================
# ADAPTADOR PRINCIPAL (Simplificado)
# ============================================================================

class SLAM2Adapter:
    """
    Adaptador SIMPLIFICADO focado em detecção de situações.
    
    NÃO faz:
    - Localização (x, y, theta) ← Use seu estimador!
    - EKF
    - Odometria
    
    FAZ:
    - Detecta AIRBORNE (levantado)
    - Detecta LINE (linha no centro)
    - Detecta CLIFF (degrau/queda)
    - Gerencia estados do robô
    """
    
    def __init__(self, config: dict = None):
        """
        Args:
            config: Configuração opcional do detector
        """
        if config is None:
            config = {}
        
        # Detectores
        self.situation_detector = SituationDetector(config)
        self.state_manager = StateManager()
        
        # Estatísticas
        self.update_count = 0
        
        print("✓ SLAM 2.0 Situation Detector inicializado")
        print("  - Detecta: AIRBORNE, LINE, CLIFF")
        print("  - Estados: STATIONARY, MOVING, ROTATING, STUCK, AIRBORNE, LANDING, CLIFF_DETECTED, LINE_DETECTED")
    
    def update(self, sensor_data: SensorData) -> RobotState:
        """
        Atualiza detector de situações.
        
        Args:
            sensor_data: Dados dos sensores
            
        Returns:
            Estado atual do robô
        """
        self.update_count += 1
        
        # Detecta situação
        situation, details = self.situation_detector.detect(sensor_data.is_ground)
        
        # Atualiza estado
        state = self.state_manager.update(
            speed_cmd=sensor_data.speed_cmd,
            angrate_cmd=sensor_data.angrate_cmd,
            is_moving=sensor_data.is_moving,
            situation=situation
        )
        
        return state
    
    def get_state(self) -> RobotState:
        """Retorna estado atual."""
        return self.state_manager.current_state
    
    def get_situation(self) -> str:
        """Retorna situação atual ("normal", "airborne", "line", "cliff")."""
        return self.situation_detector.current_situation
    
    def get_details(self) -> dict:
        """Retorna detalhes da última detecção."""
        # Re-detecta para obter detalhes atualizados
        situation, details = self.situation_detector.detect(
            self.situation_detector.airborne_history  # Usa último valor
        )
        return details
    
    def should_stop(self) -> bool:
        """Indica se deve parar (cliff ou airborne)."""
        return self.state_manager.current_state in [
            RobotState.CLIFF_DETECTED,
            RobotState.AIRBORNE
        ]
    
    def get_statistics(self) -> dict:
        """Retorna estatísticas completas."""
        detector_stats = self.situation_detector.get_statistics()
        
        return {
            'update_count': self.update_count,
            'current_state': self.state_manager.current_state.value,
            'current_situation': detector_stats['current_situation'],
            'airborne_events': detector_stats['airborne_events'],
            'line_detections': detector_stats['line_detections'],
            'cliff_detections': detector_stats['cliff_detections'],
            'state_time': self.state_manager.state_time
        }
    
    def reset(self):
        """Reseta todos os detectores."""
        self.situation_detector.reset()
        self.state_manager = StateManager()


# ============================================================================
# TESTES
# ============================================================================

if __name__ == "__main__":
    print("=" * 70)
    print("SLAM 2.0 - Teste de Detecção de Situações")
    print("=" * 70)
    
    adapter = SLAM2Adapter()
    
    # ===== TESTE 1: Normal (todos detectam chão) =====
    print("\n[Teste 1] Situação normal - todos sensores detectam chão")
    sensor_data = SensorData(
        is_ground=[True, True, True, True],
        speed_cmd=10.0,
        angrate_cmd=0.0,
        is_moving=True,
        timestamp=time.time()
    )
    state = adapter.update(sensor_data)
    print(f"  Estado: {state.value}")
    print(f"  Situação: {adapter.get_situation()}")
    
    # ===== TESTE 2: Airborne (todos NÃO detectam) =====
    print("\n[Teste 2] AIRBORNE - robô levantado (todos sensores = False)")
    for i in range(5):  # Precisa 4/5 para confirmar
        sensor_data.is_ground = [False, False, False, False]
        state = adapter.update(sensor_data)
    print(f"  Estado: {state.value}")
    print(f"  Situação: {adapter.get_situation()}")
    print(f"  Deve parar: {adapter.should_stop()}")
    
    # ===== TESTE 3: Linha (centrais detectam) =====
    adapter.reset()
    print("\n[Teste 3] LINE - linha detectada (sensores centrais)")
    for i in range(5):
        sensor_data.is_ground = [False, True, True, False]  # Só centrais
        state = adapter.update(sensor_data)
    print(f"  Estado: {state.value}")
    print(f"  Situação: {adapter.get_situation()}")
    
    # ===== TESTE 4: Cliff (um sensor não detecta) =====
    adapter.reset()
    print("\n[Teste 4] CLIFF - degrau à frente esquerda")
    for i in range(5):
        sensor_data.is_ground = [False, True, True, True]  # FL não detecta
        state = adapter.update(sensor_data)
    print(f"  Estado: {state.value}")
    print(f"  Situação: {adapter.get_situation()}")
    print(f"  Deve parar: {adapter.should_stop()}")
    
    # ===== TESTE 5: Landing (retornando ao chão) =====
    print("\n[Teste 5] LANDING - retornando ao chão")
    sensor_data.is_ground = [True, True, True, True]
    state = adapter.update(sensor_data)
    print(f"  Estado: {state.value}")
    print(f"  Situação: {adapter.get_situation()}")
    
    # ===== Estatísticas =====
    print("\n" + "=" * 70)
    print("Estatísticas:")
    stats = adapter.get_statistics()
    for key, value in stats.items():
        print(f"  {key}: {value}")
    
    print("\n✓ Todos os testes completos!")
    print("=" * 70)
