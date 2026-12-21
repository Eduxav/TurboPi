# ============================================================================
# BILI - HARDWARE TURBOPI
# Integração completa com o robô TurboPi
# ============================================================================

import time
import math
import threading
from typing import Tuple, Optional, Dict, List
from dataclasses import dataclass
from app_config import calconfig
cfg = calconfig.load_config()



class BiliTurboPiHardware:
    """
    Controle completo do hardware do TurboPi para o Bili.
    Inclui: LEDs, movimento, câmera (servos), sensores.
    """
    
    def __init__(self, board):
        """
        :param board: Instância da classe Board do turbopi_lib
        :param config: Configurações personalizadas (opcional)
        """
        self.board = board
        self.cfg = cfg
        calconfig.subscribe(self)
        self.load_config()
        # Estado dos servos da câmera
        self.tilt = self.cfg.tilt_center
        self.pan = self.cfg.pan_center
        self.tilt_old = self.tilt
        self.pan_old = self.pan
        
        # Estado do movimento
        self.velocity = 0.0
        self.direction = 0.0
        self.angular_rate = 0.0
        self.cor_ang_rate = 1.0
        self.is_moving = False
        
        # Estado dos LEDs
        self.current_led_color = "off"
        
        # Thread de monitoramento
        self._monitoring = False
        self._monitor_thread = None
        
        # Inicializa hardware
        self._initialize_hardware()
    
    def _initialize_hardware(self):
        """Inicializa hardware: para motores, centraliza câmera, desliga LEDs."""
        print("🔧 Inicializando hardware do TurboPi...")
        
        # Para motores
        self.stop_moving()
        
        # Centraliza câmera
        self.reset_camera()
        
        # Desliga LEDs
        self.set_led_color("off")
        
        print("✅ Hardware TurboPi inicializado!")
    
    def load_config(self):
        self.cfg.max_speed_cmps=self.cfg.car.max_speed_cmps
        self.cfg.min_speed_cmps=self.cfg.car.min_speed_cmps
        self.cfg.max_radratio_rps=self.cfg.car.max_radratio_rps
        self.cfg.min_radratio_rps=self.cfg.car.min_radratio_rps
        self.cfg.direction_to_forward=self.cfg.car.Direction_to_foward
        self.cfg.servo_tilt_id=self.cfg.servos.tiltid
        self.cfg.servo_pan_id=self.cfg.servos.panid
        self.cfg.servo_duration=self.cfg.servos.duration
        self.cfg.tilt_center=self.cfg.servos.initial.tilt
        self.cfg.tilt_min=self.cfg.servos.tilt[0]
        self.cfg.tilt_max=self.cfg.servos.tilt[1]
        self.cfg.pan_center=self.cfg.servos.initial.pan
        self.cfg.pan_min=self.cfg.servos.pan[0]
        self.cfg.pan_max=self.cfg.servos.pan[1]
        self.cfg.led_blink_on=0.01
        self.cfg.led_blink_off=0.9
    # ========================================================================
    # CONTROLE DE LEDs
    # ========================================================================

    def set_led_color(self, color: str):
        """
        Define cor dos LEDs RGB.

        Aceita várias formas de texto (voz ou comando):
        vermelho, verde, azul, branco, amarelo, roxo, ciano,
        laranja, rosa, off, arco iris, piscando
        """

        if not color:
            color = "off"

        color = color.strip()

        # normalização de nomes
        color_alias = {
            "Vermelho": "vermelho",
            "Verde": "verde",
            "Azul": "azul",
            "Branco": "branco",
            "Amarelo": "amarelo",
            "Roxo": "roxo",
            "Ciano": "ciano",
            "Laranja": "laranja",
            "Rosa": "rosa",
            "Off": "off",
            "Desligado": "off",
            "OFF": "off",
            "vermelho": "vermelho",
            "verde": "verde",
            "azul": "azul",
            "branco": "branco",
            "amarelo": "amarelo",
            "roxo": "roxo",
            "ciano": "ciano",
            "laranja": "laranja",
            "rosa": "rosa",
            "off": "off",
            "arco iris": "arco iris",
            "piscando": "piscando",
        }

        color = color_alias.get(color, "off")

        # mapa RGB
        color_map = {
            "vermelho": (255, 0, 0),
            "verde": (0, 255, 0),
            "azul": (0, 0, 255),
            "branco": (255, 255, 255),
            "amarelo": (255, 255, 0),
            "ciano": (0, 255, 255),
            "roxo": (128, 0, 128),
            "rosa": (255, 105, 180),
            "laranja": (255, 165, 0),
            "off": (0, 0, 0),
        }

        self.board.setRGBMode(0)  # modo manual

        # -----------------------------
        # modos especiais
        # -----------------------------

        if color == "arco iris":
            self.led_breathing()
            self.current_led_color = color
            return

        if color == "piscando":
            rgb = (255, 255, 255)

        else:
            rgb = color_map.get(color, (0, 0, 0))

        # -----------------------------
        # aplica cor
        # -----------------------------

        self.board.set_rgb([[1, rgb[0], rgb[1], rgb[2]],[2, rgb[0], rgb[1], rgb[2]],[3, rgb[0], rgb[1], rgb[2]],[4, rgb[0], rgb[1], rgb[2]],[5, rgb[0], rgb[1], rgb[2]],[6, rgb[0], rgb[1], rgb[2]]])

        # sensor inferior
        self.board.setPixelColor(0, rgb)
        self.board.setPixelColor(1, rgb)

        self.current_led_color = color
    def led_breathing(self, color: str = "azul"):
        """Ativa modo respiração (breathing) nos LEDs."""
        self.board.setRGBMode(1)  # Modo breathing
        
        # Define ciclos de respiração
        color_map = {
            "vermelho": (0, 1, 2),  # R, G, B
            "verde": (1, 0, 2),
            "azul": (2, 1, 0),
        }
        
        rgb_channels = color_map.get(color.lower(), (2, 1, 0))
        
        # LED 1
        self.board.setBreathCycle(0, rgb_channels[0], 2000)
        self.board.setBreathCycle(0, rgb_channels[1], 3300)
        self.board.setBreathCycle(0, rgb_channels[2], 4700)
        
        # LED 2
        self.board.setBreathCycle(1, rgb_channels[0], 4600)
        self.board.setBreathCycle(1, rgb_channels[1], 2000)
        self.board.setBreathCycle(1, rgb_channels[2], 3400)
        
        print(f"💨 LED Breathing: {color}")
    
    def led_symphony(self):
        """Ativa modo sinfonia (rainbow breathing)."""
        self.board.startSymphony()
        print("🌈 LED Symphony ativado!")
    
    # ========================================================================
    # CONTROLE DE MOVIMENTO
    # ========================================================================
    def move_forward(
        self, 
        speed_cmps: float, 
        direction_deg: float = 0, 
        angular_rate_rps: float = 0
    ) -> bool:
        """
        Move o robô usando coordenadas polares.
        
        :param speed_cmps: Velocidade em cm/s (-max_speed a +max_speed)
        :param direction_deg: Direção em graus (0=frente, 90=esquerda, 180=trás, 270=direita)
        :param angular_rate_rps: Taxa de rotação em rad/s
        :return: True se está em movimento
        """
        # Limita velocidade
        speed_cmps = max(-self.cfg.max_speed_cmps, min(speed_cmps, self.cfg.max_speed_cmps))
        
        # Aplica velocidade mínima se não for zero
        if abs(speed_cmps) < self.cfg.min_speed_cmps and speed_cmps != 0:
            speed_cmps = self.cfg.min_speed_cmps if speed_cmps > 0 else -self.cfg.min_speed_cmps
        
        # Limita rotação
        angular_rate_rps = max(-self.cfg.max_radratio_rps, min(angular_rate_rps, self.cfg.max_radratio_rps))
        
        # Aplica rotação mínima se não for zero
        if abs(angular_rate_rps) < self.cfg.min_radratio_rps and angular_rate_rps != 0:
            angular_rate_rps = self.cfg.min_radratio_rps if angular_rate_rps > 0 else -self.cfg.min_radratio_rps
        
        # Ajusta direção com offset
        direction = direction_deg + self.cfg.direction_to_forward
        
        # Converte para mm/s
        speed_mmps = speed_cmps * 10.0
        
        # Envia comando
        self.board.set_velocity(speed_mmps, direction, angular_rate_rps,self.cfg.car)
        
        # Atualiza estado
        self.velocity = speed_mmps
        self.direction = direction
        self.angular_rate = angular_rate_rps
        self.is_moving = (speed_mmps != 0 or angular_rate_rps != 0)
        
        return self.is_moving

    def move_xyw(self, vx_cmps: float, vy_cmps: float, angular_rate_rps: float) -> bool:
        """
        Move cartesiano + rotação simultânea.

        Convenção da camada Hardware:
          vx_cmps: +frente, -trás
          vy_cmps: +esquerda, -direita
          angular_rate_rps: +anti-horário

        Convenção do Board:
          x = lateral (+direita)
          y = frente  (+frente)
        """
        # Ajuste do sinal da rotação, conforme sua placa
        angular_rate_rps = -angular_rate_rps

        # Hardware -> Board
        board_x =  vy_cmps   # hardware +esquerda => board x negativo
        board_y =  vx_cmps   # hardware +frente   => board y positivo

        speedcorr = 255 / 60
        velocity = speedcorr * math.hypot(board_x, board_y)

        # Ângulo no board:
        # 0° = frente (y+)
        # 90° = direita (x+)
        velocity_x_cmps = board_x ; velocity_y_cmps = board_y
        if velocity_x_cmps == 0:
            direction = 90 if velocity_y_cmps >= 0 else 270
        else:
            if velocity_y_cmps == 0:
                direction = 0 if velocity_x_cmps > 0 else 180
            else:
                direction = math.atan(velocity_y_cmps / velocity_x_cmps)
                direction = direction * 180 / math.pi
                if velocity_x_cmps < 0:
                    direction += 180
                elif velocity_y_cmps < 0:
                    direction += 360
        # print(
            # f"move_xyw hw(vx={vx_cmps:.2f}, vy={vy_cmps:.2f}, w={angular_rate_rps:.2f}) "
            # f"-> board(x={board_x:.2f}, y={board_y:.2f}) "
            # f"vel={velocity:.2f} dir={direction:.1f}"
        # )

        self.board.set_velocity(velocity, direction, angular_rate_rps, self.cfg.car)
        return (vx_cmps != 0 or vy_cmps != 0 or angular_rate_rps != 0)

    def translation(self, velocity_x_cmps: float, velocity_y_cmps: float) -> bool:
        """
        Mantendo sua interface atual:
          velocity_x_cmps = lateral (+direita, -esquerda)
          velocity_y_cmps = longitudinal (+frente, -trás)
        """
        speedcorr = 255/60

        self.board.translation(speedcorr * velocity_x_cmps, speedcorr * velocity_y_cmps,self.cfg.car)
        return (velocity_x_cmps != 0 or velocity_y_cmps != 0)

    def stop_moving(self):
        """Para completamente o robô."""
        self.board.reset_motors()
        self.velocity = 0
        self.direction = 0
        self.angular_rate = 0
        self.is_moving = False
    
    def rotate_in_place(self, angular_rate_rps: float):
        """Rotaciona no próprio eixo."""
        return self.move_forward(0, 0, angular_rate_rps)
    
    # ========================================================================
    # CONTROLE DA CÂMERA (SERVOS)
    # ========================================================================
    
    def set_camera_angle(self, tilt_deg: Optional[float] = None, pan_deg: Optional[float] = None) -> bool:
        """
        Define ângulo da câmera.
        
        :param tilt_deg: Ângulo vertical (-90 a +90, 0=centro)
        :param pan_deg: Ângulo horizontal (-90 a +90, 0=centro)
        :return: True se houve mudança
        """
        changed = False
        
        if tilt_deg is not None:
            # Converte de graus para valor PWM (1000-2000)
            tilt_pwm = self.cfg.tilt_center + int(tilt_deg * 5.56)  # ~500/90
            tilt_pwm = max(self.cfg.tilt_min, min(tilt_pwm, self.cfg.tilt_max))
            
            if tilt_pwm != self.tilt:
                self.tilt = tilt_pwm
                changed = True
        
        if pan_deg is not None:
            # Converte de graus para valor PWM (500-2500)
            pan_pwm = self.cfg.pan_center + int(pan_deg * 11.11)  # ~1000/90
            pan_pwm = max(self.cfg.pan_min, min(pan_pwm, self.cfg.pan_max))
            
            if pan_pwm != self.pan:
                self.pan = pan_pwm
                changed = True
        
        if changed:
            self._update_servos()
        
        return changed
    
    def _update_servos(self) -> bool:
        """Envia comando para atualizar servos."""
        if self.tilt == self.tilt_old and self.pan == self.pan_old:
            return False
        
        self.board.pwm_servo_set_position(
            self.cfg.servo_duration,
            [
                [self.cfg.servo_tilt_id, self.tilt],
                [self.cfg.servo_pan_id, self.pan],
            ],
        )
        
        self.tilt_old = self.tilt
        self.pan_old = self.pan
        return True
    
    def nod_yes(self, times: int = 2, speed: float = 0.3):
        """Faz movimento de 'sim' com a câmera."""
        print("👍 Acenando 'sim'")
        original_tilt = self.tilt
        
        for _ in range(times):
            self.set_camera_angle(tilt_deg=20)
            time.sleep(speed)
            self.set_camera_angle(tilt_deg=-20)
            time.sleep(speed)
        
        # Volta ao centro
        self.tilt = original_tilt
        self._update_servos()
    
    def shake_no(self, times: int = 2, speed: float = 0.3):
        """Faz movimento de 'não' com a câmera."""
        print("👎 Acenando 'não'")
        original_pan = self.pan
        
        for _ in range(times):
            self.set_camera_angle(pan_deg=30)
            time.sleep(speed)
            self.set_camera_angle(pan_deg=-30)
            time.sleep(speed)
        
        # Volta ao centro
        self.pan = original_pan
        self._update_servos()
    
    def reset_camera(self):
        """Centraliza a câmera."""
        self.tilt = self.cfg.tilt_center
        self.pan = self.cfg.pan_center
        self._update_servos()
        print("📷 Câmera centralizada")
    
    def look_at(self, x_offset: float, y_offset: float):
        """
        Aponta câmera para um offset relativo.
        
        :param x_offset: -1 a +1 (esquerda/direita)
        :param y_offset: -1 a +1 (baixo/cima)
        """
        pan_deg = x_offset * 90  # -90 a +90
        tilt_deg = -y_offset * 45  # -45 a +45 (invertido)
        self.set_camera_angle(tilt_deg, pan_deg)
    
    # ========================================================================
    # SENSORES
    # ========================================================================
    
    def get_distance(self) -> Optional[float]:
        """
        Lê distância do sensor ultrassônico.
        
        :return: Distância em cm ou None
        """
        return self.board.get_sonar()
    
    def get_ground_sensors(self) -> Optional[Tuple[bool, bool, bool]]:
        """
        Lê sensores de linha do chão.
        
        :return: (esquerda, centro, direita) - True = linha detectada
        """
        data = self.board.readData4InfraRed()
        if data:
            return tuple(bool(x) for x in data)
        return None
    
    def get_imu(self) -> Optional[Tuple]:
        """
        Lê IMU (acelerômetro + giroscópio).
        
        :return: (ax, ay, az, gx, gy, gz) ou None
        """
        return self.board.get_imu()
    
    def get_battery(self) -> Optional[float]:
        """
        Lê tensão da bateria.
        
        :return: Tensão em mV ou None
        """
        return self.board.get_battery()
    
    # ========================================================================
    # BUZZER
    # ========================================================================
    
    def beep(self, freq: int = 2000, duration: float = 0.1):
        """
        Emite um único bip.
        
        :param freq: Frequência em Hz
        :param duration: Duração do bip em segundos
        """
        # set_buzzer(freq, on_time, off_time, repeat)
        # A biblioteca já converte on_time e off_time para ms internamente
        # Para um único bip: off_time=0, repeat=1
        self.board.set_buzzer(freq, duration, 0.0, 1)
        time.sleep(duration+ 0.01)
        self.board.set_buzzer(0, duration, 0.0, 1)

    def play_tone(self, freq: int, duration: float):
        """
        Toca um tom específico.
        
        :param freq: Frequência em Hz
        :param duration: Duração em segundos
        """
        self.board.set_buzzer(freq, duration, 0.0, 1)
        time.sleep(duration + 0.01)  # Aguarda término + margem
    
    def play_melody(self, notes: List[Tuple[int, float]]):
        """
        Toca uma melodia (sequência de notas).
        
        :param notes: Lista de (frequência, duração)
        
        Exemplo:
            play_melody([
                (262, 0.2),  # Dó
                (294, 0.2),  # Ré
                (330, 0.2),  # Mi
            ])
        """
        for freq, duration in notes:
            self.board.set_buzzer(freq, duration, 0.0, 1)
            time.sleep(duration + 0.05)  # Aguarda nota + pequena pausa
        self.board.set_buzzer(0, 0, 0.0, 1)
 
    # ========================================================================
    # CALLBACKS PARA O BILI
    # ========================================================================
    
    def callback_led(self, **kwargs):
        """
        Callback de LED para sistema de reações do Bili.
        Aceita parâmetros flexíveis do sistema de reações.
        """
        cor = kwargs.get("cor", "azul")
        padrao = kwargs.get("padrao", "fixo")
        duracao = kwargs.get("duracao", 1.0)
        
        if padrao == "breathing":
            self.led_breathing(cor)
            time.sleep(duracao)
            self.set_led_color("off")
        elif padrao == "symphony":
            self.led_symphony()
            time.sleep(duracao)
            self.set_led_color("off")
        elif padrao == "fixo":
            self.set_led_color(cor)
            time.sleep(duracao)
            self.set_led_color("off")
        elif padrao == "desligar" or cor == "off":
            self.set_led_color("off")
        else:
            self.set_led_color(cor)
            if duracao > 0:
                time.sleep(duracao)
                self.set_led_color("off")
    
    def callback_movimento(self, **kwargs):
        """
        Callback de movimento para Bili.
        Aceita parâmetros flexíveis.
        """
        acao = kwargs.get("acao", "parar")
        
        if acao == "frente":
            speed = kwargs.get("speed", 15.0)
            self.move_forward(speed, 0, 0)
        elif acao == "tras":
            speed = kwargs.get("speed", 15.0)
            self.move_forward(-speed, 0, 0)
        elif acao == "esquerda":
            speed = kwargs.get("speed", 15.0)
            self.move_forward(speed, 90, 0)
        elif acao == "direita":
            speed = kwargs.get("speed", 15.0)
            self.move_forward(speed, 270, 0)
        elif acao == "rodar_esquerda":
            angular = kwargs.get("angular", 1.0)
            self.rotate_in_place(angular)
        elif acao == "rodar_direita":
            angular = kwargs.get("angular", 1.0)
            self.rotate_in_place(-angular)
        elif acao == "parar":
            self.stop_moving()
    
    def callback_camera(self, **kwargs):
        """
        Callback de câmera para Bili.
        Aceita parâmetros flexíveis.
        """
        acao = kwargs.get("acao", "centralizar")
        
        if acao == "sim":
            times = kwargs.get("times", 2)
            self.nod_yes(times)
        elif acao == "nao":
            times = kwargs.get("times", 2)
            self.shake_no(times)
        elif acao == "centralizar":
            self.reset_camera()
        elif acao == "olhar":
            x = kwargs.get("x", 0)
            y = kwargs.get("y", 0)
            self.look_at(x, y)
        elif acao == "angulo":
            tilt = kwargs.get("tilt")
            pan = kwargs.get("pan")
            self.set_camera_angle(tilt, pan)
    
    def callback_som(self, **kwargs):
        """
        Callback de som para Bili.
        Aceita parâmetros flexíveis.
        
        Parâmetros:
            arquivo (str): Caminho para arquivo de som (compatibilidade com BiliSons)
            acao (str): Tipo de som ("beep", "melodia", "tom")
            freq (int): Frequência em Hz
            duration (float): Duração em segundos
            notes (list): Lista de notas para melodia
        """
        # Se vier "arquivo" (compatibilidade com sistema de reações padrão)
        if "arquivo" in kwargs:
            arquivo = kwargs["arquivo"]
            # Mapeia apenas arquivos conhecidos
            if "oi" in arquivo.lower() or "hello" in arquivo.lower():
                self.play_melody([(262, 0.15), (330, 0.15), (392, 0.2)])  # Dó-Mi-Sol
            elif "tchau" in arquivo.lower() or "bye" in arquivo.lower():
                self.play_melody([(392, 0.15), (330, 0.15), (262, 0.2)])  # Sol-Mi-Dó
            elif "confuso" in arquivo.lower():
                self.beep(800, 0.1)
                time.sleep(0.05)
                self.beep(600, 0.1)
            elif "animado" in arquivo.lower() or "feliz" in arquivo.lower():
                self.play_melody([
                    (523, 0.1), (587, 0.1), (659, 0.1), (698, 0.15)
                ])  # Dó-Ré-Mi-Fá
            # Se arquivo não reconhecido, simplesmente ignora (sem beep)
            return
        
        # Sistema alternativo por "acao" (apenas se explicitamente chamado)
        acao = kwargs.get("acao")
        
        if acao == "beep":
            freq = kwargs.get("freq", 2000)
            duration = kwargs.get("duration", 0.1)
            self.beep(freq, duration)
        elif acao == "melodia":
            notes = kwargs.get("notes", [])
            if notes:
                self.play_melody(notes)
            else:
                # Melodia padrão alegre
                self.play_melody([
                    (262, 0.2), (294, 0.2), (330, 0.2), (349, 0.2)
                ])
        elif acao == "tom":
            freq = kwargs.get("freq", 1000)
            duration = kwargs.get("duration", 0.5)
            self.play_tone(freq, duration)
        # Se não houver ação definida, não faz nada
    def on_calibration_update(self, cfg_new):
        self.cfg = cfg_new
        self.load_config()
    
    # ========================================================================
    # MONITORAMENTO EM BACKGROUND
    # ========================================================================
    
    def start_monitoring(self):
        """Inicia thread de monitoramento de sensores."""
        if self._monitoring:
            return
        
        self._monitoring = True
        self._monitor_thread = threading.Thread(target=self._monitor_loop, daemon=True)
        self._monitor_thread.start()
        print("👁️  Monitoramento de sensores iniciado")
    
    def stop_monitoring(self):
        """Para thread de monitoramento."""
        self._monitoring = False
        if self._monitor_thread:
            self._monitor_thread.join(timeout=2.0)
        print("👁️  Monitoramento de sensores parado")
    
    def _monitor_loop(self):
        """Loop de monitoramento (override para adicionar lógica)."""
        while self._monitoring:
            # Exemplo: verifica bateria baixa
            battery = self.get_battery()
            if battery and battery < 7000:  # < 7V
                print(f"⚠️  Bateria baixa: {battery/1000:.2f}V")
            
            # Exemplo: verifica obstáculo próximo
            distance = self.get_distance()
            if distance and distance < 10 and self.is_moving:
                print(f"⚠️  Obstáculo detectado: {distance:.1f}cm")
                # self.stop_moving()  # Descomente para parar automaticamente
            
            time.sleep(0.5)
    
    def shutdown(self):
        """Desliga hardware de forma segura."""
        print("🔌 Desligando hardware TurboPi...")
        
        self.stop_monitoring()
        self.stop_moving()
        self.reset_camera()
        self.set_led_color("off")
        
        print("✅ Hardware desligado!")


# ============================================================================
# INTEGRAÇÃO COMPLETA COM O BILI
# ============================================================================

def configurar_bili_turbopi(bili, board):
    """
    Configura Bili com hardware TurboPi completo.
    
    Uso:
        from bili_turbopi_hardware import configurar_bili_turbopi
        from turbopi_lib import Board
        
        board = Board()
        configurar_bili_turbopi(bili, board)
    """
    # Cria controlador de hardware
    hardware = BiliTurboPiHardware(board)
    
    # Registra callbacks
    bili.configurar_hardware({
        "led": hardware.callback_led,
        "movimento": hardware.callback_movimento,
        "camera": hardware.callback_camera,
        "som": hardware.callback_som,
    })
    
    # Inicia monitoramento
    hardware.start_monitoring()
    
    print("✅ Bili + TurboPi configurado!")
    
    return hardware


# ============================================================================
# TESTE DO HARDWARE
# ============================================================================

if __name__ == "__main__":
    from TurboPi_Board import Board
    
    print("\n🧪 Testando Hardware TurboPi\n")
    
    # Inicializa
    board = Board()
    board.enable_reception(True)
    hardware = BiliTurboPiHardware(board)
    
    try:
        # 1) Teste de LEDs
        print("\n1️⃣ Testando LEDs...")
        for cor in ["vermelho", "verde", "azul", "amarelo", "branco"]:
            hardware.set_led_color(cor)
            time.sleep(1)
        hardware.set_led_color("off")
        
        # 2) Teste de câmera
        print("\n2️⃣ Testando câmera...")
        hardware.nod_yes()
        time.sleep(0.5)
        hardware.shake_no()
        time.sleep(0.5)
        hardware.reset_camera()
        
        # 3) Teste de movimento
        print("\n3️⃣ Testando movimento...")

        print("   move_forward(10, 0, 0) -> deve ir para FRENTE")
        hardware.move_xyw(10, 0, 0)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   move_forward(10, 180, 0) -> deve ir para TRÁS")
        hardware.move_xyw(-10, 0, 0)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   move_forward(10, 90, 0) -> deve ir para LATERAL DIREITA")
        hardware.move_xyw(10, 0, 0.7)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   move_xyw(10, 270, 0) -> deve ir para LATERAL ESQUERDA")
        hardware.move_xyw(10, 0, -0.7)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   translation(0, 3) -> FRENTE")
        hardware.move_xyw(10, 0,0)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   translation(0, -3) -> TRÁS")
        hardware.move_xyw(-10,0,0)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   translation(3, 0) -> DIREITA")
        hardware.move_xyw(0,10, 0)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   translation(-3, 0) -> ESQUERDA")
        hardware.move_xyw(0,-10, 0)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   rotate_in_place(1.0) -> rotação anti-horária")
        hardware.rotate_in_place(1.0)
        time.sleep(2)
        hardware.stop_moving()
        time.sleep(1)

        print("   rotate_in_place(-1.0) -> rotação horária")
        hardware.rotate_in_place(-1.0)
        time.sleep(2)

        hardware.stop_moving()
        print("🛑 Movimento parado")

        print("   Rotação...")
        hardware.rotate_in_place(1.0)
        time.sleep(2)
        
        hardware.stop_moving()
        
        # 4) Teste de sensores
        print("\n4️⃣ Testando sensores...")
        distance = hardware.get_distance()
        print(f"   Distância: {distance} cm")
        
        battery = hardware.get_battery()
        if battery:
            print(f"   Bateria: {battery/1000:.2f}V")
        
        # 5) Teste de som
        print("\n5️⃣ Testando som...")
        hardware.beep()
        
        print("\n✅ Todos os testes concluídos!")
        
    except KeyboardInterrupt:
        print("\n⚠️  Teste interrompido")
    
    finally:
        hardware.shutdown()
