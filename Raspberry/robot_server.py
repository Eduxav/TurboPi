#!/usr/bin/env python3
# -*- coding: utf-8 -*- ps aux | egrep "robot_server.py|mic_proxy.py" | grep -v egrep

"""
Robot Server (headless) - Raspberry Pi - VERSÃO COMPLETA COM SISTEMA EVOLUTIVO

- ✅ Sistema de memória evolutiva
- ✅ Processamento local de comandos
- ✅ TTS com voz robótica
- ✅ Aprendizado contínuo
- ✅ Mantém compatibilidade legado (apply_command)
"""

import os
os.environ["ORT_LOGGING_LEVEL"] = "3"  # 0=verbose,1=info,2=warning,3=error,4=fatal

import sys, time, math, signal, threading, subprocess, re, zlib, traceback
from collections import deque
from typing import Tuple, Optional, Any, Dict
from typing import List

import numpy as np
import cv2,json
import zmq, msgpack
import mediapipe as mp
from picamera2 import Picamera2

# -------- config do projeto --------
from app_config import calconfig
cfg = calconfig.load_config()
sys.path.append(cfg.paths.turbopi_root)

os.environ["CPUINFO_LOG_LEVEL"] = "error"
os.environ["TF_CPP_MIN_LOG_LEVEL"] = "2"

ALARME = 1.5

from imu_compass_bno05x import BNO055

# -------- libs do projeto --------
from TurboPi_Board import Board
from turbopi_hardware import BiliTurboPiHardware
from INA226 import BatteryINA226
from FaceTracking import Gesture, EyeTracker, FaceDetector, AutoHeadlight

from turbo_voice import TurboPiVoice, alsa_set_volume_like_alsamixer
from mic_proxy import RaspiVoiceSystem

# ========================================
# Sistema Evolutivo (opcional)
# ========================================
try:
    from raspbot_memory import RaspBotMemory
    from local_command_processor import LocalCommandProcessor
    EVOLUTIVE_SYSTEM_AVAILABLE = True
    print("✅ Sistema evolutivo carregado")
except ImportError as e:
    print(f"⚠️  Sistema evolutivo não disponível: {e}")
    EVOLUTIVE_SYSTEM_AVAILABLE = False

from SLAM2.slam2_adapter import SLAM2Adapter, RobotState as Slam2RobotState
from SLAM2.occupancy_grid_mapper import OccupancyGridMapper
from SLAM2.pose_estimator import TurboPiPoseEstimator  # ⚠️ NÃO importar RobotState daqui (conflita)
from SLAM2.AStarPlanner import AStarPlanner,AStarOptions
from SLAM2.PurePursuitController import TurboPiPurePursuitNavigator,DockChargeV4
from SLAM2.yaw_rate_controller import YawRateController
from SLAM2.MCP23017Bumpers import MCP23017Bumpers,BumpRecovery
from SLAM2.StuckRecovery import StuckRecovery,StuckConfig
from SLAM2.nav_helpers import GateCrosser, GateCrossConfig, DynamicObstacleLayer,slice_path_by_length
from SLAM2.mapperupdatemanager import MapperUpdateManager
from SLAM2.sonaravoidanceFSM import SonarAvoidanceFSM
from SLAM2.explorer import FrontierExplorer, ExploreConfig
from SLAM2.DynamicObjectTracker import DynamicObjectTracker

from safety.cliff_detector import CliffDetector


from lidar_reader_c1 import C1LidarReader
from cpuload import PiCpuMonitor

CFG_PATH = "/home/pi/FaceDetect/Calibration.yaml"
XVF_HOST_PATH = "/home/pi/RaspBot_V1.1/reSpeaker_XVF3800_USB_4MIC_ARRAY-master/host_control/rpi_64bit/xvf_host"

from xvf3800_doa_reader import XVF3800DoaReader

class RaspBotMemory:
    def __init__(self, *args, **kwargs):
        self.memory = {"stats": {"total_interactions": 0}}
    def add_interaction(self, *args, **kwargs): pass
    def save(self): pass
    def get_context_summary(self): return "Sistema evolutivo desabilitado"
    def get_stats_summary(self): return ""

class LocalCommandProcessor:
    def __init__(self, *args, **kwargs): pass
    def process(self, text): return False, {}


def _parse_voice_command(cmd_str: str):
    """
    Recebe algo como 'MOVER:frente,15' ou 'CAMERA:olhar,-0.5,0.2'
    Retorna: (NAME, [param1, param2, ...]) tudo em string.
    """
    try:
        name, params = cmd_str.split(":", 1)
        name = name.strip().upper()
        params = [p.strip() for p in params.split(",")] if params else []
        return name, params
    except Exception:
        return None, []

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def wrap_pi(a: float) -> float:
    return float(np.arctan2(np.sin(a), np.cos(a)))

# helper para fazer switch
def _switch_to_saved_global():
    # entra em global e troca referências ativas
    self._boot_mode = "GLOBAL"
    self.mapper = self.mapper_saved
    self.pose_est = self.pose_est_saved

    # troca contexto do navigator
    self.nav.mapper = self.mapper_saved
    self.nav.pose_est = self.pose_est_saved

    # replan imediato
    self._force_replan = True

    # opcional: reset do nav se existir
    if hasattr(self.nav, "reset"):
        try:
            self.nav.reset()
        except Exception:
            pass

    print("[BOOT] SWITCH -> GLOBAL (saved map)")
    
class Controldelay:
    def __init__(self, hold_time: float = 1.0):
        self.hold_time = hold_time
        self._saida = False
        self._t_desligar = None

    def atualiza_saida(self, flag_pwm: bool, flag_motor: bool) -> bool:
        agora = time.monotonic()

        if flag_pwm or flag_motor:
            self._saida = True
            self._t_desligar = None
            return self._saida

        if self._saida:
            if self._t_desligar is None:
                self._t_desligar = agora + self.hold_time

            if agora >= self._t_desligar:
                self._saida = False
                self._t_desligar = None

        return self._saida

class KillProcessos:
    @staticmethod
    def pids_using_device(device):
        try:
            cp = subprocess.run(["fuser", device], capture_output=True, text=True)
        except FileNotFoundError:
            raise RuntimeError("fuser não encontrado. Instale: sudo apt install psmisc")
        if cp.returncode not in (0, 1):
            raise RuntimeError(f"Erro fuser: {cp.stderr.strip()}")
        out = cp.stdout.strip()
        return [int(x) for x in out.split()] if out else []

    @staticmethod
    def kill_pids(pids, gentle_timeout=1.0):
        if not pids:
            return
        is_root = (os.geteuid() == 0)
        for pid in pids:
            try:
                if is_root:
                    os.kill(pid, signal.SIGTERM)
                else:
                    subprocess.run(["sudo", "kill", "-15", str(pid)], check=False)
            except ProcessLookupError:
                pass
        time.sleep(gentle_timeout)
        for pid in pids:
            try:
                if is_root:
                    os.kill(pid, signal.SIGKILL)
                else:
                    subprocess.run(["sudo", "kill", "-9", str(pid)], check=False)
            except ProcessLookupError:
                pass

class MapTF:
    """
    Conversões padronizadas (ROS-friendly):
    - mundo (map): metros, x forward, y left
    - grid: (r,c) com r para baixo, c para direita
    - canvas: pixels com y para baixo

    +Y (esquerda)
           ↑
           |
           |
           ●───→ +X (frente)  ← 0°
          robô
    """
    def __init__(self):
        self.cfg = cfg
        calconfig.subscribe(self)

        self.canvas_w_px = int(self.cfg.SLAM2.canvas_w_px)
        self.canvas_h_px = int(self.cfg.SLAM2.canvas_h_px)
        self.world_w_m = float(self.cfg.SLAM2.world_w_m)
        self.world_h_m = float(self.cfg.SLAM2.world_h_m)
        self.grid_res_m = float(self.cfg.SLAM2.grid_res_m)
        self.grid_w, self.grid_h, self.cell_to_px, self.meter_to_px = self.compute_scales(
            self.canvas_w_px, self.canvas_h_px,
            self.world_w_m, self.world_h_m,
            self.grid_res_m
        )

        self.origin_x_m = self.world_w_m*0.5
        self.origin_y_m = self.world_h_m*0.5

        # origem do mundo no centro do canvas
        self.origin_px = (self.canvas_w_px * 0.5, self.canvas_h_px * 0.5)
        self.lidar_x = float(getattr(self.cfg.lidar, "x_m", 0.0))
        self.lidar_y = float(getattr(self.cfg.lidar, "y_m", 0.0))
        self.lidar_yaw_deg = float(getattr(self.cfg.lidar, "yaw_deg", 0.0))

    def ray_end_world(self, pose, ang_deg, dist_m):
        # pose: (x,y,theta_rad) em map
        x, y, th = float(pose[0]), float(pose[1]), float(pose[2])

        # ponto no frame do lidar
        a = math.radians(float(ang_deg) + self.lidar_yaw_deg)
        xl = float(dist_m) * math.cos(a)
        yl = float(dist_m) * math.sin(a)

        # lidar -> base_link (offset)
        xb = xl + self.lidar_x
        yb = yl + self.lidar_y

        # base_link -> map
        c, s = math.cos(th), math.sin(th)
        xw = x + c*xb - s*yb
        yw = y + s*xb + c*yb
        return xw, yw

    def body_to_world(self, x_b, y_b, pose):
        x, y, th = pose  # th em rad
        c, s = math.cos(th), math.sin(th)
        x_w = x + c*x_b - s*y_b
        y_w = y + s*x_b + c*y_b
        return x_w, y_w
        
    def world_to_body(self, x_w, y_w, pose):
        x, y, th = pose  # th em rad

        dx = x_w - x
        dy = y_w - y

        c, s = math.cos(th), math.sin(th)

        x_b =  c*dx + s*dy
        y_b = -s*dx + c*dy

        return x_b, y_b

    def meters_to_px(self, x_m, y_m):
        ox, oy = self.origin_px
        return (ox + x_m * self.meter_to_px, oy - y_m * self.meter_to_px)

    def px_to_meters(self, px_x, px_y):
        ox, oy = self.origin_px
        return ((px_x - ox) / self.meter_to_px, (oy - px_y) / self.meter_to_px)
    def cell_to_meters(self, r: int, c: int):
        c0 = self.grid_w * 0.5
        r0 = self.grid_h * 0.5
        x_m = (c - c0) * self.grid_res_m
        y_m = (r0 - r) * self.grid_res_m
        return x_m, y_m
    def meters_to_cell(self, x_m, y_m):
        # grid centrado (0,0 no meio)
        c0 = self.grid_w * 0.5
        r0 = self.grid_h * 0.5
        c = int(c0 + (x_m / self.grid_res_m))
        r = int(r0 - (y_m / self.grid_res_m))
        r = max(0, min(self.grid_h - 1, r))
        c = max(0, min(self.grid_w - 1, c))
        return r, c
    def compute_scales(self,canvas_w_px, canvas_h_px, world_w_m, world_h_m, grid_res_m):
        grid_w_cells = int(round(world_w_m / grid_res_m))
        grid_h_cells = int(round(world_h_m / grid_res_m))

        cell_to_px_w = canvas_w_px / max(1, grid_w_cells)
        cell_to_px_h = canvas_h_px / max(1, grid_h_cells)

        cell_to_px = min(cell_to_px_w, cell_to_px_h)  # mantém aspecto e cabe no canvas
        meter_to_px = cell_to_px / grid_res_m

        return grid_w_cells, grid_h_cells, cell_to_px, meter_to_px

    def on_calibration_update(self, cfg):
        self.cfg = cfg

class RobotCore:
    def __init__(self):
        self.cfg = cfg
        self.stop_flag = threading.Event()
        self.state_lock = threading.Lock()
        calconfig.subscribe(self)

        # Memória evolutiva
        if EVOLUTIVE_SYSTEM_AVAILABLE:
            self.memory = RaspBotMemory(memory_file="/home/pi/raspbot_memory.json")
            print(f"[RobotCore] 🧠 Memória: {self.memory.get_context_summary()}")
        else:
            self.memory = RaspBotMemory()
        # Lidar
        self.lidarmax_m = self.cfg.lidar.lidarmax_m
        self.lidarmin_m = self.cfg.lidar.lidarmin_m

        self.lidar = C1LidarReader('/dev/ttyUSB0', 460800, self.lidarmax_m)
        self.lidar.start()
        self.lidarscan = np.column_stack([
            np.arange(360, dtype=int),
            np.full(360, np.nan, dtype=float)
        ])
        time.sleep(1)
        # conversoes
        self.tf = MapTF()
        # IMU
        self.imu = BNO055(
            rate_hz=max(1, int( 1/ max(1e-3, self.cfg.app.threading.LidarandIMU))),
        )

        # Board
        self.board = Board()
        # Bat
        
        self.bat = BatteryINA226(
            i2c_bus=1,
            address=0x44)
        try:
            self.board.enable_reception(True)
        except Exception as e:
            print("enable_reception falhou:", e)

        self.cpu_mon = PiCpuMonitor()

        # Hardware
        self.hw = BiliTurboPiHardware(self.board)

        # comandos / feedback
        self.car_speed_cmd_x = 0.0
        self.car_speed_cmd_y = 0.0
        self.car_ang_ratio_cmd = 0.0

        self.car_speed_fdb = 0.0
        self.car_ang_ratio_fdb = 0.0
        try: 
            self.cap = self.open_camera_usb(
                # sizes=(self.cfg.camera.width, self.cfg.camera.height),
                # fps=self.cfg.camera.fps
            )
        except Exception:
            self.cap = None
        time.sleep(.5)

        print("CAMERA USB OK",self.cap )
        try:
            self.back_frame = self._init_back_camera(width=self.cfg.camera.width, 
                height = self.cfg.camera.height
                )     
        except Exception:
            self.back_frame = None

            pass
        self.frame = None
        self.back_frame = None
        self.frame_selected = None
        self.frame_sel_draw = None

        self.back_cam_enab = False
        self.detected_frame = None
        self.detected = None
        self.det_candidate = None

        self.pwmcommanded = False
        self.motorcommanded = False
        self.stationary = True
        # XVF3800
        self.xvf_reader = None
        xcfg = self.cfg.XVF3800
        if getattr(xcfg, "enable", False):
            self.xvf_reader = XVF3800DoaReader(
                xvf_host_path=XVF_HOST_PATH,
                default_energy_threshold=xcfg.default_energy_threshold,
                auto_threshold_factor=xcfg.auto_threshold_factor,
            )
            self.xvf_reader.set_sensitivity_level(xcfg.speak_sensibility)
            self.xvf_reader.boost_p2_output_stereo(level=xcfg.speak_sensibility, force_stereo=True)
            audio_cfg = cfg.app.audio
            alsa_set_volume_like_alsamixer(volume_percent=audio_cfg.volume_percent)
            self.xvf_reader.start_background_poll(poll_hz=10.0)

        # Voz / mic_proxy
        self.voice = TurboPiVoice(voice_type='robotic')
        self.voice.speak("Inicializando....", blocking=False)

        self.raspi = RaspiVoiceSystem(self.xvf_reader, self.voice)
        self.raspi.start()

        # Processador local
        if EVOLUTIVE_SYSTEM_AVAILABLE:
            self.local_processor = LocalCommandProcessor(memory=self.memory, enable_voice_feedback=False)
        else:
            self.local_processor = LocalCommandProcessor()

        # debug voz
        self.VOICE_DEBUG = False
        self.VOICE_LOG_EVERY_S = 5.0
        self._voice_last_log_ts = 0.0

        # Controle servo por DoA
        self.pan_pwm_target = self.cfg.servos.initial.pan
        self.angtargetXVF = 0.0
        self._xvf_debug_last = None

        # mediapipe
        self.mp_drawing = mp.solutions.drawing_utils
        self.mp_drawing_styles = mp.solutions.drawing_styles
        self.mp_hands = mp.solutions.hands

        # detect/track/gesture
        self.detector = FaceDetector()

        self.tracker = EyeTracker()
        self.gesture = Gesture()
        self.gesture.start()
        self.gesture_result = None
        self.status = None
        self.bestbox = None

        # servos
        self.pan = self.cfg.servos.initial.pan
        self.tilt = self.cfg.servos.initial.tilt
        self.panold = self.pan
        self.tiltold = self.tilt
        self.board.pwm_servo_set_position(
            self.cfg.servos.duration,
            [[self.cfg.servos.tiltid, self.tilt],
             [self.cfg.servos.panid, self.pan]]
        )

        # odometria
        self.origin_xy = [0.0, 0.0]
        self.odo_theta_deg = 0.0
        self.odo_theta_rad = 0.0

        self.heading = None
        self.gyro_z_deg_s = 0.0
        self.ax = 0.0
        self.ay = 0.0

        self.odo_x = self.origin_xy[0]
        self.odo_y = self.origin_xy[1]
        self.path_pts_world = []
        self.dist_total = 0.0
        self.sonar_value = None
        self.ground_infrared = None
        self.Vbat = 8.0; self.perbat = None
        
        dist_pre = self.cfg.SLAM2.Control.Dock.dock_pre_dist_m  # 40 cm
        lat_off = self.cfg.SLAM2.Control.Dock.dock_lat_off
        dx = dist_pre * math.cos(self.odo_theta_rad) + lat_off*math.sin(self.odo_theta_rad)
        dy = dist_pre * math.sin(self.odo_theta_rad) + lat_off*-math.cos(self.odo_theta_rad)
        self.at_dock_pose = self.origin_xy[0], self.origin_xy[1], self.odo_theta_rad
        dockback = wrap_pi(self.odo_theta_rad + math.pi)
        self.look_at_dock_pose = ( self.at_dock_pose[0]+dx, self.at_dock_pose[1]+dy,dockback)
        self.dock_enable = False
        self.bumper_rear_center = False
        self.last_apriltag_result = None
        self.last_apriltag_count = 0
        self.bat_status = "charging"
        self.nav_state = None

        # SLAM
        self.kcorrscan = self.cfg.lidar.kcorrscan
        self.joyst_command = False

        # =========================
        # INIT (trecho relevante)
        # =========================


        self._lidar_bad_cnt = 0
        self._lidar_good_cnt = 0
        self.slam2_detector = SLAM2Adapter()
        self.planner = AStarPlanner()

        # --- Mappers ---
        self.mapper = OccupancyGridMapper(tfmap=self.tf)

        # --- Pose estimators ---
        self.pose_est_local = TurboPiPoseEstimator(mapper = self.mapper)

        # pose_est "ativo" começa no local (compat com seu código antigo)
        self.pose_est = self.pose_est_local

        self.light_ctrl = AutoHeadlight(
            on_threshold=0.4,
            off_threshold=0.45,
            alpha=0.5,
            percentile=80,
            roi_scale=0.85,
            debug=False,
        )

        # --- Boot state ---
        self._boot_mode = "LOCAL"            # LOCAL -> GLOBAL
        self._saved_loaded = False
        self._saved_good_cnt = 0
        self._pose_saved_prev = None
        self._Q_SWITCH = 0.75
        self._N_GOOD = 8
        self._saved_try_div = 0

        # --- Navigator (aponta para o ativo) ---
        self.nav = TurboPiPurePursuitNavigator(mapper=self.mapper, pose_est=self.pose_est)
        self.dock_controller = DockChargeV4(
            navigator=self.nav,
            tf=self.tf
            )
        self.yaw_ctrl = YawRateController(self.cfg)

        # --- Bumpers / Recovery ---
        try:
            self.bumpers = MCP23017Bumpers(i2c_addr=0x20)
        except Exception:
            self.bumpers = None
        self.bump_recovery = BumpRecovery()
        self.sonar_avoid = SonarAvoidanceFSM( ctrl_getter=lambda key, default: getattr(self.cfg.SLAM2.Sonar, key, default))
        self.bump_recovery = BumpRecovery()
        # --- Planner health ---
        self._planner_ok = False
        self._planner_fail_streak = 0

        # --- Load saved map (read-only no boot) ---
        loaded = self.mapper.load_map("/home/pi/RaspBot_V1.1/maps", name="office")
        self._saved_loaded = False

        if not self._saved_loaded:
            # mapa novo: aplica yaw_offset no LOCAL (não no saved)
            theta_imu0 = float(self.odo_theta_rad) if getattr(self, "odo_theta_rad", None) is not None else 0.0
            if hasattr(self.mapper, "set_map_yaw_offset"):
                self.mapper.set_map_yaw_offset(theta_imu0)
                print(f"[MAP] new LOCAL map: set yaw_offset={self.mapper.map_yaw_offset_rad:+.3f} rad")
            else:
                print("[MAP] new LOCAL map: (no set_map_yaw_offset method)")
        else:
            print("[BOOT] saved_loaded=True (office)")

        self._switch_to_saved_global = _switch_to_saved_global


        self.explorer = FrontierExplorer(
            planner=self.planner,
            cfg=ExploreConfig(
                min_frontier_size=8,
                max_frontier_targets=10,
                goal_reached_dist_m=0.25,
                target_timeout_s=10.0,
                retry_same_target_max=2,
            )
        )
        self.dynamic_tracker = DynamicObjectTracker({
            "max_match_dist_m": 0.45,
            "object_timeout_s": 0.35,
            "min_speed_mps": 0.05,

            "sonar_only_enabled": True,
            "sonar_min_m": 0.1,
            "sonar_max_m": 2.0,
            "sonar_dyn_rate_mps": 0.05,
            "sonar_dyn_confirm": 10,
            "sonar_dyn_debug": False,

            "pan_center_pwm": 1600,
            "pan_min_pwm": 900,
            "pan_max_pwm": 2300,
            "pan_max_deg": 60.0,

            "tilt_center_pwm": 1500,
            "tilt_min_pwm": 800,
            "tilt_max_pwm": 2200,
            "tilt_up_max_deg": 60.0,
            "tilt_down_max_deg": 60.0,
        })

        self.dynamic_map_layer = []     
        self.shared_state = {
            "pose": None,
            "odo_x": 0.0,
            "odo_y": 0.0,
            "odo_theta_rad": 0.0,
            "odo_theta_deg": 0.0,
            "lidarscan": None,
            "sonar_cm": None,
            "sonar_m": None,
            "stationary": False,
            "lidar_quality": 0.0,
            "lidar_ok": True,
            "reject_reason": "",
            "vx_body": 0.0,
            "ax": 0.0,
            "ay": 0.0,
            "gyro_z_dps": 0.0,
            "ground_infrared": [True, True, True, True],
            "timestamp": 0.0,
        }

        self.occ_prob = None
        self._occ_prob_ts = 0.0

        self._costmap_cached = None
        self._cell_cost_cached = None
        self._blocked_cached = None
        self._dist_cells_cached = None
        self._costmap_t = 0.0

        self._loop_msg = {}
        self._loop_dbg = {}

        self.path_planned = None
        self.goal_cell = None
        self.cmd_go_goal = False
        self.write_status = None
        self.command_move = False
        self.bump_state = None
        self.dynamic_map_layer = None
        # timers
        self._thread_check1 = time.time()
        self._thread_check2 = time.perf_counter()
        self._thread_check3 = time.perf_counter()
        self._thread_check4 = time.perf_counter()
        self._thread_check5 = time.perf_counter()
        self.last_led_cmd = time.time()

        # flags do PC
        self.enable_scan = False
        self.enable_move = False
        self.enable_explore = False
        self.enable_dockreturn = False
        self.enable_beep = False
        self.enable_mic = True
        self.led_color_seted = None
        self.set_led_color("off")
        self.path_launch = False

        self._last_occ_pub = 0.0

        self.ctrl = Controldelay(hold_time=0.5)
        self.ctrldet = Controldelay(hold_time=2.0)
        self.ctrl_backcam = Controldelay(hold_time=2.0)

        # mapping
        self._scan_latest = None          # np.ndarray
        self._theta_map_latest = None     # float (rad)
        self._pose_pred_latest = None     # (x,y,th) rad
        self._pose_fused_latest = None    # (x,y,th) rad

        # detecção de penhasco
        self.cliffdetect = CliffDetector()
        self.mapper_manager = MapperUpdateManager(
            mapper=self.mapper,
            pose_est=self.pose_est,
            state_provider=self._get_mapper_state_snapshot,
            cliff_provider=lambda: bool(self.cliffdetect._hazard),
        )      
        # self.mapper_manager.set_freeze_map(
            # True,
            # "localization_test"
        # )
        # threads
        self.cam_thread = threading.Thread(target=self._cam_loop, daemon=True)
        self.infer_thread = threading.Thread(target=self._infer_loop, daemon=True)
        self.super_thread = threading.Thread(target=self._super_loop, daemon=True)
        self.i2cledcmd_thread = threading.Thread(target=self._i2c_ledcmd_loop, daemon=True)
        self.pos_thread = threading.Thread(
            target=self._pos_loop,
            name="PosLoop",
            daemon=True,
        )

        self.mapper_thread = threading.Thread(
            target=self._mapper_loop,
            name="MapperLoop",
            daemon=True,
        )

        self.nav_thread = threading.Thread(
            target=self._nav_loop,
            name="NavLoop",
            daemon=True,
        )


        self.shutdown_requested = False
        self.gate = GateCrosser(self.tf, GateCrossConfig(
            gate_thr_cells=4,
            enter_dist_m=0.55,
            cross_step_m=0.30,
            hold_time_s=1.2,
        ))
        self.dynobs = DynamicObstacleLayer(self.tf)
        # E no mapper (ideal):
        self.mapper.dynobs = self.dynobs
    # ----------------------------
    # Start / Stop
    # ----------------------------
    def start(self):
        self.cam_thread.start()
        self.infer_thread.start()
        self.super_thread.start()
        self.nav_thread.start()
        self.pos_thread.start()
        self.mapper_thread.start()
        self.i2cledcmd_thread.start()
        self.mapper_manager.start()
    
    def close(self):
        self.stop_flag.set()

        try:
            if EVOLUTIVE_SYSTEM_AVAILABLE:
                self.memory.save()
                print(self.memory.get_stats_summary())
        except Exception:
            pass

        try:
            if hasattr(self, "raspi") and self.raspi:
                self.raspi.stop()
        except Exception:
            pass
        # try:
            # if hasattr(self, "mapper") and self.mapper:
                # self.mapper.save_map("/home/pi/RaspBot_V1.1/maps", name="office")

        # except Exception:
             # pass
        try:
            self.mapper_manager.stop()
        except Exception:
            pass

        try:
            self.imu.stop()
        except Exception:
            pass

        try:
            if hasattr(self, "hw"):
                self.hw.shutdown()
        except Exception:
            pass

        try:
            self._close_cameras()
        except Exception:
            pass

        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
    # ----------------------------
    # Helper
    # ----------------------------
    def _wrap180(self, a: float) -> float:
        return (float(a) + 180.0) % 360.0 - 180.0

    def _ang_dist_deg(self, a: float, b: float) -> float:
        return abs(self._wrap180(a - b))

    def _bin_angle(self, a_deg: float, bin_deg: float) -> float:
        # retorna o "centro" do bin (ex: 15° -> ... -30,-15,0,+15,+30 ...)
        return round(float(a_deg) / float(bin_deg)) * float(bin_deg)
        
    def _set_loop_msg(self, key: str, msg: str):
        try:
            with self.state_lock:
                self._loop_msg[key] = msg
        except Exception:
            pass


    def _set_loop_dbg(self, key: str, value):
        try:
            with self.state_lock:
                self._loop_dbg[key] = value
        except Exception:
            pass
    # ----------------------------
    # Battery functions
    # ----------------------------

    def soc_2s_calibrated(self,v_pack_measured: float, motors_on: bool) -> int:
        """
        SOC 0..100% para pack 2S usando:
          - curva OCV 2S
          - correção de sag dependente do nível da bateria (calibrado pelos seus 2 pontos)

        Como usamos v_ocv_ref se ele é desconhecido?
          - iteramos 2 vezes: começa assumindo v_ocv_ref ~= v_measured + sag_base_hi
          - atualiza sag usando v_ocv_est e recalcula
        """
        def estimate_sag(v_ocv_ref: float, motors_on: bool) -> tuple[float, float]:
            """
            Retorna (sag_base, sag_extra) estimados para uma dada tensão OCV de referência.

            Calibração (seus dados):
              Ponto alto:  V_ocv=8.40 -> base=0.30, extra=0.17
              Ponto baixo: V_ocv=7.81 -> base=0.43, extra=0.22

            Observação: usamos v_ocv_ref como "proxy" do SOC/estado, pois sag cresce com SOC baixo.
            """
            def _lerp(a: float, b: float, t: float) -> float:
                return a + (b - a) * t
                
            def _clamp(x: float, lo: float, hi: float) -> float:
                return lo if x < lo else hi if x > hi else x

            v_hi = self.cfg.battery.sag_calibration.v_hi
            v_lo = self.cfg.battery.sag_calibration.v_lo
            base_hi = self.cfg.battery.sag_calibration.base_hi
            base_lo = self.cfg.battery.sag_calibration.base_lo
            extra_hi = self.cfg.battery.sag_calibration.extra_hi
            extra_lo = self.cfg.battery.sag_calibration.extra_lo


            # t=0 no alto (8.40), t=1 no baixo (7.81)
            t = (v_hi - v_ocv_ref) / (v_hi - v_lo)
            t = _clamp(t, 0.0, 1.0)

            sag_base = _lerp(base_hi, base_lo, t)
            sag_extra = _lerp(extra_hi, extra_lo, t)

            return sag_base, (sag_extra if motors_on else 0.0)
        # ---- Helper logs
        def _interp_soc(v: float, pts: list[tuple[float, int]]) -> int:
            v = float(v)
            if v <= pts[0][0]:
                return 0
            if v >= pts[-1][0]:
                return 100
            for (v0, p0), (v1, p1) in zip(pts, pts[1:]):
                if v0 <= v <= v1:
                    t = (v - v0) / (v1 - v0)
                    return int(round(p0 + t * (p1 - p0)))
            return 0
        v_meas = float(v_pack_measured)

        # chute inicial: usa sag de bateria cheia (melhor do que nada)
        v_ocv_est = v_meas + (0.30 + (0.17 if motors_on else 0.0))
        iterations = self.cfg.battery.sag_calibration.iterations
        # 2 iterações já convergem (é praticamente linear)
        for _ in range(iterations):
            sag_base, sag_extra = estimate_sag(v_ocv_est, motors_on)
            v_ocv_est = v_meas + sag_base + sag_extra
        
        ocv = self.cfg.battery.soc_ocv.ocv_2s
        soc = self.cfg.battery.soc_ocv.soc_2s

        # segurança básica
        if len(ocv) != len(soc):
            raise ValueError("ocv_2s e soc_2s precisam ter o mesmo tamanho")

        pts_ocv_2s = list(zip(ocv, soc))
        return _interp_soc(v_ocv_est, pts_ocv_2s)

    def update_battery_and_led(self) -> None:
        """
        Atualiza Vbat/Ibat/status e aplica lógica de LED + captura de dock quando começa a carregar.

        Regras (equivalentes às suas, mas otimizadas):
          - charging    -> piscando
          - full        -> verde
          - discharging -> off se perbat > 10, senão vermelho
          - no battery  -> azul
        Só envia comando de LED quando houver mudança.
        """
  

        prev_led = (getattr(self, "led_color_seted", None) or "off").strip().lower()

        # 2) Decide LED desejado
        status = self.bat_status.strip().lower()
        desired_led = None

        if status == "charging":
            desired_led = "piscando"

        elif status == "full":
            desired_led = "verde"
        elif self.enable_dockreturn:
            desired_led = "branco"
        elif status == "discharging":
            if self.led_color_seted == "piscando" or self.led_color_seted == "verde" or self.led_color_seted == "azul":
                self.led_color_seted = "off"
            desired_led = self.led_color_seted  if float(getattr(self, "perbat", 0.0)) > 10.0 else "vermelho"

        elif status == "no battery":
            desired_led = "azul"

        else:
            # status desconhecido -> não mexe no LED
            return
        now = time.time()
        # 3) Aplica somente se mudou
        if (desired_led != prev_led and now - self.last_led_cmd > 3 ) or  now - self.last_led_cmd > self.cfg.camera.led_update :
            self.last_led_cmd = now
            self.set_led_color(desired_led)
            # 4) Side-effect: salvar dock apenas quando entrou em charging (mudou para piscando)
            if status == "charging" or desired_led == "full":
                # salva pose do dock

                self.at_dock_pose = (self.odo_x, self.odo_y,self.odo_theta_rad)
                
                dist_pre = self.cfg.SLAM2.Control.Dock.dock_pre_dist_m 
                lat_off = self.cfg.SLAM2.Control.Dock.dock_lat_off
                dx = dist_pre * math.cos(self.odo_theta_rad) + lat_off*math.sin(self.odo_theta_rad)
                dy = dist_pre * math.sin(self.odo_theta_rad) + lat_off*-math.cos(self.odo_theta_rad)
               
                self.look_at_dock_pose = ( self.at_dock_pose[0]+dx, self.at_dock_pose[1]+dy,wrap_pi(self.at_dock_pose[2] + math.pi))

    def _vlog(self, msg: str, force: bool = False):
        if not getattr(self, "VOICE_DEBUG", False) and not force:
            return
        now = time.time()
        last = getattr(self, "_voice_last_log_ts", 0.0)
        if (now - last) < getattr(self, "VOICE_LOG_EVERY_S", 5.0) and not force:
            return
        self._voice_last_log_ts = now
        print(msg)

    def _vlog_once(self, msg: str):
        print(msg)

    # --------------------------------------------------
    # Abre câmera 
    # --------------------------------------------------
    # def open_camera_usb(self, prefer_paths=("/dev/video0", "/dev/video1"),
                        # sizes=(640, 480), fps=30):
        # for path in prefer_paths:
            # if not os.path.exists(path):
                # continue
            # for backend in (cv2.CAP_V4L2, cv2.CAP_ANY):
                # cap = cv2.VideoCapture(path, backend)
                # if not cap.isOpened():
                    # cap.release()
                    # continue

                # w, h = sizes
                # cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                # cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                # cap.set(cv2.CAP_PROP_FPS, fps)

                # time.sleep(0.2)

                # ok, frame = cap.read()
                # if ok and frame is not None:
                    # print(f"✅ Camera aberta em {path} backend={backend} {w}x{h}@{fps}")
                    # return cap

                # cap.release()

        # for idx in (0, 1, 2, -1):
            # for backend in (cv2.CAP_V4L2, cv2.CAP_ANY):
                # cap = cv2.VideoCapture(idx, backend)
                # if not cap.isOpened():
                    # cap.release()
                    # continue
                # time.sleep(0.2)
                # ok, frame = cap.read()
                # if ok and frame is not None:
                    # print(f"✅ Camera aberta idx={idx} backend={backend}")
                    # return cap
                # cap.release()

        # raise RuntimeError("❌ Não consegui abrir câmera USB")

    def open_camera_usb(self, device="/dev/video0"):
        pipeline = (
            f"v4l2src device={device} io-mode=2 ! "
            "video/x-raw,format=YUY2,width=640,height=480,framerate=30/1 ! "
            "queue max-size-buffers=1 leaky=downstream ! "
            "videoconvert n-threads=2 ! "
            "video/x-raw,format=BGR ! "
            "appsink max-buffers=1 drop=true sync=false"
        )

        cap = cv2.VideoCapture(
            pipeline,
            cv2.CAP_GSTREAMER
        )

        if not cap.isOpened():
            raise RuntimeError(
                f"Não foi possível abrir {device} pelo GStreamer"
            )

        print(
            f"✅ Câmera aberta pelo GStreamer: "
            f"{device} 640x480 ~22,7 FPS"
        )

        return cap
    
    def _init_back_camera(self, width=640, height=480):
        self.picam_back = None
        self.back_frame = None

        last_err = None

        try:
            cams = Picamera2.global_camera_info()
            print(f"🔎 Câmeras libcamera detectadas: {cams}")
        except Exception as e:
            raise RuntimeError(f"❌ Falha ao listar câmeras CSI/libcamera: {e}")

        if not cams:
            raise RuntimeError("❌ Nenhuma câmera libcamera detectada")

        # procura explicitamente a ov5647
        back_idx = None
        for i, cam in enumerate(cams):
            model = str(cam.get("Model", "")).lower()
            if "ov5647" in model:
                back_idx = i
                break

        if back_idx is None:
            raise RuntimeError(f"❌ Câmera traseira ov5647 não encontrada. Detectadas: {cams}")

        print(f"🔎 Tentando câmera CSI idx={back_idx} (ov5647)")

        try:
            self.picam_back = Picamera2(back_idx)
            config = self.picam_back.create_preview_configuration(
                main={"size": (int(width), int(height)), "format": "RGB888"},
                buffer_count=4
            )
            self.picam_back.configure(config)
            self.picam_back.start()
            time.sleep(0.4)

            frame_b = self.picam_back.capture_array()
            if frame_b is None:
                raise RuntimeError("capture_array retornou None")

            frame_b = cv2.cvtColor(frame_b, cv2.COLOR_RGB2BGR)
            self.back_frame = frame_b
            print(f"✅ Câmera CSI aberta idx={back_idx} shape={frame_b.shape}")
            return self.back_frame

        except Exception as e:
            last_err = e
            try:
                if self.picam_back is not None:
                    self.picam_back.stop()
                    self.picam_back.close()
            except Exception:
                pass
            self.picam_back = None
            raise RuntimeError(f"❌ Não consegui abrir câmera CSI idx={back_idx}: {last_err}")

    def _restart_back_camera(self, width=800, height=640, retries=3, delay_s=0.5):
        """
        Reinicia a câmera traseira (Picamera2) em caso de travamento.

        - Fecha completamente a instância atual
        - Reabre usando o mesmo índice (ov5647)
        - Testa captura
        """

        print("🔄 Reiniciando câmera traseira...")

        # 1) tenta parar e liberar completamente
        try:
            if getattr(self, "picam_back", None) is not None:
                try:
                    self.picam_back.stop()
                except Exception:
                    pass
                try:
                    self.picam_back.close()
                except Exception:
                    pass
        except Exception:
            pass

        self.picam_back = None
        self.back_frame = None

        # 2) redetecta câmeras
        try:
            cams = Picamera2.global_camera_info()
        except Exception as e:
            raise RuntimeError(f"❌ Falha ao listar câmeras no restart: {e}")

        if not cams:
            raise RuntimeError("❌ Nenhuma câmera detectada no restart")

        # 3) acha novamente a ov5647
        back_idx = None
        for i, cam in enumerate(cams):
            model = str(cam.get("Model", "")).lower()
            if "ov5647" in model:
                back_idx = i
                break

        if back_idx is None:
            raise RuntimeError(f"❌ ov5647 não encontrada no restart. Detectadas: {cams}")

        # 4) tenta reabrir com retries
        last_err = None
        for attempt in range(retries):
            try:
                print(f"🔁 Tentativa {attempt+1}/{retries} de reabrir câmera idx={back_idx}")

                self.picam_back = Picamera2(back_idx)

                config = self.picam_back.create_preview_configuration(
                    main={"size": (int(width), int(height)), "format": "RGB888"},
                    buffer_count=4
                )

                self.picam_back.configure(config)
                self.picam_back.start()

                time.sleep(delay_s)

                frame = self.picam_back.capture_array()
                if frame is None:
                    raise RuntimeError("capture_array retornou None após restart")

                frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                self.back_frame = frame

                print(f"✅ Câmera reiniciada com sucesso idx={back_idx} shape={frame.shape}")
                return frame

            except Exception as e:
                last_err = e
                print(f"⚠️ Falha ao reiniciar câmera (tentativa {attempt+1}): {e}")

                try:
                    if self.picam_back is not None:
                        self.picam_back.stop()
                        self.picam_back.close()
                except Exception:
                    pass

                self.picam_back = None
                time.sleep(delay_s)

        raise RuntimeError(f"❌ Falha ao reiniciar câmera após {retries} tentativas: {last_err}")
  
    def _close_cameras(self):
        try:
            if self.cap is not None:
                self.cap.release()
                self.cap = None
                print("✅ USB camera encerrada")
        except Exception as e:
            print(f"Erro fechando USB cam: {e}")

        try:
            if self.picam_back is not None:
                self.picam_back.close()
                self.picam_back = None
                print("✅ Back CSI camera encerrada")
        except Exception as e:
            print(f"Erro fechando back cam: {e}")
    
    def _drawn_detection(self, frame_bgr):
        frame = frame_bgr.copy()
        cv2.putText(frame, f"Servos: pan={self.pan}, tilt={self.tilt}", (10, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, self.cfg.app.colortext1, 2)
        cv2.putText(frame, f"Mode Action: {self.status}", (10, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, self.cfg.app.colortext2, 2)
        cv2.putText(frame, f"Nav Mode: {self.nav_state}", (10, 80),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, self.cfg.app.colortext3, 2)
        det_candidate = self.det_candidate
        if det_candidate:
            for cand in det_candidate:

                j, (cx, cy), (x1, y1, x2, y2), area, label, conf = cand

                cv2.putText(frame, f"{label} {conf:.2f}",
                            (int(max(0, x1 + (x2 - x1) / 2)), max(0, y1 + 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            self.cfg.detect.color.rect_detected, 1, cv2.LINE_AA)
                cv2.rectangle(frame, (x1, y1), (x2, y2),
                              self.cfg.detect.color.rect_detected, 1)

        if self.gesture_result and getattr(self.gesture_result, "multi_hand_landmarks", None):
            h, w = frame.shape[:2]
            i = 1
            for hand_landmarks in self.gesture_result.multi_hand_landmarks:
                self.mp_drawing.draw_landmarks(
                    frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS,
                    self.mp_drawing_styles.get_default_hand_landmarks_style(),
                    self.mp_drawing_styles.get_default_hand_connections_style(),
                )
                hand_local = [(lm.x * w, lm.y * h) for lm in hand_landmarks.landmark]
                if hand_local:
                    angles = self.gesture.hand_angle(hand_local)
                    g = self.gesture.classify_gesture(angles)
                    cv2.putText(frame, str(g), (w - 50 * i, 50), 0, 1, (255, 100, 0), 3)
                    i += 1

        if self.detected:
            for person in self.detected:
                nome = person.get("name", "?")
                cx = int(person["cx"]); cy = int(person["cy"])
                left, top, right, bottom = person["bbox"]
                cv2.putText(frame, nome, (cx, max(0, bottom + 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            self.cfg.detect.color.Face_recog, 2, cv2.LINE_AA)
        return frame

    # -------------------------
    # apply_command (editado
    # -------------------------
    def apply_command(self, cmd: dict):
        if not isinstance(cmd, dict):
            print(f"[apply_command] cmd inválido: {type(cmd)}")
            return

        t = cmd.get("type")
        p = cmd.get("payload") or {}

        # ===== helpers locais =====
        def _clamp(v, lo, hi):
            return lo if v < lo else hi if v > hi else v

        def _set_pan_tilt(pan=None, tilt=None):
            with self.state_lock:
                if pan is not None:
                    self.pan = int(_clamp(int(pan), self.cfg.servos.pan[0], self.cfg.servos.pan[1]))
                if tilt is not None:
                    self.tilt = int(_clamp(int(tilt), self.cfg.servos.tilt[0], self.cfg.servos.tilt[1]))

        def _center_head():
            _set_pan_tilt(self.cfg.servos.initial.pan, self.cfg.servos.initial.tilt)

        # gestos simples (thread para não travar loop)
        def _run_gesture(name: str, times: int = 2):
            try:
                times = int(times) if times is not None else 2
                times = max(1, min(times, 5))

                pan_c = int(self.cfg.servos.initial.pan)
                tilt_c = int(self.cfg.servos.initial.tilt)

                # amplitudes seguras
                pan_amp = 140
                tilt_amp = 120

                # garante dentro dos limites
                pan_l = _clamp(pan_c - pan_amp, self.cfg.servos.pan[0], self.cfg.servos.pan[1])
                pan_r = _clamp(pan_c + pan_amp, self.cfg.servos.pan[0], self.cfg.servos.pan[1])
                tilt_u = _clamp(tilt_c - tilt_amp, self.cfg.servos.tilt[0], self.cfg.servos.tilt[1])
                tilt_d = _clamp(tilt_c + tilt_amp, self.cfg.servos.tilt[0], self.cfg.servos.tilt[1])

                step_delay = 0.18  # “velocidade” do gesto

                if name == "nod_yes":
                    # mexe tilt (cima/baixo)
                    for _ in range(times):
                        _set_pan_tilt(pan_c, tilt_u); time.sleep(step_delay)
                        _set_pan_tilt(pan_c, tilt_d); time.sleep(step_delay)
                    _set_pan_tilt(pan_c, tilt_c)

                elif name == "shake_no":
                    # mexe pan (esq/dir)
                    for _ in range(times):
                        _set_pan_tilt(pan_l, tilt_c); time.sleep(step_delay)
                        _set_pan_tilt(pan_r, tilt_c); time.sleep(step_delay)
                    _set_pan_tilt(pan_c, tilt_c)

                else:
                    print(f"[servo.gesture] gesto desconhecido: {name!r}")
            except Exception as e:
                print("[servo.gesture ERR]", e)

        # =========================
        # comandos
        # =========================
        if t == "shutdown":
            print("🛑 Shutdown solicitado pelo PC")
            self.shutdown_requested = True
            self.stop_flag.set()
            self.car_speed_cmd_x = 0
            self.car_speed_cmd_y = 0
            self.car_ang_ratio_cmd = 0

        elif t == "joy_move":
            v_cmps = float(p.get("v_cmps", 0.0))
            w_rps  = float(p.get("w_rps", 0.0))
            max_speed_cmps = self.cfg.car.max_speed_cmps
            max_radratio_rps = self.cfg.car.max_radratio_rps
            if self.cfg.car.move_joystick == "y" or self.cfg.car.move_joystick == "Y":
                xaxis = -w_rps*50
                car_speed_cmd_y = max(-max_speed_cmps, min(xaxis, max_speed_cmps))
                car_ang_ratio_cmd =  max(-max_radratio_rps, min(0, max_radratio_rps))
            else:
                xaxis = w_rps
                car_speed_cmd_y = speed_cmps = max(-max_speed_cmps, min(0, max_speed_cmps))
                car_ang_ratio_cmd =  max(-max_radratio_rps, min(w_rps, max_radratio_rps))

            car_speed_cmd_x =  max(-max_speed_cmps, min(v_cmps, max_speed_cmps))

            self.car_speed_cmd_x = car_speed_cmd_x
            self.car_speed_cmd_y = car_speed_cmd_y
            self.car_ang_ratio_cmd = car_ang_ratio_cmd
            #print("Joy",car_speed_cmd_x,car_speed_cmd_y,car_ang_ratio_cmd)
            self.joyst_command = True

        elif t == "joy_pan_tilt":
            x = float(p.get("x", 0.0))
            y = float(p.get("y", 0.0))

            pos_rightleft = int((x + 1) * self.cfg.servos.initial.pan)
            pos_updown    = int((y + 1) * self.cfg.servos.initial.tilt)

            _set_pan_tilt(pos_rightleft, pos_updown)
            self.joyst_command = True


        elif t == "path_launch":
            self.target_dist_m = p.get("dist_m", 0.0)
            self.target_yaw_deg = p.get("yaw_deg", 0.0)
            self.path_launch = True

        elif t == "toggle_move":
            flag = p.get("flag", False)
            self.enable_move = flag

        elif t == "toggle_explore":
            flag = p.get("flag", False)
            self.enable_explore = flag
        elif t == "toggle_scan":
            flag = p.get("flag", False)
            self.enable_scan = flag
        elif t == "toggle_dock":
            flag = p.get("flag", False)
            self.enable_dockreturn = True
            self.goal_cell = self.tf.meters_to_cell(self.look_at_dock_pose[0], self.look_at_dock_pose[1]) 
        elif t == "toggle_voice":
            flag = p.get("flag", False)
            self.enable_mic = flag
        elif t == "enable_beep":
            flag = p.get("flag", False)
            self.enable_beep = flag

        elif t == "set_goal":
            gx = float(p.get("x_m", 0.0))
            gy = float(p.get("y_m", 0.0))
            goal_cell = self.tf.meters_to_cell(gx, gy)
            if self.occ_prob[goal_cell[0], goal_cell[1]] < 0.5 and self.occ_prob[goal_cell[0], goal_cell[1]] >=0:
                self.goal_cell =goal_cell
            else:
                self.goal_cell = None

        elif t == "led":
            color = p.get("color", "Branco")
            try:
                self.set_led_color(color)
            except Exception as e:
                print("[led] erro ao setar cor:", e)

        # ✅ NOVO: status.query
        elif t == "status.query":
            action = str(p.get("action"))
            try:
                if action in ("battery", "bateria"):
                    if self.perbat is None:
                        self.voice.speak("Bateria indisponível.", blocking=False)
                    else:
                        self.voice.speak(f"A carga da bateria está em {int(self.perbat)} por cento.", blocking=False)
                elif action in ("status", "estado"):
                    self.voice.speak(f"Status atual: {self.status}.", blocking=False)
                else:
                    print(f"[status.query] what desconhecido: {what!r}")
            except Exception as e:
                print("[status.query ERR]", e)

        elif t == "reload_config":
            try:
                calconfig.reload()
                self.cfg = calconfig.load_config()
                print("✅ cfg recarregado via PC")
            except Exception as e:
                print("[reload_config ERR]", e)

        elif t == "sound":
            pattern = p.get("pattern", "beep")
            try:
                if self.enable_beep:
                    if pattern == "beep":
                        self.board.set_buzzer(2000, 0.1, 0.0, 1)
                    elif pattern == "ok":
                        self.board.set_buzzer(2500, 0.08, 0.0, 1)
                        time.sleep(0.12)
                        self.board.set_buzzer(3000, 0.08, 0.0, 1)
                    elif pattern == "erro":
                        self.board.set_buzzer(800, 0.2, 0.0, 1)
                    else:
                        self.board.set_buzzer(2000, 0.1, 0.0, 1)
            except Exception as e:
                print("[sound] erro ao acionar buzzer:", e)

        # =========================
        # ✅ NOVO: SERVO CONTROL (cmd_v2)
        # =========================
        elif t == "servo.center":
            _center_head()

        elif t == "servo.pan":
            # aceita: {"delta": +120} ou {"to":"center"} ou {"pwm": 1500}
            to = p.get("to", None)
            if isinstance(to, str) and to.lower() == "center":
                _set_pan_tilt(pan=self.cfg.servos.initial.pan)
            elif "pwm" in p:
                _set_pan_tilt(pan=int(p.get("pwm")))
            else:
                delta = int(float(p.get("delta", 0) or 0))
                _set_pan_tilt(pan=int(self.pan) + delta)

        elif t == "servo.tilt":
            # aceita: {"delta": +120} ou {"to":"center"} ou {"pwm": 1500}
            to = p.get("to", None)
            if isinstance(to, str) and to.lower() == "center":
                _set_pan_tilt(tilt=self.cfg.servos.initial.tilt)
            elif "pwm" in p:
                _set_pan_tilt(tilt=int(p.get("pwm")))
            else:
                delta = int(float(p.get("delta", 0) or 0))
                _set_pan_tilt(tilt=int(self.tilt) + delta)

        elif t == "servo.gesture":
            # {"name":"nod_yes","times":2} ou {"name":"shake_no","times":2}
            name = str(p.get("name", "") or "").strip()
            times = p.get("times", 2)
            if not name:
                print("[servo.gesture] payload sem 'name'")
            else:
                threading.Thread(target=_run_gesture, args=(name, times), daemon=True).start()

        elif t == "voice_agent":
            # cmd chegou já como voice_agent -> manda para o handler
            self.handle_voice_agent(p)

        else:
            if t is not None:
                print(f"[apply_command] tipo desconhecido: {t!r}")

    # -------------------------
    # handle_voice_agent (consolidado + commands_v2)
    # -------------------------
    def handle_voice_agent(self, payload: dict):
        """
        Handler robusto para mensagens 'voice_agent' (PC ou mic_proxy).

        Suporta:
          Commands_v2: [{"type":"led","payload":...}, {"type":"set_goal","payload":...}]
        """
        if not isinstance(payload, dict):
            self._vlog_once(f"[VOICE] ⚠️ payload inválido: {type(payload)}")
            return

        transcribed_text = (payload.get("transcribed_text") or "").strip()
        response_text    = (payload.get("response_text") or "").strip()
        actions = payload.get("actions") or []
        if isinstance(actions, str):
            actions = [actions]
        elif not isinstance(actions, list):
            actions = []

        # NOVO
        commands_v2 = payload.get("commands_v2") or payload.get("commandsV2") or []
        if isinstance(commands_v2, dict):
            commands_v2 = [commands_v2]
        elif not isinstance(commands_v2, list):
            commands_v2 = []

        llm_used = bool(payload.get("llm_was_called", False))
        response_time = float(payload.get("response_time_ms", 0) or 0)

        doa = payload.get("doa_centered_deg")
        energy = payload.get("max_energy")

        self._vlog(
            f"[VOICE] rx text='{transcribed_text[:80]}' resp_len={len(response_text)} "
            f"actions={len(actions)}  commands_v2={len(commands_v2)} llm={llm_used} "
            f"t={response_time:.0f}ms doa={doa} energy={energy}"
        )

        # fala resposta
        if response_text and hasattr(self, "voice"):
            try:
                self.voice.speak(response_text, blocking=False)
            except Exception as e:
                self._vlog_once(f"[VOICE] ❌ voice.speak falhou: {e}")

        try:
            self._async_sound_pattern("listening")
        except Exception:
            pass

        success = True

        # 1) Preferir o novo padrão: commands_v2
        if commands_v2:
            for c in commands_v2:
                #print("comandou",c.get("type"))

                try:
                    if isinstance(c, dict) and c.get("type"):
                        self.apply_command({"type": c["type"], "payload": (c.get("payload") or {})})
                    else:
                        success = False
                        self._vlog_once(f"[VOICE] ⚠️ commands_v2 item inválido: {c!r}")
                except Exception as e:
                    success = False
                    self._vlog_once(f"[VOICE] ❌ erro commands_v2='{c}': {e}")

        else:
            # fallback local (mantém sua lógica original)
            try:
                if EVOLUTIVE_SYSTEM_AVAILABLE and transcribed_text:
                    processed, local_result = self.local_processor.process(transcribed_text)
                    if processed and isinstance(local_result, dict):
                        resp = (local_result.get("response_text") or "").strip()

                        if resp and hasattr(self, "voice"):
                            try:
                                self.voice.speak(resp, blocking=False)
                            except Exception:
                                pass
                        return
            except Exception as e:
                self._vlog_once(f"[VOICE] ❌ erro local_processor: {e}")

        # memória (se existir)
        try:                

            if EVOLUTIVE_SYSTEM_AVAILABLE:

                commands_legacy = payload.get("commands") or []
                cmds_for_mem = commands_v2 if commands_v2 else (actions if actions else commands_legacy)

                self.memory.add_interaction(
                    user_text=transcribed_text,
                    bot_response=response_text,
                    commands=cmds_for_mem,
                    success=success,
                    response_time_ms=response_time,
                    doa=doa,
                    energy=energy
                )

        except Exception:
            pass

    # --------------------------------------------------
    # Hardware Control 
    # --------------------------------------------------
    def set_servos(self):
        command = (self.tiltold != self.tilt) or (self.panold != self.pan)
        self.board.pwm_servo_set_position(
            self.cfg.servos.duration,
            [[self.cfg.servos.tiltid, self.tilt],
             [self.cfg.servos.panid, self.pan]],
        )
        self.tiltold = self.tilt
        self.panold = self.pan
        return command

    def _async_sound_pattern(self, pattern: str):
        if not hasattr(self, "hw"):
            return

        def worker():
            try:
                if self.enable_beep:
                    if pattern == "face":
                        self.hw.play_melody([(880, 0.05), (988, 0.07)])
                    elif pattern == "gesture":
                        self.hw.play_melody([(660, 0.05), (440, 0.05), (660, 0.05)])
                    elif pattern == "listening":
                        self.hw.beep(freq=1200, duration=0.09)
                    elif pattern == "scan":
                        self.hw.beep(freq=600, duration=0.05)
            except Exception as e:
                print("[async_sound_pattern ERR]", e)

        threading.Thread(target=worker, daemon=True).start()

    def _audio_feedback_status(self):
        status = self.status
        now = time.time()

        if not hasattr(self, "_last_status_for_beep"):
            self._last_status_for_beep = None
        if not hasattr(self, "_last_beep_time"):
            self._last_beep_time = 0.0

        if status == self._last_status_for_beep:
            return
        self._last_status_for_beep = status

        if now - self._last_beep_time < 0.4:
            return

        pattern = None
        if status == "tracking":
            pattern = "face"
        elif status == "Hand Detected":
            pattern = "gesture"
        elif status == "listening":
            pattern = "listening"
        elif status == "scan":
            pattern = "scan"

        if pattern is not None:
            self._last_beep_time = now
            self._async_sound_pattern(pattern)

    def set_led_color(self, color):
        map_color = {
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

        # -----------------------------
        # 1) normaliza entrada
        # -----------------------------
        if isinstance(color, str):
            c = map_color.get(color.strip(), color.strip().lower())
        else:
            c = "off"
        self.led_color_seted = c


        # -----------------------------
        # 2) LED da placa depende da luz ambiente
        #    se ambiente claro -> OFF
        #    se ambiente escuro -> usa cor escolhida
        # -----------------------------
        try:
            ligar_led = False
            if hasattr(self, "light_ctrl") and self.light_ctrl is not None and getattr(self, "frame", None) is not None or self.cfg.camera.led_sonar_on:
                frame = self.frame
                small = cv2.resize(frame, (32, 32), interpolation=cv2.INTER_AREA)
                ligar_led = bool(self.light_ctrl.update(small))
            if ligar_led:
                self.hw.set_led_color(c)
            else:
                self.hw.set_led_color("off")

        except Exception as e:
            print("[set_led_color] hw/light err:", e)

        # -----------------------------
        # 3) LED do XVF independente da luz ambiente
        #    sempre segue o comando do usuário
        # -----------------------------
        try:
            if hasattr(self, "xvf_reader") and self.xvf_reader is not None:
                if c == "off":
                    # modo DOA
                    self.xvf_reader.set_led_effect(4)

                elif c == "arco iris":
                    self.xvf_reader.set_led_effect(2)

                elif c == "piscando":
                    if self.perbat:
                        if self.perbat<30:
                            self.xvf_reader.set_led_effect(1, color="vermelho", brightness=200)
                        elif self.perbat<70:
                            self.xvf_reader.set_led_effect(1, color="amarelo", brightness=200)
                        else:
                            self.xvf_reader.set_led_effect(1, color="verde", brightness=200)
                    else:
                        self.xvf_reader.set_led_effect(1, color="amarelo", brightness=200)

                else:
                    self.xvf_reader.set_led_effect(3, color=c, brightness=200)
                    self._xvf_last_color = c

        except Exception as e:
            print("[set_led_color] xvf err:", e)

    def _update_xvf_target_from_sound(self, now: float):
        """
        Retorna: (speech_detected, target_pwm, target_abs_heading_deg_for_turn)

        Robustez:
          - mantém uma janela dos últimos N DoA válidos
          - decide por maioria: se >=K caem no mesmo bin -> atua
          - mantém "hold" por um tempo para evitar flip-flop
        """
        if self.xvf_reader is None:
            return None, None, None

        xcfg = self.cfg.XVF3800
        scfg = self.cfg.servos

        # -------- parâmetros do filtro (ajuste fino) --------
        N = getattr(xcfg, "doa_vote_window", 5)               # últimos N
        K = getattr(xcfg, "doa_vote_min_hits", 4)            # precisa de K
        BIN_DEG = getattr(xcfg, "doa_vote_bin_deg", 30.0)    # tamanho do bin (graus)
        MAX_AGE_S = getattr(xcfg, "doa_vote_max_age_s", 5.0) # ignora amostras velhas
        HOLD_S = getattr(xcfg, "doa_vote_hold_s", 0.6)       # segura direção vencedora
        CLUSTER_TOL_DEG = getattr(xcfg, "doa_cluster_tol_deg", 25.0)  # valida cluster
        USE_WEIGHT = getattr(xcfg, "doa_vote_use_weight", True)       # peso conf/energy

        # estado interno (cria se não existir)
        if not hasattr(self, "_doa_hist"):
            self._doa_hist = deque(maxlen=int(N))  # itens: (t, doa_deg, conf, energy, thr)
        if not hasattr(self, "_doa_hold_until"):
            self._doa_hold_until = 0.0
        if not hasattr(self, "_doa_hold_bin"):
            self._doa_hold_bin = None

        data = self.xvf_reader.step(
            energy_threshold=xcfg.default_energy_threshold,
            use_auto_threshold=xcfg.use_auto_threshold,
            min_confidence_for_events=xcfg.min_confidence_for_servo,
        )


        flgcomand = self.ctrl.atualiza_saida(self.pwmcommanded, self.motorcommanded)
        if flgcomand:
            return None, self.pan_pwm_target, self.angtargetXVF

        speech_detected = data.get("speech_detected")
        doa = data.get("doa_deg")
        conf = float(data.get("confidence", 0.0) or 0.0)
        energy = float(data.get("energy", 0.0) or 0.0)
        thr = float(data.get("energy_threshold", 1.0) or 1.0)

        # gates básicos (mantém seu comportamento)
        if doa is None:
            return None, self.pan_pwm_target, self.angtargetXVF
        if conf < xcfg.min_confidence_for_servo:
            return None, self.pan_pwm_target, self.angtargetXVF
        if energy < thr * xcfg.min_energy_factor_for_servo:
            return None, self.pan_pwm_target, self.angtargetXVF

        self._xvf_debug_last = data

        # registra amostra válida
        self._doa_hist.append((float(now), float(doa), conf, energy, thr))
        # limpa amostras velhas (tempo)
        while self._doa_hist and (now - self._doa_hist[0][0]) > float(MAX_AGE_S):
            self._doa_hist.popleft()

        # Se ainda está em hold, usa a direção travada (se ainda faz sentido)
        if self._doa_hold_bin is not None and now < float(self._doa_hold_until):
            doa_sel = float(self._doa_hold_bin)
        else:
            # votação por bins
            bins = {}  # bin_center -> (count, weight_sum, last_t, members[])
            for (t, d, c, en, th) in list(self._doa_hist):
                b = self._bin_angle(d, BIN_DEG)

                # peso: confiança * energia_rel (capado)
                if USE_WEIGHT:
                    e_rel = 0.0
                    if th > 1e-6:
                        e_rel = max(0.0, min(2.0, en / th))  # 0..2
                    w = max(0.0, c) * max(0.2, min(2.0, e_rel))
                else:
                    w = 1.0

                if b not in bins:
                    bins[b] = [0, 0.0, t, []]
                bins[b][0] += 1
                bins[b][1] += w
                bins[b][2] = max(bins[b][2], t)
                bins[b][3].append(d)

            if not bins:
                return speech_detected, self.pan_pwm_target, self.angtargetXVF

            # escolhe vencedor: primeiro por count, depois por peso, depois por recência
            # (assim 3/5 vence, e se empatar usa energia/conf e mais recente)
            best_bin = None
            best_key = None
            for b, (cnt, wsum, last_t, members) in bins.items():
                key = (cnt, wsum, last_t)
                if best_key is None or key > best_key:
                    best_key = key
                    best_bin = b

            cnt, wsum, last_t, members = bins[best_bin]

            # exige maioria K
            if cnt < int(K):
                return speech_detected, self.pan_pwm_target, self.angtargetXVF

            # valida cluster: membros do bin não podem estar muito espalhados
            # (evita “ganhar” por ruído)
            # compute mediana simples
            members_sorted = sorted(members)
            med = members_sorted[len(members_sorted)//2]
            # garante que a maioria está perto da mediana
            close = sum(1 for d in members if self._ang_dist_deg(d, med) <= float(CLUSTER_TOL_DEG))
            if close < int(K):
                return speech_detected, self.pan_pwm_target, self.angtargetXVF

            doa_sel = float(best_bin)
            # ativa hold para estabilidade
            self._doa_hold_bin = float(best_bin)
            self._doa_hold_until = float(now) + float(HOLD_S)
        # Agora atua usando doa_sel (direção “robusta”)
        target_pwm = self.xvf_reader.doa_to_servo_pwm(
            doa_deg=doa_sel,
            center_pwm=scfg.initial.pan,
            deg_per_us=xcfg.servo_deg_per_us,
            max_angle_deg=xcfg.servo_max_angle_deg,
            min_pwm=scfg.pan[0],
            max_pwm=scfg.pan[1],
        )

        # Se muito lateral, vira o robô e recentra pan
        angturn = 90
        delta_angtarget = None
        if doa_sel is not None and (doa_sel > angturn or doa_sel < -angturn) and self.enable_move:
            delta_angtarget = (self.odo_theta_deg + doa_sel) % 360.0
            target_pwm = scfg.initial.pan

        return speech_detected, target_pwm, delta_angtarget

    def _apply_pan_servo(self, pan: int, tilt: int, pan_pwm_target: int):
        """
        Retorna: (pan, tilt, moved_flag)
        """
        xcfg = self.cfg.XVF3800
        if not xcfg.servo_enabled:
            return pan, tilt, False,None
        if pan_pwm_target is None:
            return pan, tilt, False,None

        delta = pan_pwm_target - pan
        if abs(delta) < 10:
            return pan, tilt, False,None

        max_step = xcfg.servo_max_delta_pwm_per_step
        if abs(delta) > max_step:
            delta = max_step if delta > 0 else -max_step

        pan = int(pan + delta)
        pan = max(self.cfg.servos.pan[0], min(pan, self.cfg.servos.pan[1]))
        return pan, tilt, True,pan_pwm_target

    def _apply_turn(self, current_deg, target_deg):
        xcfg = self.cfg.XVF3800
        if not xcfg.servo_enabled:
            return None,None
        target_rad = target_deg* math.pi / 180.0
        current_rad = current_deg* math.pi / 180.0
        errrad = math.atan2(
            math.sin(target_rad - current_rad),
            math.cos(target_rad - current_rad)
        )
        # =========================
        # Anti flip-flop de sentido
        # =========================
        if not hasattr(self, "_turn_lock_sign"):
            self._turn_lock_sign = 0   # -1 ou +1, 0=livre

        LOCK_ON_RAD  = 140.0* math.pi / 180.0   # começa a travar quando erro ainda grande
        LOCK_OFF_RAD = 60.0* math.pi / 180.0    # só libera quando já está “perto” (histerese)

        abs_e = abs(errrad)

        # decide lock quando grande
        if self._turn_lock_sign == 0:
            if abs_e >= LOCK_ON_RAD:
                self._turn_lock_sign = 1 if errrad >= 0 else -1
        else:
            # libera só quando já aproximou bem
            if abs_e <= LOCK_OFF_RAD:
                self._turn_lock_sign = 0

        # aplica lock ao erro (mantém magnitude, fixa o lado)
        if self._turn_lock_sign != 0:
            errrad = abs(errrad) * self._turn_lock_sign

        err = errrad
        if abs(err) < self.cfg.SLAM2.deadzone_erro_w:
            self.angtargetXVF = current_deg
            return None,None

        wkp = self.cfg.SLAM2.turn_wkp
        gaincorr = err * wkp
        max_step = cfg.car.max_radratio_rps
        if abs(gaincorr) > max_step:
            gaincorr = max_step if gaincorr > 0 else -max_step
        print(
            f"errdeg={errrad:+7.2f} deg  "
            f"err={err:+7.3f} rad  "
            f"gaincorr={gaincorr:+7.3f}  "
            f"target={target_deg:7.2f}  current={current_deg:7.2f}"
        )

        return gaincorr,target_deg
    
    def handle_listening(self):
        pan_moved = False
        if self.pan_pwm_target is not None:
            pan, tilt, pan_moved, self.pan_pwm_target = self._apply_pan_servo(self.pan, self.tilt, self.pan_pwm_target)
            if pan_moved and self.cfg.XVF3800.enable_turn:
                self.pan = pan
                self.tilt = tilt

        angrate = None
        if self.angtargetXVF and self.cfg.XVF3800.enable_turn:
            angrate,self.angtargetXVF = self._apply_turn(self.odo_theta_deg, self.angtargetXVF)
    
        return angrate
        
    def speed_angrps_range(self,car_speed_cmd_x,car_speed_cmd_y,car_ang_ratio_cmd):
        
        # Limita velocidade
        car_speed_cmd_x = max(-self.cfg.car.max_speed_cmps, min(self.car_speed_cmd_x, self.cfg.car.max_speed_cmps))
        if abs(car_speed_cmd_x) < self.cfg.car.min_speed_cmps and car_speed_cmd_x != 0:
            car_speed_cmd_x = self.cfg.car.min_speed_cmps if car_speed_cmd_x > 0 else -self.cfg.car.min_speed_cmps
        if abs(car_speed_cmd_x) < self.cfg.car.deadzone_erro_v:
            car_speed_cmd_x = 0
        
        car_speed_cmd_y = max(-self.cfg.car.max_speed_cmps, min(self.car_speed_cmd_y, self.cfg.car.max_speed_cmps))
        if abs(car_speed_cmd_y) < self.cfg.car.min_speed_cmps and car_speed_cmd_y != 0:
            car_speed_cmd_y = self.cfg.car.min_speed_cmps if car_speed_cmd_y > 0 else -self.cfg.car.min_speed_cmps
        if abs(car_speed_cmd_y) < self.cfg.car.deadzone_erro_v:
            car_speed_cmd_y = 0
            
        car_ang_ratio_cmd = max(-self.cfg.car.max_radratio_rps, min(car_ang_ratio_cmd, self.cfg.car.max_radratio_rps))
        # Aplica rotação mínima se não for zero
        if abs(car_ang_ratio_cmd) < self.cfg.car.min_radratio_rps and car_ang_ratio_cmd != 0:
            car_ang_ratio_cmd = self.cfg.car.min_radratio_rps if car_ang_ratio_cmd > 0 else -self.cfg.car.min_radratio_rps 
        if abs(car_ang_ratio_cmd) < self.cfg.car.deadzone_erro_w:
            car_ang_ratio_cmd = 0
        #print("COMMAND",car_speed_cmd_x,car_speed_cmd_y,car_ang_ratio_cmd)
        return car_speed_cmd_x,car_speed_cmd_y,car_ang_ratio_cmd
    
    def car_movement_feedback(self, speed_cmps,odo_th, yaw_ratio,t_wall):
        max_speed_cmps = self.cfg.car.max_speed_cmps
        max_radratio_rps = self.cfg.car.max_radratio_rps
        
        min_speed_cmps = self.cfg.car.min_speed_cmps
        min_radratio_rps = self.cfg.car.min_radratio_rps
                
        speed_cmps = max(-max_speed_cmps, min(speed_cmps, max_speed_cmps))
        a = float(self.cfg.car.alpha_speed_fdb)
        car_speed_fdb = (1.0 - a)*self.car_speed_fdb  + a*speed_cmps

        if abs(car_speed_fdb) < min_speed_cmps/2 + 1 or self.car_speed_cmd_x == 0:
            self.car_speed_fdb = 0
        else:
            self.car_speed_fdb = car_speed_fdb

        w_meas, dtw = self.yaw_ctrl.update_measurement(odo_th, t_wall)
        a = float(self.cfg.car.alpha_radratio_fdb)
        w_meas = max(-max_radratio_rps, min(w_meas, max_radratio_rps))
        car_ang_ratio_fdb = (1.0 - a) * self.car_ang_ratio_fdb  + a * w_meas
        if abs(car_ang_ratio_fdb) < min_radratio_rps/2 + 0.05:
            self.car_ang_ratio_fdb = 0
        else:
            self.car_ang_ratio_fdb = car_ang_ratio_fdb
        #print("Car_feedback",speed_cmps , self.car_speed_fdb, int(w_meas*100)/100, self.car_ang_ratio_fdb )
    def read_pi5_supply_volts(self, vcgencmd_path="vcgencmd"):
        _EXT5V_RE = re.compile(r"EXT5V_V\s+volt\(\d+\)=([0-9.]+)V")
        try:
            out = subprocess.check_output([vcgencmd_path, "pmic_read_adc"], text=True)
        except FileNotFoundError:
            out = subprocess.check_output(["/usr/bin/vcgencmd", "pmic_read_adc"], text=True)
        except subprocess.CalledProcessError:
            return None

        m = _EXT5V_RE.search(out)
        if not m:
            return None
        return float(m.group(1))
    # --------------------------------------------------
    # Nav Helper 
    # --------------------------------------------------
    def proc_sonar(self, sonar):
        self._sonar_count = getattr(self, "_sonar_count", 0) + 1
        self.sonar_invalid_count = getattr(self, "sonar_invalid_count", 0)
        self.sonar_ultimo_valido = getattr(self, "sonar_ultimo_valido", None)
        sonar =  min(sonar, self.cfg.SLAM2.Sonar.sonar_max_valid_m*100)
        sonar = max(sonar, self.cfg.SLAM2.Sonar.sonar_min_valid_m*100)
          
        return sonar
 
    def _check_at_dock_pre(self,N):
        if not hasattr(self, "look_at_dock_pose"):
            return False

        dx = self.odo_x - self.look_at_dock_pose[0]
        dy = self.odo_y - self.look_at_dock_pose[1]
        
        dist = math.hypot(dx, dy)
        tol = self.cfg.SLAM2.Control.goal_tol_m*N
        self.at_dock_pre = dist <= tol
        return self.at_dock_pre
        
    def _check_at_dock(self):
        if not hasattr(self, "at_dock_pose"):
            return False
        dx = self.odo_x - self.at_dock_pose[0]
        dy = self.odo_y - self.at_dock_pose[1]
  
        deltaface = self.at_dock_pose[2]- self.odo_theta_rad 

        dist = math.hypot(dx, dy)
        tol = self.cfg.SLAM2.Control.goal_tol_m
        dxbody , dybody = self.tf.world_to_body(dx,dy,(self.odo_x,self.odo_y,self.odo_theta_rad))
       
        return  dist <= tol
        
    def dockreturn_action(self):

          # 2) SEMPRE atualizar se não estiver IDLE
        if self.dock_controller.state != "IDLE" and  self.status != "joystick":
            grid = self.occ_prob
            sonar_value = self.sonar_value
            sonar_m = (sonar_value / 100.0) if sonar_value else 100.0
            v_x_cmps, v_y_cmps, w_rps, done, info = self.dock_controller.update(
                pose=(self.odo_x, self.odo_y, self.odo_theta_rad),
                sonar_m=sonar_m,
                tag_result=self.last_apriltag_result,         # vindo da camera traseira
                look_at_dock_pose=self.look_at_dock_pose,
                at_dock_pose = self.at_dock_pose,
                bat_status=self.bat_status,
                bumper_rear=self.bumper_rear_center,
                back_cam_enab = self.back_cam_enab
            )   
            max_speed_cmps = self.cfg.car.max_speed_cmps
            max_radratio_rps = self.cfg.car.max_radratio_rps
            car_speed_cmd_x = speed_cmps = max(-max_speed_cmps, min(v_x_cmps, max_speed_cmps))
            car_speed_cmd_y = speed_cmps = max(-max_speed_cmps, min(v_y_cmps, max_speed_cmps))
            car_ang_ratio_cmd =  max(-max_radratio_rps, min(w_rps, max_radratio_rps))
            self.car_speed_cmd_x = car_speed_cmd_x
            self.car_speed_cmd_y = car_speed_cmd_y
            self.car_ang_ratio_cmd =  car_ang_ratio_cmd

    def compute_virtual_tag_at_dock_entry(self,
        tag_result: Dict[str, Any],
        dock_depth_m: float = 0.25,
        tag_center_bias_m: float = 0.0,
        tag_center_bias_yaw: float = 0.0,
        min_dist_m: float = 0.02,
    ) -> Dict[str, Any]:
        """
        Converte a tag real (no fundo interno da dock) em uma tag virtual
        na entrada da dock.

        Entradas esperadas em tag_result:
            distance_m
            lateral_error_m
            yaw_error_rad

        Retorna novo dict com:
            distance_m_virtual
            lateral_error_m_virtual
            yaw_error_rad_virtual
        """

        z_real = float(tag_result.get("distance_m", 999.0))
        x_real = float(tag_result.get("lateral_error_m", 0.0))
        yaw_real = float(tag_result.get("yaw_error_rad", 0.0))
        yaw_real = yaw_real - (self.odo_theta_rad -self.at_dock_pose[2]) + tag_center_bias_yaw
        x_real += tag_center_bias_m

        # projeta a entrada da dock a partir da tag real
        x_virtual = x_real - dock_depth_m * math.sin(yaw_real)
        z_virtual = z_real - dock_depth_m * math.cos(yaw_real)
        # evita instabilidade
        z_virtual = max(min_dist_m, z_virtual)

        # AQUI está a correção principal:
        # o yaw da tag virtual é o ângulo do ponto virtual em relação ao robô
        yaw_virtual = math.atan2(x_virtual, z_virtual)
        #print("TAG",math.degrees(yaw_real),math.degrees(yaw_virtual),math.degrees(self.odo_theta_rad -self.at_dock_pose[2]) ,math.degrees(self.at_dock_pose[2]))

        out = dict(tag_result)
        out["distance_m"] = z_virtual
        out["lateral_error_m"] = x_virtual
        out["yaw_error_rad"] = yaw_virtual

        # útil para debug
        out["yaw_error_rad_real"] = yaw_real
        out["x_virtual"] = x_virtual
        out["z_virtual"] = z_virtual

        return out     
        
    def _update_dock_targets_from_tag(
        self,
        pose_xyth,                # (x, y, th) no MAPA (m, m, rad)
        tag_result: dict,         # resultado do apriltag
        backcamera: bool,
    ) -> dict:
        """
        Reestima a pose do dock no mapa a partir da pose atual do robô e da leitura da tag.

        Convenções usadas:
          - pose_xyth = pose do robô no mapa
          - distance_m = distância longitudinal até a tag no referencial da câmera
          - lateral_error_m = erro lateral da tag na imagem/estimativa
          - yaw_error_rad = erro angular relativo entre robô e tag

        Atualiza:
          self.dock_xy
          self.dock_yaw_face
          self.dock_yaw_back
          self.dock_enable
          self.dist_pre
          self.dock_pre_xy
          self.at_dock_pose
          self.look_at_dock_pose

        Retorna:
          dbg dict com valores crus e filtrados
        """

        def clamp(v, vmin, vmax):
            return max(vmin, min(vmax, v))

        def ema(old, new, alpha):
            return old + alpha * (new - old)

        def ema_angle(old_ang, new_ang, alpha):
            # filtra ângulo sem problema em ±pi
            s = ema(math.sin(old_ang), math.sin(new_ang), alpha)
            c = ema(math.cos(old_ang), math.cos(new_ang), alpha)
            return math.atan2(s, c)

        def rotate_body_to_world(xb, yb, th):
            ct = math.cos(th)
            st = math.sin(th)
            xw = ct * xb - st * yb
            yw = st * xb + ct * yb
            return xw, yw

        # -------------------------------------------------
        # Pose atual do robô
        # -------------------------------------------------
        rx = float(pose_xyth[0])
        ry = float(pose_xyth[1])
        rth = float(pose_xyth[2])

        # -------------------------------------------------
        # Leitura da tag
        # -------------------------------------------------
        distance_m = float(tag_result.get("distance_m", 0.0))
        yaw_error_rad = float(tag_result.get("yaw_error_rad", 0.0))
        area_px2 = float(tag_result.get("area_px2", 0.0))

        # sanity check básico
        if distance_m <= 0.0:
            return {
                "ok": False,
                "reason": "distance_m <= 0",
                "distance_m": distance_m,
                "yaw_error_rad": yaw_error_rad,
            }

        # -------------------------------------------------
        # Calibrações
        # -------------------------------------------------
        ctrl = getattr(getattr(self.cfg, "SLAM2", None), "Control", None)
        docl = ctrl.Dock

        tag_center_bias_m = float(getattr(docl, "tag_center_bias_m", 0.0))

        # offset da câmera em relação ao centro do robô
        # positivo = à frente do centro do robô
        camera_forward_m = float(getattr(docl, "camera_forward_m", 0.0))

        # distância do ponto pré-dock
        dist_pre = float(getattr(docl, "dock_pre_dist_m", 0.50))

        # offset da posição REAL do dock em relação à tag
        # referencial do dock:
        #   +x = direção look_at_dock_pose (saindo do dock)
        #   +y = esquerda do dock
        tag_to_dock_x_m = float(getattr(docl, "tag_to_dock_x_m", 0.0))
        tag_to_dock_y_m = float(getattr(docl, "tag_to_dock_y_m", 0.0))

        # filtro
        alpha_xy = float(getattr(docl, "dock_pose_alpha_xy", 0.18))
        alpha_yaw = float(getattr(docl, "dock_pose_alpha_yaw", 0.15))
        max_step_m = float(getattr(docl, "dock_pose_max_step_m", 0.20))
        max_step_rad = float(getattr(docl, "dock_pose_max_step_rad", math.radians(20.0)))

        # opcional: confiar mais quando a tag está maior/perto
        area_ref = float(getattr(docl, "dock_pose_area_ref_px2", 3000.0))
        if area_ref > 1.0:
            q = clamp(area_px2 / area_ref, 0.0, 1.0)
            alpha_xy = clamp(alpha_xy * (0.6 + 0.8 * q), 0.05, 0.85)
            alpha_yaw = clamp(alpha_yaw * (0.6 + 0.8 * q), 0.05, 0.85)

        # -------------------------------------------------
        # 1) Yaw do dock no mapa
        # -------------------------------------------------
        # look_at = direção saindo do dock / olhando para fora
        # at      = direção entrando no dock
        if backcamera:
            dock_yaw_look_at_raw = wrap_pi(rth + yaw_error_rad + math.pi)
        else:
            dock_yaw_look_at_raw = wrap_pi(rth + yaw_error_rad)

        dock_yaw_at_raw = wrap_pi(dock_yaw_look_at_raw + math.pi)

        # -------------------------------------------------
        # 2) Posição da TAG no referencial do robô
        # -------------------------------------------------
        # Convenção:
        #   x_body > 0 = frente do robô
        #   y_body > 0 = esquerda do robô
        #
        # Na câmera traseira, a tag está "atrás" do robô no frame do corpo.
        lat_body =  + tag_center_bias_m

        if backcamera:
            tag_x_body = -(distance_m + camera_forward_m)
            tag_y_body = -lat_body
        else:
            tag_x_body = +(distance_m + camera_forward_m)
            tag_y_body = +lat_body

        # -------------------------------------------------
        # 3) TAG no mapa
        # -------------------------------------------------
        dx_tag_w, dy_tag_w = rotate_body_to_world(tag_x_body, tag_y_body, rth)
        tag_x_map = rx + dx_tag_w
        tag_y_map = ry + dy_tag_w

        # -------------------------------------------------
        # 4) Centro REAL do dock no mapa
        # -------------------------------------------------
        # offset tag->dock aplicado no referencial do dock
        dx_dock_w, dy_dock_w = rotate_body_to_world(
            tag_to_dock_x_m,
            tag_to_dock_y_m,
            dock_yaw_look_at_raw
        )
        dock_x_raw = tag_x_map + dx_dock_w
        dock_y_raw = tag_y_map + dy_dock_w

        # -------------------------------------------------
        # 5) Filtro temporal + limitação de salto
        # -------------------------------------------------
        if not hasattr(self, "_dock_pose_filt") or self._dock_pose_filt is None:
            self._dock_pose_filt = {
                "x": dock_x_raw,
                "y": dock_y_raw,
                "yaw_look_at": dock_yaw_look_at_raw,
                "yaw_at": dock_yaw_at_raw,
                "initialized": True,
            }
        else:
            fx = float(self._dock_pose_filt["x"])
            fy = float(self._dock_pose_filt["y"])
            fyaw_look = float(self._dock_pose_filt["yaw_look_at"])
            fyaw_at = float(self._dock_pose_filt["yaw_at"])

            # limita salto em XY
            dx = dock_x_raw - fx
            dy = dock_y_raw - fy
            dxy = math.hypot(dx, dy)
            if dxy > max_step_m and dxy > 1e-9:
                scale = max_step_m / dxy
                dock_x_raw = fx + dx * scale
                dock_y_raw = fy + dy * scale

            # limita salto de yaw
            dyaw_look = wrap_pi(dock_yaw_look_at_raw - fyaw_look)
            if abs(dyaw_look) > max_step_rad:
                dock_yaw_look_at_raw = wrap_pi(fyaw_look + math.copysign(max_step_rad, dyaw_look))

            dyaw_at = wrap_pi(dock_yaw_at_raw - fyaw_at)
            if abs(dyaw_at) > max_step_rad:
                dock_yaw_at_raw = wrap_pi(fyaw_at + math.copysign(max_step_rad, dyaw_at))

            # EMA
            self._dock_pose_filt["x"] = ema(fx, dock_x_raw, alpha_xy)
            self._dock_pose_filt["y"] = ema(fy, dock_y_raw, alpha_xy)
            self._dock_pose_filt["yaw_at"] = ema_angle(fyaw_at, dock_yaw_at_raw, alpha_yaw)

        dock_x_f = float(self._dock_pose_filt["x"])
        dock_y_f = float(self._dock_pose_filt["y"])
        dock_yaw_at_f = float(self._dock_pose_filt["yaw_at"])
        dock_yaw_look_at_f = wrap_pi(self.odo_theta_rad + math.pi)
        # -------------------------------------------------
        # 6) Ponto look_at / pré-dock
        # -------------------------------------------------
        # look_at_dock_pose fica à frente do dock, na direção de saída
        look_x = dock_x_f + dist_pre * math.cos(dock_yaw_at_f)
        look_y = dock_y_f + dist_pre * math.sin(dock_yaw_at_f)

        # -------------------------------------------------
        # 7) Atualizações públicas
        # -------------------------------------------------
        self.dock_xy = (dock_x_f, dock_y_f)
        self.dock_yaw_face = dock_yaw_at_f
        self.dock_yaw_back = dock_yaw_look_at_f
        self.dock_enable = True
        self.dist_pre = dist_pre
        self.dock_pre_xy = (look_x, look_y)

        self.at_dock_pose = (dock_x_f, dock_y_f, dock_yaw_at_f)
        self.look_at_dock_pose = (look_x, look_y, dock_yaw_look_at_f)


        print(
            "Dock_update | "
            f"dock_xy=({dock_x_f:.3f}, {dock_y_f:.3f}) | "
            f"yaw_at={math.degrees(dock_yaw_at_f):.1f} deg | "
            f"yaw_look={math.degrees(dock_yaw_look_at_f):.1f} deg | "
            f"look_xy=({look_x:.3f}, {look_y:.3f})"
        )
    
    def _get_mapper_state_snapshot(self):
        with self.state_lock:
            return {
                "odo_x": float(self.odo_x),
                "odo_y": float(self.odo_y),
                "odo_th": float(self.odo_theta_rad),
                "stationary": bool(self.stationary),
                "lidarscan": list(self.lidarscan) if self.lidarscan is not None else None,
                "lidarrange": float(self.cfg.Pose.max_range_m),
                "lidarmin_m": float(self.cfg.Pose.min_range_m),
            }
   
    def nearest_free_cell(self,grid, rc, max_r=20):
        r0, c0 = rc
        if grid[r0, c0] == 0:
            return rc
        H, W = grid.shape
        for rad in range(1, max_r+1):
            for dr in range(-rad, rad+1):
                for dc in (-rad, rad):
                    r = r0 + dr
                    c = c0 + dc
                    if 0 <= r < H and 0 <= c < W and grid[r, c] == 0:
                        return (r, c)
            for dc in range(-rad, rad+1):
                for dr in (-rad, rad):
                    r = r0 + dr
                    c = c0 + dc
                    if 0 <= r < H and 0 <= c < W and grid[r, c] == 0:
                        return (r, c)
        return None

    def path_distance_denoised_hysteresis(self,path_pts_world, eps_m=0.1, consecutive=5):
        if not path_pts_world:
            return 0.0

        def xy(p):
            return float(p[0]), float(p[1])

        last_x, last_y = xy(path_pts_world[0])
        total = 0.0
        run = 0

        for p in path_pts_world[1:]:
            x, y = xy(p)
            d = math.hypot(x - last_x, y - last_y)

            if d < eps_m:
                run = 0
                continue

            run += 1
            if run >= consecutive:
                total += d
                last_x, last_y = x, y
            # se run == 1, ainda não soma (espera confirmar)

        return total

    def _apply_safety_stack(
        self,
        v_nav: float,
        w_nav: float,
        sonar_m: float,
        bump_state,
        pose_yaw: float,
        navinfo: dict,
    ):
        # 1) prioridade máxima: bumper
        active_bump, v_b, w_b, bump_reason = self.bump_recovery.update(
            bump_state=bump_state,
            sonar_m=sonar_m,
            yaw_now=pose_yaw,
        )
        active_bump = False
        if active_bump:
            navinfo["safety_owner"] = "BUMPER"
            navinfo["bump_reason"] = bump_reason

            # impede o sonar preventivo de disputar o comando
            self.sonar_avoid.suspend_temporarily(0.8)
            print("active_bump",float(v_b) - v_nav, float(w_b) - w_nav ,bump_reason)

            return float(v_b), float(w_b)
        now = time.monotonic()
        dt = now - self._last_nav_t if hasattr(self, "_last_nav_t") else 0.05
        self._last_nav_t = now
        # 2) sem bump: usa sonar preventivo
        v_s, w_s = self.sonar_avoid.update(
            v_cmd=v_nav,
            w_cmd=w_nav,
            sonar_m=sonar_m,
            navinfo = navinfo
        )
        
        #print("SONAR",sonar_m,float(v_s) - v_nav, float(w_s) - w_nav,self.sonar_avoid.state)

        navinfo["safety_owner"] = "SONAR"
        return float(v_s), float(w_s)
    # --------------------------------------------------
    # Status
    # --------------------------------------------------
    def update_status(self, frame) -> None:
        old = self.status
        if not hasattr(self, "command_move"):
            self.command_move = False
        if frame is None:
            return
        detectedtrack = None
        t1 = time.perf_counter()

        if self.cfg.camera.backcamera or self.ctrl_backcam._saida or self.back_cam_enab :
            bestbox, result = self.tracker.trackdock(self.back_frame)
            back_camera_flag = True 

        else:
            result =  None
            back_camera_flag = False 
        if time.perf_counter()-t1 > ALARME*0.1:
            print("dock",time.perf_counter()-t1)
        if result:
            detected = result["detected"]
            self.last_apriltag_count = 0 
        else:
            self.last_apriltag_count += 1
            if  self.last_apriltag_count > 1 or self.last_apriltag_result is None:
                detected  = False
                detectedtrack = None
                self.last_apriltag_result = None
            else:
                detected  = False
                result = self.last_apriltag_result  
                detected = result["detected"]
    
        if detected:
            candidates = []
            pose=(self.odo_x, self.odo_y, self.odo_theta_rad)
            #self._update_dock_targets_from_tag(pose,result,back_camera_flag)

            virtual_tag_result = self.compute_virtual_tag_at_dock_entry( result, self.cfg.SLAM2.Control.Dock.dock_depth_m , self.cfg.SLAM2.Control.Dock.tag_center_bias_m,self.cfg.SLAM2.Control.Dock.tag_center_bias_yaw, 0.05) 
            distance_m = virtual_tag_result["distance_m"]
            center_px = virtual_tag_result["center_px"]
            area_px2 = virtual_tag_result["area_px2"]
            bbox_xyxy = virtual_tag_result["bbox_xyxy"]
            lateral_error_m = virtual_tag_result["lateral_error_m"]
            yaw_error_rad = virtual_tag_result["yaw_error_rad"]
            self.last_apriltag_result = virtual_tag_result

            candidates.append((1, center_px, bbox_xyxy, area_px2, f"{distance_m:.2f} / {math.degrees(yaw_error_rad):.1f}" ,lateral_error_m))
            detectedtrack = candidates

        elif self.cfg.detect.enable and frame is not None and back_camera_flag  is not True:
            (pan, tilt), bestbox, detectedtrack = self.tracker.trackface(frame, self.pan, self.tilt)
            self.pan = pan
            self.tilt = tilt
            self.bestbox = bestbox
            #print("destec",detectedtrack)
        #else:
            #print("destec not",self.cfg.detect.enable,back_camera_flag)

        self.det_candidate = detectedtrack
        
        if time.perf_counter()-t1 > ALARME*0.1:
            print("ident",time.perf_counter()-t1)

        flgdet = self.ctrldet.atualiza_saida(detectedtrack is not None, False)
        gesture_detect = False
        if self.cfg.gesture.enable and frame is not None:
            self.gesture_result = self.gesture.run(frame)
            gesture_detect = self.gesture_result.multi_hand_landmarks is not None
        self.flg_speech, self.pan_pwm_target, self.angtargetXVF = self._update_xvf_target_from_sound(time.monotonic())
        
        if self.enable_dockreturn:
            new_status = "Dock Return"
            self.last__status_time = time.time()     
        elif self.joyst_command:
            new_status = "joystick"
            self.last__status_time = time.time()
        elif self.command_move:
            new_status = "Moving"
            self.last__status_time = time.time()
        elif flgdet:
            new_status = "tracking"
            self.last__status_time = time.time()
            self.det_candidate = detectedtrack
        elif gesture_detect:
            new_status = "Hand Detected"
            self.last__status_time = time.time()
        elif self.flg_speech:
            new_status = "listening"
            self.last__status_time = time.time()
        elif self.enable_scan:
            new_status = "scan"
            self.last__status_time = time.time()
        else:
            if not hasattr(self, "last__status_time"):
                self.last__status_time = time.time()
            now = time.time()
            if now - self.last__status_time > self.cfg.app.statusupdate:
                self.last__status_time = time.time()
                new_status = "None"
            else:
                new_status = old
            if  self.status == "joystick":
                self.car_speed_cmd_x = 0
                self.car_speed_cmd_y = 0
                self.car_ang_ratio_cmd = 0

        self.status = new_status

    # ----------------------------
    # Threads
    # ----------------------------
    def _cam_loop(self):
        period = 1.0 / max(5, self.cfg.camera.fps)

        while not self.stop_flag.is_set():
            t0 = time.time()

            # frontal USB
            if self.cap is not None:
                try:
                    ret, frame = self.cap.read()
                    if ret and frame is not None:
                        with self.state_lock:
                            self.frame = frame
                except Exception as e:
                    print(f"USB cam read error: {e}")

            # traseira CSI
            if self.picam_back is not None:
                try:
                    frame_b = self.picam_back.capture_array()
                    if frame_b is not None:
                        gray = cv2.cvtColor(frame_b, cv2.COLOR_BGR2GRAY)
                        frame_b = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                        ccw = cv2.rotate(frame_b, cv2.ROTATE_90_COUNTERCLOCKWISE)
                        with self.state_lock:
                            self.back_frame = ccw
                except Exception as e:
                    print(f"BACK cam read error: {e}")
                    frame_b = self._restart_back_camera(width = self.cfg.camera.width,height=self.cfg.camera.height)

            dt = time.time() - t0
            time.sleep(max(0.0, max(0.033, period) - dt))
            if self.frame_selected is not None:
                self.frame_sel_draw = self._drawn_detection(self.frame_selected)
     
    def _infer_loop(self):
        t_status = time.perf_counter()
        while not self.stop_flag.is_set():

            with self.state_lock:
                ctrl_backcam = self.ctrl_backcam.atualiza_saida(self.car_speed_cmd_x < 0, False)
                if self.cfg.camera.backcamera or ctrl_backcam or self.back_cam_enab :
                    frame = self.back_frame

                else:
                    frame = self.frame
            
            self.frame_selected = frame
            t1 = time.perf_counter()
            if time.perf_counter()-t_status > 0.1:
                self.update_status(frame)
                t_status = time.perf_counter()
       
            if self.enable_beep:
                self._audio_feedback_status()
            angrate = None
            t1 = time.perf_counter()
            if self.status == "Dock Return":
                flag = True
            elif self.status == "joystick":
                self.joyst_command = False
                self.goal_cell = None
            elif self.status == "Moving":
                self.command_move = False
            elif self.status == "tracking":
                self.status = "tracking"
            elif self.status == "listening" or self.pan_pwm_target or self.angtargetXVF:
                angrate = self.handle_listening()
            elif self.status == "scan":
                self.pan, self.tilt = self.tracker.step_scan(self.pan, self.tilt)
                

            if time.perf_counter()-t1 > ALARME*0.1:
                print("update_status 2",time.perf_counter()-t1)
            self.pwmcommanded = self.set_servos()
            if self.enable_move:
                if angrate:
                    car_ang_ratio_cmd = self.car_ang_ratio_cmd + angrate
                else:
                    car_ang_ratio_cmd = self.car_ang_ratio_cmd
                car_speed_cmd_x, car_speed_cmd_y, car_ang_ratio_cmd = self.speed_angrps_range(self.car_speed_cmd_x, self.car_speed_cmd_y, self.car_ang_ratio_cmd)
                self.motorcommanded = self.hw.move_xyw(car_speed_cmd_x, car_speed_cmd_y, car_ang_ratio_cmd)
            else:
                self.hw.stop_moving()
                self.motorcommanded = False
                self.car_speed_cmd_x = 0
                self.car_speed_cmd_y = 0
                self.car_ang_ratio_cmd = 0

            if not hasattr(self, "last_time"):
                self.last_time = time.time()
            if not hasattr(self, "frames_count"):
                self.frames_count = 0
            t1 = time.perf_counter()

            self.frames_count += 1
            now = time.time()
            if now - self.last_time > self.cfg.app.statusupdate:
                status_cpu = self.cpu_mon.status_line(non_blocking=True)
                self.boardvolt = self.hw.get_battery() / 1000
                batstatus = self.bat.sample(motors_on=self.motorcommanded )
                self.perbat = batstatus['soc']
                # 1) Atualiza leituras
                self.Vbat = float(batstatus.get("voltage_f_V", 0.0))
                self.Ibat = float(batstatus.get("current_f_A", 0.0))
                self.bat_status = batstatus.get("status", "") or ""
                fps = self.frames_count / max(1e-6, (now - self.last_time))
                self.write_status = f"Frame Update {fps:.0f} FPS - {status_cpu} - Vboard={self.boardvolt:.2f}V - VBat={self.Vbat:.2f}V - IBat={self.Ibat:.2f}A  - SOC={self.perbat:3.0f} %  - {self.bat_status}" 
                self.last_time, self.frames_count = now, 0
            if time.perf_counter()-t1 > ALARME*0.1:
                print("Status",time.perf_counter()-t1)
            t1 = time.time()
            frame_ms = (t1 - self._thread_check1) * 1000
            CamDetect = self.cfg.app.threading.CamDetect * 1000
            delay = max(CamDetect - frame_ms, 0.0)

            if frame_ms > CamDetect * ALARME:
                print(f" Inferloop frame={CamDetect:6.1f} ms time={frame_ms:5.1f} ms ")

            time.sleep(min(delay / 1000, CamDetect / 1000))
            self._thread_check1 = time.time()

    def _super_loop(self):
        while not self.stop_flag.is_set():
            with self.state_lock:
                frame = self.frame
                bestbox = self.bestbox
            if frame is None:
                time.sleep(self.cfg.app.threading.FaceDetect)
                continue

            detected, detected_frame = self.detector.detectface(frame, bestbox)
            if detected_frame is not None:
                detected_frame = cv2.resize(detected_frame, (200, 200))

            with self.state_lock:
                if detected_frame is not None and self.detected_frame is None:
                    if self.enable_beep:
                        self.hw.play_melody([(660, 0.03), (440, 0.03), (660, 0.03), (440, 0.03)])
                self.detected_frame = detected_frame
                self.detected = detected

            t1 = time.perf_counter()
            frame_ms = (t1 - self._thread_check3) * 1000
            facetime = self.cfg.app.threading.FaceDetect * 1000
            delay = max(facetime - frame_ms, 0.0)

            if frame_ms > facetime * ALARME:
                print(f" Face frame={facetime:6.1f} ms time={frame_ms:5.1f} ms")

            time.sleep(delay / 1000)
            self._thread_check3 = time.perf_counter()

    def _pos_loop(self):
        self._last_pose_ts = time.perf_counter()
        self._last_dyn_update_t = 0.0
        self._last_dyn_print_t = 0.0
        dyn_period_s = float(getattr(self.cfg.app.threading, "Dyn", 0.20))
        self._map_yaw_good_frames = 0
        self._map_release_sent = False
        while not self.stop_flag.is_set():
            loop_t0 = time.perf_counter()

            now = loop_t0
            dt = max(1e-3, now - self._last_pose_ts)
            self._last_pose_ts = now

            # ==================================================
            # 1) IMU
            # ==================================================
            if self.cfg.Pose.use_imu:
                # IMU original retorna graus
                yaw_deg = float(self.imu.get_yaw_relative_deg())
                yaw_rad = math.radians(yaw_deg)

                gyro_imu = self.imu.get_gyro_dps()
                gyro_z_dps = float(gyro_imu[2])

                ax, ay, az = map(
                    float,
                    self.imu.get_linear_accel_ms2()
                )
            else:
                # Sem IMU: usa a última estimativa do próprio SLAM
                yaw_rad = float(self.odo_theta_rad)
                yaw_deg = math.degrees(yaw_rad)

                gyro_z_dps = 0.0
                ax = ay = az = 0.0

            # ==================================================
            # 2) Ground + sonar
            # ==================================================
            is_ground_raw = self.hw.get_ground_sensors()
            ground_infrared = (
                [not x for x in is_ground_raw]
                if is_ground_raw is not None
                else [True, True, True, True]
            )

            sonar_aux = self.hw.get_distance()
            sonar_cm = self.proc_sonar(sonar_aux)
            sonar_m = (float(sonar_cm) / 100.0) if sonar_cm else None

            # ==================================================
            # 3) Lidar preprocess
            # ==================================================
            scan_raw = self.lidar.read_bins_snapshot(decimate=2)

            scan_for_ekf = None
            scan_corr = None
            coverage = None
            mean_range = None

            if scan_raw:
                try:
                    (
                        scan_corr,
                        scan_bins,
                        scan_bins_deskew,
                        coverage,
                        mean_range,
                    ) = self.lidar._preprocess_lidar(
                        scan_raw=scan_raw,
                        theta_world_deg=float(yaw_deg),
                        gyro_z_dps=gyro_z_dps,
                        dt_scan=float(dt),
                        kcorrscan=float(self.kcorrscan),
                    )
                    if scan_bins_deskew is not None:
                        scan_for_ekf = scan_bins_deskew
                    else:
                        scan_for_ekf = scan_bins if scan_bins is not None else scan_corr

                except Exception as e:
                    scan_for_ekf = None
                    self._set_loop_msg("pos_lidar", f"lidar preprocess erro: {repr(e)}")

            # ==================================================
            # 4) Theta IMU -> MAP
            # ==================================================
            #print("yaw_rel",yaw_rel)

            # ==================================================
            # 5) Pose estimator
            # ==================================================
            cmd_x_snapshot = float(getattr(self, "car_speed_cmd_x", 0.0))
            cmd_y_snapshot = float(getattr(self, "car_speed_cmd_y", 0.0))
            cmd_a_snapshot = float(getattr(self, "car_ang_ratio_cmd", 0.0)) 
            self.pose_est.update_imu(
                float(yaw_rad),
                gyro_z_dps,
                ax,
                ay,
                cmd_x_snapshot,
                cmd_y_snapshot,
                cmd_a_snapshot
            )
            pose=(self.odo_x, self.odo_y, self.odo_theta_rad)
            self.pose_est.update( scan_for_ekf)


            res_local = self.pose_est.get_state_info()

            x_est = float(res_local.get("x", self.pose_est.pose[0]))
            y_est = float(res_local.get("y", self.pose_est.pose[1]))
            th_est = float(res_local.get("theta_rad", yaw_rad))
            
            q_local = float(res_local.get("lidar_quality", 0.0))
            vx_local = float(res_local.get("vx_body", 0.0))
            lidar_ok = bool(res_local.get("lidar_ok", True))
            reject_reason = str(res_local.get("reject_reason", ""))
    
            yaw_error_rad = abs(wrap_pi(th_est - self.odo_theta_rad))
            yaw_error_deg = math.degrees(yaw_error_rad)

            if yaw_error_deg >= 3.0:
                self._map_yaw_good_frames = 0
                self._map_release_sent = False

                self.mapper_manager.set_freeze_map(
                    True,
                    reason=f"yaw_not_converged:{yaw_error_deg:.2f}deg",
                )

            elif yaw_error_deg <= 1.0:
                self._map_yaw_good_frames += 1

                if (
                    self._map_yaw_good_frames >= 4
                    and not self._map_release_sent
                ):
                    # Teste: libera independentemente do freeze_reason anterior
                    self.mapper_manager.set_freeze_map(False)

                    # Garante uma tentativa real de mapper.update()
                    self.mapper_manager.force_update_once()

                    self._map_release_sent = True

            else:
                # Zona entre 1° e 3°
                self._map_yaw_good_frames = 0
            # ==================================================
            # 6) Feedback de movimento
            # ==================================================
            try:
                speed_cmps = vx_local * 100.0
                t_wall = time.time()

                # Corrigido: antes gyro_z_deg_s estava usando theta.
                self.car_movement_feedback(
                    speed_cmps,
                    float(th_est),
                    gyro_z_dps,
                    t_wall,
                )
            except Exception as e:
                self._set_loop_msg("pos_feedback", f"feedback erro: {repr(e)}")

            # ==================================================
            # 7) Stationary: só esta thread calcula
            # ==================================================
            try:
                stationary = bool(self.pose_est._is_stationary_imu())
            except Exception as e:
                stationary = bool(getattr(self, "stationary", False))
                self._set_loop_msg("pos_stationary", f"stationary erro: {repr(e)}")

            # ==================================================
            # 8) Publica estado compartilhado
            # ==================================================
            with self.state_lock:
                self.stationary = stationary

                # Mantive sua lógica: se não estacionário, atualiza XY
                if not stationary:
                    self.odo_x = float(x_est)
                    self.odo_y = float(y_est)

                self.ax = float(ax)
                self.ay = float(ay)
                self.gyro_z_deg_s = float(gyro_z_dps)

                self.sonar_value = sonar_cm
                self.ground_infrared = ground_infrared
                self.odo_x = float(x_est)
                self.odo_y = float(y_est)
                self.odo_theta_rad = float(th_est)
                self.odo_theta_deg = float(math.degrees(th_est)) % 360.0

                self.lidarscan = scan_for_ekf

                self.path_pts_world.append((self.odo_x, self.odo_y))
                if len(self.path_pts_world) > 2000:
                    self.path_pts_world = self.path_pts_world[-2000:]

                self.dist_total = self.path_distance_denoised_hysteresis(
                    self.path_pts_world
                )

                self.shared_state.update({
                    "pose": (float(self.odo_x), float(self.odo_y), float(self.odo_theta_rad)),
                    "odo_x": float(self.odo_x),
                    "odo_y": float(self.odo_y),
                    "odo_theta_rad": float(self.odo_theta_rad),
                    "odo_theta_deg": float(self.odo_theta_deg),
                    "lidarscan": scan_for_ekf,
                    "sonar_cm": sonar_cm,
                    "sonar_m": sonar_m,
                    "stationary": bool(stationary),
                    "lidar_quality": float(q_local),
                    "lidar_ok": bool(lidar_ok),
                    "reject_reason": reject_reason,
                    "vx_body": float(vx_local),
                    "ax": float(ax),
                    "ay": float(ay),
                    "gyro_z_dps": float(gyro_z_dps),
                    "ground_infrared": ground_infrared,
                    "timestamp": time.perf_counter(),
                })

            # ==================================================
            # 9) Dynamic tracker em rate limit
            # ==================================================
            if (time.perf_counter() - self._last_dyn_update_t) >= dyn_period_s:
                self._last_dyn_update_t = time.perf_counter()

                try:
                    with self.state_lock:
                        pose_dyn = self.shared_state["pose"]
                        occ_snapshot = self.occ_prob
                        sonar_snapshot_m = self.shared_state["sonar_m"]
                        cmd_x_dyn = float(self.car_speed_cmd_x)
                        frame_snapshot = self.frame
                        bestbox_snapshot = self.bestbox
                        det_candidate_snapshot = self.det_candidate
                        pan_snapshot = self.pan
                        tilt_snapshot = self.tilt

                    camera_det = None
                    if (
                        det_candidate_snapshot is not None
                        and bestbox_snapshot is not None
                        and frame_snapshot is not None
                    ):
                        camera_det = {
                            "label": "person",
                            "conf": 0.85,
                            "box": bestbox_snapshot,
                            "frame_w": frame_snapshot.shape[1],
                            "frame_h": frame_snapshot.shape[0],
                            "pan_pwm": pan_snapshot,
                            "tilt_pwm": tilt_snapshot,
                            "distance_m": None,
                            "real_height_m": 1.65,
                            "fallback_distance_m": 1.2,
                            "min_dist_m": 0.40,
                            "max_dist_m": 4.0,
                            "max_match_dist_m": 0.35,
                            "object_timeout_s": 0.8,
                            "lidar_cluster_dist_m": 0.35,
                            "lidar_cluster_min_pts": 2,
                            "lidar_free_prob_thr": 0.65,
                        }

                    lidar_points_dyn = None
                    if scan_for_ekf is not None:
                        try:
                            arr = np.asarray(scan_for_ekf)
                            if arr.ndim == 2:
                                lidar_points_dyn = arr[np.isfinite(arr).all(axis=1)]
                        except Exception:
                            lidar_points_dyn = None

                    dyn_objects = self.dynamic_tracker.update(
                        pose=pose_dyn,
                        lidar_points=lidar_points_dyn,
                        sonar_m=sonar_snapshot_m,
                        camera_detection=camera_det,
                        robot_vx_body_mps=cmd_x_dyn / 100.0,
                        occ_grid=occ_snapshot,
                        map_tf=self.tf,
                    )

                    dyn_layer = self.dynamic_tracker.get_map_layer()

                    with self.state_lock:
                        self.dynamic_map_layer = dyn_layer

                    self._set_loop_dbg("dynamic_objects", dyn_objects)

                    # Mensagem dentro da self, sem print toda hora
                    sonar_msgs = []
                    for o in dyn_layer:
                        if o.get("source") == "sonar_dynamic":
                            sonar_msgs.append(
                                f'id={o.get("id")} '
                                f'label={o.get("label")} '
                                f'moving={o.get("moving")} '
                                f'source={o.get("source")} '
                                f'x={o.get("x", 0):.2f} y={o.get("y", 0):.2f} '
                                f'sonar={o.get("sonar_m", 0):.2f} '
                                f'rate={o.get("sonar_rate_mps", 0):.2f} '
                                f'residual={o.get("sonar_residual_mps", 0):.2f} '
                                f'motion={o.get("motion_label")}'
                            )

                    if sonar_msgs:
                        self._set_loop_msg("dynamic_sonar", " | ".join(sonar_msgs))

                except Exception as e:
                    self._set_loop_msg("dynamic_tracker", f"dynamic erro: {repr(e)}")


            # ==================================================
            # Timing
            # ==================================================
            t1 = time.perf_counter()
            frame_ms = (t1 - getattr(self, "_thread_check4", loop_t0)) * 1000.0
            postime = float(self.cfg.app.threading.Pos) * 1000.0
            delay = max(postime - frame_ms, 0.0)

            if frame_ms > postime * ALARME:

                print(f"Pos frame={postime:6.1f} ms time={frame_ms:5.1f} ms")

            time.sleep(delay / 1000.0)
            self._thread_check4 = time.perf_counter()

    def _mapper_loop(self):
        """
        Thread dedicada para mapa.

        Responsabilidades:
        - Atualizar self.occ_prob para UI / dynamic_tracker
        - Atualizar costmap cache para o nav_loop
        - Não manda comando de movimento
        - Não calcula pose
        """

        self._mapper_last_occ_t = 0.0
        self._mapper_last_costmap_t = 0.0
        self._thread_check_mapper = time.perf_counter()

        occ_period_s = float(getattr(self.cfg.app.threading, "MapperOcc", 0.30))
        costmap_period_s = float(getattr(self.cfg.app.threading, "MapperCostmap", 1.00))
        mapper_period_s = float(getattr(self.cfg.app.threading, "Mapper", 0.10))

        while not self.stop_flag.is_set():
            loop_t0 = time.perf_counter()
            now = loop_t0

            try:
                # ==================================================
                # 1) Occupancy grid para UI / tracker
                # ==================================================
                if (now - self._mapper_last_occ_t) >= occ_period_s:
                    self._mapper_last_occ_t = now

                    try:
                        t1 = time.perf_counter()
                        occ = self.mapper.get_occupancy_grid()
                        dt_occ = time.perf_counter() - t1

                        with self.state_lock:
                            self.occ_prob = occ
                            self._occ_prob_ts = time.perf_counter()

                        if dt_occ > 0.05:
                            self._set_loop_msg(
                                "mapper_occ",
                                f"get_occupancy_grid lento: {dt_occ*1000:.1f} ms",
                            )

                    except Exception as e:
                        self._set_loop_msg("mapper_occ", f"erro occ: {repr(e)}")

                # ==================================================
                # 2) Costmap para planejamento
                # ==================================================
                if (now - self._mapper_last_costmap_t) >= costmap_period_s:
                    self._mapper_last_costmap_t = now

                    try:
                        t1 = time.perf_counter()

                        cm = self.mapper_manager.get_latest_costmap(max_age_s=2.0)

                        if cm is not None:
                            costmap_bin = cm.get("costmap_bin", None)
                            blocked = cm.get("blocked", None)

                            # Compatibilidade com versões diferentes
                            cell_cost = cm.get("cell_cost", None)
                            if cell_cost is None:
                                cell_cost = cm.get("costmap_cost", None)

                            dist_cells = cm.get("dist_cells", None)

                            with self.state_lock:
                                self._costmap_cached = costmap_bin
                                self._blocked_cached = blocked
                                self._cell_cost_cached = cell_cost
                                self._dist_cells_cached = dist_cells
                                self._costmap_t = time.perf_counter()

                        else:
                            self._set_loop_msg("mapper_costmap", "costmap None")

                        dt_cm = time.perf_counter() - t1
                        if dt_cm > 0.08:
                            self._set_loop_msg(
                                "mapper_costmap",
                                f"costmap lento: {dt_cm*1000:.1f} ms",
                            )

                    except Exception as e:
                        self._set_loop_msg("mapper_costmap", f"erro costmap: {repr(e)}")

            except Exception as e:
                self._set_loop_msg("mapper_loop", f"erro geral: {repr(e)}")

            # ==================================================
            # Timing
            # ==================================================
            frame_ms = (time.perf_counter() - self._thread_check_mapper) * 1000.0
            mapper_ms = mapper_period_s * 1000.0
            delay = max(mapper_ms - frame_ms, 0.0)

            if frame_ms > mapper_ms * ALARME:
                print(f"Mapper frame={mapper_ms:6.1f} ms time={frame_ms:5.1f} ms")

            time.sleep(delay / 1000.0)
            self._thread_check_mapper = time.perf_counter()
    
    def _nav_loop(self):
        REPLAN_PERIOD_S = 2.8
        START_MOVE_CELLS = 10
        OCC_THR = 0.5
        COSTMAP_MAX_AGE_S = 2.5

        self._last_plan_t = getattr(self, "_last_plan_t", 0.0)
        self._last_goal_cell = getattr(self, "_last_goal_cell", None)
        self._last_start_cell = getattr(self, "_last_start_cell", None)

        while not self.stop_flag.is_set():
            loop_t0 = time.perf_counter()

            try:
                # ==================================================
                # 1) Snapshot rápido
                # ==================================================
                with self.state_lock:
                    ss = dict(getattr(self, "shared_state", {}))

                    pose = ss.get("pose", None)
                    odo_x = float(ss.get("odo_x", self.odo_x))
                    odo_y = float(ss.get("odo_y", self.odo_y))
                    odo_th = float(ss.get("odo_theta_rad", self.odo_theta_rad))
                    odo_th_deg = float(ss.get("odo_theta_deg", self.odo_theta_deg or 0.0))

                    lidarscan = ss.get("lidarscan", self.lidarscan)
                    sonar_value = ss.get("sonar_cm", self.sonar_value)
                    sonar_m = ss.get("sonar_m", None)
                    stationary = bool(ss.get("stationary", self.stationary))

                    q_st = float(ss.get("lidar_quality", 0.0))
                    ok_st = bool(ss.get("lidar_ok", True))
                    reason_st = str(ss.get("reject_reason", ""))

                    goal_cell = self.goal_cell
                    cmd_go_goal = bool(self.cmd_go_goal)
                    path_world = getattr(self, "path_world", None)
                    path_planned = getattr(self, "path_planned", None)

                    grid = self._costmap_cached
                    blocked = self._blocked_cached
                    cell_cost = self._cell_cost_cached
                    dist_cells = self._dist_cells_cached
                    costmap_t = float(getattr(self, "_costmap_t", 0.0))

                    status = self.status
                    enable_explore = bool(self.enable_explore)
                    enable_dockreturn = bool(self.enable_dockreturn)
                    path_launch = bool(self.path_launch)

                    frame_snapshot = self.frame
                    ground_snapshot = list(getattr(self, "ground_infrared", [True, True, True, True]))

                if sonar_m is None:
                    sonar_m = (float(sonar_value) / 100.0) if sonar_value else 100.0

                # ==================================================
                # 2) Bumper
                # ==================================================
                bump_state = self.bumpers.update()
                bump_active = bool(
                    getattr(bump_state, "any", False)
                    or getattr(bump_state, "active", False)
                )

                front_right = bump_state.front_right
                front_left = bump_state.front_left

                self.bumper_rear_center = bump_state.rear_center

                if self.bat_status == "charging":
                    bump_state.rear_center = False

                self.bump_state = (
                    f" Bumper - FR {front_right} - FL {front_left} "
                    f"- RC {self.bumper_rear_center}"
                )

                # ==================================================
                # 3) Costmap pronto vindo do mapper_loop
                # ==================================================
                costmap_age = time.perf_counter() - costmap_t if costmap_t > 0 else 999.0

                costmap_ok = (
                    grid is not None
                    and costmap_t > 0
                    and costmap_age <= COSTMAP_MAX_AGE_S
                )

                if not costmap_ok:
                    self._set_loop_msg(
                        "nav_costmap",
                        f"aguardando costmap age={costmap_age:.2f}s",
                    )

                # ==================================================
                # 4) Planning
                # ==================================================
                if goal_cell is not None and costmap_ok:
                    start_cell = self.tf.meters_to_cell(odo_x, odo_y)

                    now = time.perf_counter()
                    goal_changed = self._last_goal_cell != goal_cell
                    start_changed = (
                        self._last_start_cell is None
                        or abs(start_cell[0] - self._last_start_cell[0]) >= START_MOVE_CELLS
                        or abs(start_cell[1] - self._last_start_cell[1]) >= START_MOVE_CELLS
                    )

                    path_invalid = False
                    if path_planned is not None and grid is not None:
                        try:
                            if len(path_planned) >= 2:
                                r1, c1 = path_planned[min(1, len(path_planned) - 1)]
                                if grid[r1, c1] >= OCC_THR:
                                    path_invalid = True
                        except Exception:
                            pass

                    if path_planned is None and goal_cell is not None:
                        path_invalid = True

                    too_soon = (now - float(self._last_plan_t)) < float(REPLAN_PERIOD_S)

                    need_replan = (
                        goal_changed
                        or start_changed
                        or path_invalid
                        or bool(getattr(self, "_force_replan", False))
                    ) and (not too_soon or goal_changed)

                    if need_replan:
                        self._force_replan = False

                        start_cell2 = self.nearest_free_cell(grid, start_cell, max_r=50)
                        goal_cell2 = self.nearest_free_cell(grid, goal_cell, max_r=50)

                        self.nav_state = ""

                        if start_cell2 and goal_cell2:
                            t1 = time.perf_counter()

                            path_cells, dbg = self.planner.plan_smart(
                                grid,
                                start_cell2,
                                goal_cell2,
                                return_debug=True,
                                cell_cost=cell_cost,
                            )

                            dt_plan = time.perf_counter() - t1

                            self._set_loop_dbg("planner_dbg", dbg)

                            if dt_plan > 0.05:
                                self._set_loop_msg(
                                    "planner_timing",
                                    f"path out {dt_plan:.3f}s",
                                )

                            if path_cells is None:
                                self._set_loop_msg("planner", "planner failed")
                            else:
                                if dbg and dbg.get("reason") == "best_cell_fallback":
                                    self._set_loop_msg(
                                        "planner",
                                        f"planner usando best_cell: {dbg.get('best_cell_used')}",
                                    )

                            if path_cells:
                                path_world_new = [
                                    self.tf.cell_to_meters(r, c)
                                    for (r, c) in path_cells
                                ]

                                self.path_world = path_world_new
                                self._planner_ok = True
                                self._planner_fail_streak = 0

                                with self.state_lock:
                                    self.cmd_go_goal = True
                                    self.path_planned = path_cells
                                    self.path_world = path_world_new
                                    self._last_plan_t = now
                                    self._last_goal_cell = goal_cell2
                                    self._last_start_cell = start_cell2
                                    self.goal_cell = goal_cell2

                            else:
                                self._planner_ok = False
                                self._planner_fail_streak += 1

                                with self.state_lock:
                                    self.cmd_go_goal = False
                                    self.path_planned = None
                                    self.nav_state = (
                                        f"No Path - {start_cell2} - {goal_cell2} "
                                        f"- Lidar Quality {q_st:.2f}"
                                    )

                # ==================================================
                # 4.5) Explorer
                # ==================================================
                elif enable_explore and costmap_ok:
                    start_cell = self.tf.meters_to_cell(odo_x, odo_y)
                    start_cell2 = self.nearest_free_cell(grid, start_cell, max_r=50)

                    if start_cell2 is not None:
                        exp = self.explorer.update(
                            grid=grid,
                            pose_xyth=(odo_x, odo_y, odo_th),
                            start_cell=start_cell2,
                            origin_xy=(self.at_dock_pose[0], self.at_dock_pose[1]),
                            resolution_m=self.tf.grid_res_m,
                            cell_cost=cell_cost,
                        )

                        self._set_loop_dbg("explore", {
                            "state": exp.get("state"),
                            "dbg": exp.get("dbg"),
                        })

                        if exp.get("done", False):
                            self._set_loop_msg("explore", "Exploração concluída")
                            self.enable_explore = False

                        else:
                            path_cells = exp.get("path_cells", None)

                            if path_cells:
                                path_world_new = [
                                    self.tf.cell_to_meters(r, c)
                                    for (r, c) in path_cells
                                ]

                                self.path_world = path_world_new
                                self._planner_ok = True
                                self._planner_fail_streak = 0

                                with self.state_lock:
                                    self.cmd_go_goal = True
                                    self.path_planned = path_cells
                                    self.path_world = path_world_new
                                    self._last_plan_t = time.perf_counter()
                                    self._last_start_cell = start_cell2

                                    # Importante: no explorer não use goal_cell2 indefinido
                                    self._last_goal_cell = path_cells[-1]
                                    self.goal_cell = path_cells[-1]

                # ==================================================
                # 4.8) Sem goal
                # ==================================================
                elif goal_cell is None and not enable_explore:
                    self._planner_ok = False
                    self._planner_fail_streak += 1

                    with self.state_lock:
                        if self.status != "joystick":
                            self.cmd_go_goal = False
                            self.path_planned = None
                            self.nav_state = f"No goal or current - Lidar Quality {q_st:.2f}"

                # ==================================================
                # 5) TRACK execução
                # ==================================================
                with self.state_lock:
                    cmd_go_goal = bool(self.cmd_go_goal)
                    path_world = getattr(self, "path_world", None)

                if cmd_go_goal and path_world:
                    navinfo = {
                        "state": "TRACK",
                        "lidar_quality": q_st,
                        "lidar_ok": ok_st,
                        "reject_reason": reason_st,
                        "need_replan": False,
                        "need_clear_dynamic": False,
                        "stationary": stationary,
                    }

                    t1 = time.perf_counter()

                    v_cmps, w_rps, done, navinfo_nav = self.nav.compute_cmd(
                        pose=(odo_x, odo_y, odo_th),
                        path_xy=path_world,
                        sonar_m=sonar_m,
                    )

                    dt_cmd = time.perf_counter() - t1
                    if dt_cmd > 0.03:
                        self._set_loop_msg(
                            "nav_compute",
                            f"compute_cmd lento: {dt_cmd*1000:.1f} ms",
                        )

                    if isinstance(navinfo_nav, dict):
                        navinfo.update(navinfo_nav)

                    self.bump_recovery.note_free_motion(
                        bump_state=bump_state,
                        pose_yaw=odo_th,
                        v_cmd=v_cmps,
                    )

                    v_cmps_final, w_rps_final = self._apply_safety_stack(
                        v_nav=v_cmps,
                        w_nav=w_rps,
                        sonar_m=sonar_m,
                        bump_state=bump_state,
                        pose_yaw=odo_th,
                        navinfo=navinfo,
                    )

                    max_speed_cmps = self.cfg.car.max_speed_cmps
                    max_radratio_rps = self.cfg.car.max_radratio_rps

                    speed_cmd = max(
                        -max_speed_cmps,
                        min(v_cmps_final, max_speed_cmps),
                    )

                    ang_ratio_rps = max(
                        -max_radratio_rps,
                        min(w_rps_final, max_radratio_rps),
                    )

                    with self.state_lock:
                        self.car_speed_cmd_x = speed_cmd
                        self.car_speed_cmd_y = 0.0

                        if self._check_at_dock() and sonar_m > 0.5:
                            self.car_ang_ratio_cmd = 0.0
                        else:
                            self.car_ang_ratio_cmd = ang_ratio_rps

                        self.command_move = True

                        self.nav_state = (
                            f"{navinfo['state']} - Speed {speed_cmd:.0f} "
                            f"Ang {ang_ratio_rps:.2f} - Lidar Quality {q_st:.2f}"
                        )

                    if done:
                        with self.state_lock:
                            self.cmd_go_goal = False
                            self.goal_cell = None
                            self.path_planned = None
                            self.path_world = None
                            self.car_speed_cmd_x = 0.0
                            self.car_speed_cmd_y = 0.0
                            self.car_ang_ratio_cmd = 0.0
                            self.command_move = False
                            self.nav_state = "Done"

                else:
                    with self.state_lock:
                        if (
                            self.status != "joystick"
                            and self.status != "tracking"
                            and self.enable_dockreturn is False
                        ):
                            self.car_speed_cmd_x = 0.0
                            self.car_speed_cmd_y = 0.0
                            self.car_ang_ratio_cmd = 0.0
                            self.command_move = False

                # ==================================================
                # 6) Launch point
                # ==================================================
                if self.path_launch:
                    v_cmps, w_rps, done, navinfo_nav = self.nav.launch_point(
                        pose=(odo_x, odo_y, odo_th),
                        dist=self.target_dist_m,
                        yawtarget=math.radians(self.target_yaw_deg),
                        sonar_m=sonar_m,
                    )

                    max_speed_cmps = self.cfg.car.max_speed_cmps
                    max_radratio_rps = self.cfg.car.max_radratio_rps

                    speed_cmd = max(-max_speed_cmps, min(v_cmps, max_speed_cmps))
                    ang_cmd = max(-max_radratio_rps, min(w_rps, max_radratio_rps))

                    with self.state_lock:
                        self.car_speed_cmd_x = speed_cmd
                        self.car_ang_ratio_cmd = ang_cmd
                        self.car_speed_cmd_y = 0.0
                        self.command_move = True

                    if done:
                        with self.state_lock:
                            self.path_launch = False
                            self.goal_cell = None
                            self.path_planned = None
                            self.path_world = None
                            self.car_speed_cmd_x = 0.0
                            self.car_speed_cmd_y = 0.0
                            self.car_ang_ratio_cmd = 0.0
                            self.command_move = False

                # ==================================================
                # 7) Go to Dock
                # ==================================================
                if (
                    self.perbat is not None
                    and float(getattr(self, "perbat", 100)) < self.cfg.SLAM2.Control.Dock.SOC_return
                    and self.bat_status == "discharging"
                ):
                    self.enable_dockreturn = True

                if self.bumper_rear_center is True or self._check_at_dock():
                    self.enable_dockreturn = False

                if (
                    self.enable_dockreturn
                    and self.bat_status == "discharging"
                    and self.dock_controller.state != "FAIL"
                ):


                    if self.goal_cell is None:
                        if self.dock_controller.state == "IDLE":
                            self.goal_cell = self.tf.meters_to_cell(
                                self.look_at_dock_pose[0],
                                self.look_at_dock_pose[1],
                            )

                            pose_dock = (odo_x, odo_y, odo_th)
                            self.dock_controller.start(
                                pose_dock,
                                self.at_dock_pose,
                                self.look_at_dock_pose,
                            )

                        self.back_cam_enab = True
                        self.dockreturn_action()

                    else:
                        self.back_cam_enab = False

                    self.nav_state = (
                        f" Dock Return - State {self.dock_controller.state} "
                        f"- Lidar Quality {q_st:.2f}"
                    )

                elif self.dock_controller.state != "IDLE":
                    self._set_loop_msg("dock", "STOPOU")
                    self.dock_controller.stop()
                    self.enable_dockreturn = False
                    self.back_cam_enab = False

                # ==================================================
                # 8) Dock enable / charging
                # ==================================================
                self.dock_enable = self.bat_status == "charging"

                if self.dock_enable:
                    with self.state_lock:
                        if self.car_speed_cmd_x < 0:
                            self.car_speed_cmd_x = 0.0
                            self.car_ang_ratio_cmd = 0.0

                        self.nav_state = (
                            f"Dock - XY {self.at_dock_pose[0]:1.2f},"
                            f"{self.at_dock_pose[1]:1.2f} - Ang "
                            f"{math.degrees(self.at_dock_pose[2]):.0f} "
                            f"- Lidar Quality {q_st:.2f}"
                        )

                # ==================================================
                # 9) Joystick
                # ==================================================
                if self.status == "joystick":
                    self.nav_state = (
                        f" joystick - Speed {int(self.car_speed_cmd_x)} "
                        f"- Ang {self.car_ang_ratio_cmd:1.2f} "
                        f"- Lidar Quality {q_st:.0f}"
                    )

                # ==================================================
                # 10) Cliff detect
                # ==================================================
                alarm = None

                if frame_snapshot is not None and lidarscan is not None:
                    try:
                        small = cv2.resize(
                            frame_snapshot,
                            (160, 120),
                            interpolation=cv2.INTER_AREA,
                        )

                        alarm = self.cliffdetect.update(
                            small,
                            sonar_value,
                            lidarscan,
                            ground_snapshot,
                        )

                    except Exception as e:
                        self._set_loop_msg("cliff", f"cliff erro: {repr(e)}")

                if alarm is True and self.enable_dockreturn is False:
                    self._set_loop_msg("cliff", "cliffdetect True")

            except Exception as e:
                self._set_loop_msg("nav_loop", f"erro geral: {repr(e)}")

            # ==================================================
            # Timing
            # ==================================================
            t1 = time.perf_counter()
            frame_ms = (t1 - getattr(self, "_thread_check2", loop_t0)) * 1000.0
            navtime = float(self.cfg.app.threading.Nav) * 1000.0
            delay = max(navtime - frame_ms, 0.0)

            if frame_ms > navtime * ALARME:

                print(f"Mapper frame={mapper_ms:6.1f} ms time={frame_ms:5.1f} ms")
            time.sleep(delay / 1000.0)
            self._thread_check2 = time.perf_counter()
    
    def _i2c_ledcmd_loop(self):
           while not self.stop_flag.is_set():
          
                t0 = time.monotonic()
                if self.perbat:
                    self.update_battery_and_led()
                if time.monotonic() - t0 > 0.3:
                    print("update_battery_and_led",time.monotonic() - t0)
                time.sleep(1)
   
    # ----------------------------
    # Telemetria
    # ----------------------------
    def make_telemetry(self):
        with self.state_lock:
            x, y, th = self.odo_x, self.odo_y, self.odo_theta_deg
            heading = self.heading
            lidar = self.lidarscan
            path = self.path_pts_world[-2000:]
            occ = self.occ_prob
            sonar_cm = self.sonar_value
            ground_infrared = self.ground_infrared
            dist_total = self.dist_total
            status = self.status
            spd_fdb = self.car_speed_fdb
            ang_r_fdb = self.car_ang_ratio_fdb
            frame = self.frame_sel_draw
            det_frame = self.detected_frame
            write_status = self.write_status
            vbat = self.Vbat
            perbat = self.perbat
            # flags do PC
            enable_scan = self.enable_scan
            enable_move = self.enable_move
            enable_explore = self.enable_explore
            enable_dockreturn = self.enable_dockreturn
            enable_mic = self.enable_mic
            enable_beep = self.enable_beep
            path_planned = self.path_planned
            led_color_seted = self.led_color_seted
            bat_status = self.bat_status
            goal_cell =  self.goal_cell
            path_planned = self.path_planned
            bump_state = self.bump_state
            dynamic_map_layer = self.dynamic_map_layer

        telem = {
            "t": time.time(),
            "pose": [x, y, th],
            "sonar_cm": sonar_cm,
            "ground_infrared": ground_infrared,
            "dist_total_m": dist_total,
            "bump_state": bump_state,
            "status": status,
            "speed_fdb": spd_fdb,
            "speed_cmd": self.car_speed_cmd_x,
            "w_fdb": ang_r_fdb,
            "w_cmd": self.car_ang_ratio_cmd,
            "lidar": lidar[::2].tolist() if lidar is not None else [],
            "vbat_v": vbat,
            "perbat": perbat,
            "imu_ax": self.ax,
            "imu_ay": self.ay,
            "imu_gz_dps": self.gyro_z_deg_s,
            "xvf_debug": self._xvf_debug_last,
            "enable_scan": enable_scan,
            "enable_move": enable_move, 
            "enable_explore": enable_explore, 
            "enable_dockreturn": enable_dockreturn,
            "enable_mic": enable_mic, 
            "enable_beep": enable_beep, 
            "led_color_seted" : led_color_seted,
            "bat_status" : bat_status,
            "goal_cell": goal_cell,
            "path_planned": path_planned,
            "path": path,
            "dynamic_map_layer": dynamic_map_layer


        }

        if frame is not None:
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            telem["cam_jpg"] = buf.tobytes() if ok else None
        else:
            telem["cam_jpg"] = None

        if det_frame is not None:
            ok, buf = cv2.imencode(".jpg", det_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            telem["det_jpg"] = buf.tobytes() if ok else None
        else:
            telem["det_jpg"] = None

        if write_status:
            telem["write_status"] = write_status

        now = time.perf_counter()
        if occ is not None and (now - self._last_occ_pub > 0.4):
            
            if self.cfg.lidar.occ_enable:
                occ_u8 = np.clip(occ +1, 0, 2).astype(np.uint8)
            else:
                occ_u8 = np.full((self.tf.grid_h, self.tf.grid_w), -1, dtype=np.int8)
            telem["occ_shape"] = occ_u8.shape
            telem["occ_z"] = zlib.compress(occ_u8.tobytes(), level=3)
          
            self._last_occ_pub = now

        return telem

    def on_calibration_update(self, cfg):
        self.cfg = cfg
        self.lidarmax_m = self.cfg.lidar.lidarmax_m
        self.lidarmin_m = self.cfg.lidar.lidarmin_m

        self.pan_pwm_target = self.cfg.servos.initial.pan
        self.pan = self.cfg.servos.initial.pan
        self.tilt = self.cfg.servos.initial.tilt
        self.board.pwm_servo_set_position(
            self.cfg.servos.duration,
            [[self.cfg.servos.tiltid, self.tilt],
             [self.cfg.servos.panid, self.pan]]
        )

    
        self.kcorrscan = self.cfg.lidar.kcorrscan

        xcfg = cfg.XVF3800
        if self.xvf_reader:
            self.xvf_reader.set_sensitivity_level(xcfg.speak_sensibility)
            self.xvf_reader.set_default_sink_volume(150)
            self.xvf_reader.boost_p2_output_stereo(level=xcfg.speak_sensibility, force_stereo=True)
            
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.cfg.camera.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.cfg.camera.height)
        self.cap.set(cv2.CAP_PROP_FPS, self.cfg.camera.fps)


        audio_cfg = cfg.app.audio
        ok = alsa_set_volume_like_alsamixer(volume_percent=audio_cfg.volume_percent)
        print("[CAL] 🔊 Volume aplicado" if ok else "[CAL] ⚠️ Falha ao ajustar volume")




def main():
    core = RobotCore()
    core.start()

    ctx = zmq.Context.instance()

    pub = ctx.socket(zmq.PUB)
    pub.bind("tcp://*:5556")

    pull = ctx.socket(zmq.PULL)
    pull.bind("tcp://*:5557")
    pull.RCVTIMEO = 0

    print("✅ Robot server ON (PUB 5556 / PULL 5557)")
    if EVOLUTIVE_SYSTEM_AVAILABLE:
        print("🧠 Sistema evolutivo ATIVADO")

    try:
        while not core.shutdown_requested and not core.stop_flag.is_set():
            cmd = None
            try:
                raw = pull.recv()
                cmd = msgpack.unpackb(raw, raw=False)
                
            except zmq.Again:
                cmd = None
            except Exception as e:
                print("[CMD ERR]", e)
                cmd = None

            if cmd:
                core.handle_voice_agent(cmd.get("payload") or {})
               
            telem = core.make_telemetry()
            pub.send(msgpack.packb(telem, use_bin_type=True))

            time.sleep(0.05)

    except KeyboardInterrupt:
        pass
    finally:
        core.close()
        print("🛑 Robot server OFF")


if __name__ == "__main__":
    main()
