import math
import cv2
import numpy as np
from pupil_apriltags import Detector


# -----------------------------
# Helpers
# -----------------------------
def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot_x(a: float) -> np.ndarray:
    ca, sa = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0],
                     [0, ca, -sa],
                     [0, sa,  ca]], dtype=np.float32)


def rot_y(a: float) -> np.ndarray:
    ca, sa = math.cos(a), math.sin(a)
    return np.array([[ ca, 0, sa],
                     [  0, 1,  0],
                     [-sa, 0, ca]], dtype=np.float32)


def rot_z(a: float) -> np.ndarray:
    ca, sa = math.cos(a), math.sin(a)
    return np.array([[ca, -sa, 0],
                     [sa,  ca, 0],
                     [ 0,   0, 1]], dtype=np.float32)


# -----------------------------
# Detector
# -----------------------------
class AprilTagDockDetector:
    """
    AprilTag detector com retorno COERENTE para controle de DOCK:
      - distance_m
      - lateral_error_m (esquerda +)
      - yaw_error_rad   (CCW +)

    PROPOSTAS IMPLEMENTADAS (todas dentro da classe):

    1) BBOX CORRETO:
       - corners é (x,y). bbox_xyxy agora é (minx,miny,maxx,maxy) de verdade.

    2) "TRAPÉZIO" (quadrilátero):
       - retorna corners_px para você desenhar cv2.polylines() e ver inclinação real.

    3) MEDIÇÃO MAIS COERENTE DE YAW/LAT (3 modos selecionáveis):
       yaw_mode:
         - "bearing_rb": yaw = atan2(y_left, x_fwd) a partir da posição no frame do robô (via R_cr @ pose_t).
         - "pixel":      yaw = atan2(u - cx, fx) (super estável). Lat = x_fwd * tan(yaw).
         - "hybrid":     yaw = blend(pixel, bearing_rb) para robustez (padrão recomendado).

       lat_mode:
         - "pos_rb": usa y_left vindo de p_rb
         - "from_yaw": usa y_left = x_fwd * tan(yaw) (coerente com yaw)

    4) OFFSETS (latcorr/yawcorr) viraram BIAS opcionais:
       - por padrão bias = 0 e você pode:
         a) setar manualmente via set_bias()
         b) habilitar auto_calib para aprender bias quando tag estiver centralizada.

    5) ESPELHAMENTO (flip) opcional:
       - Se sua imagem está espelhada (cv2.flip(frame,1)) em algum lugar,
         ative image_is_mirrored=True e a classe corrige o sinal do yaw pixel automaticamente.
         (E também do x_cam se você optar por usar pose_t diretamente.)

    Convenções:
      - Frame câmera (OpenCV):
          x_cam: direita
          y_cam: baixo
          z_cam: frente
      - Frame robô:
          x_rb: frente
          y_rb: esquerda
          z_rb: cima
      - Mapeamento base (câmera alinhada olhando pra frente):
          x_rb =  z_cam
          y_rb = -x_cam
          z_rb = -y_cam
    """

    def __init__(
        self,
        tag_size_m: float,
        fx: float, fy: float, cx: float, cy: float,
        tag_id: int = 0,
        family: str = "tag36h11",
        ema_alpha: float = 0.4,

        # Extrínsecos: posição da câmera no robô (m)
        cam_pos_rb: tuple[float, float, float] = (0.0, 0.0, 0.0),

        # Rotação fixa de montagem (rad): yaw/pitch/roll (fudge fino)
        cam_mount_yaw: float = 0.0,
        cam_mount_pitch: float = 0.0,
        cam_mount_roll: float = 0.0,

        # Servo pan/tilt sinais
        pan_sign: float = 1.0,
        tilt_sign: float = 1.0,

        # Se sua imagem está espelhada em algum ponto do pipeline
        image_is_mirrored: bool = False,

        # Modos de medição (recomendado: yaw_mode="hybrid", lat_mode="from_yaw")
        yaw_mode: str = "hybrid",      # "bearing_rb" | "pixel" | "hybrid"
        lat_mode: str = "pos_rb",    # "pos_rb" | "from_yaw"
        hybrid_w_pixel: float = 0.7,   # peso do yaw pixel no modo hybrid (0..1)

        # Filtro de yaw (EMA angular)
        filter_yaw: bool = True,

        # Auto calib de bias quando tag centraliza
        auto_calib: bool = False,
        auto_calib_px_gate: float = 10.0,   # px
        auto_calib_yaw_gate: float = 0.10,  # rad
        auto_calib_lr: float = 0.05,        # taxa de aprendizagem do bias
    ):
        self.tag_size_m = float(tag_size_m)
        self.camera_params = (float(fx), float(fy), float(cx), float(cy))
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx_cam = float(cx)
        self.cy_cam = float(cy)

        self.tag_id = int(tag_id)
        self.ema_alpha = float(ema_alpha)
        self.detector = Detector(families=family)

        self.cam_pos_rb = np.array(cam_pos_rb, dtype=np.float32).reshape(3)

        # Rotação fixa de montagem
        self.R_mount = rot_z(float(cam_mount_yaw)) @ rot_y(float(cam_mount_pitch)) @ rot_x(float(cam_mount_roll))

        self.pan_sign = float(pan_sign)
        self.tilt_sign = float(tilt_sign)
        self.image_is_mirrored = bool(image_is_mirrored)

        self.yaw_mode = str(yaw_mode)
        self.lat_mode = str(lat_mode)
        self.hybrid_w_pixel = float(hybrid_w_pixel)

        self.filter_yaw = bool(filter_yaw)

        self.auto_calib = bool(auto_calib)
        self.auto_calib_px_gate = float(auto_calib_px_gate)
        self.auto_calib_yaw_gate = float(auto_calib_yaw_gate)
        self.auto_calib_lr = float(auto_calib_lr)

        # Bias (substitui latcorr/yawcorr fixos)
        self.lat_bias_m = 0.0
        self.yaw_bias_rad = 0.0

        # filtros
        self._dist_f = None
        self._lat_f = None
        self._yaw_f = None

    # -----------------------------
    # Public helpers
    # -----------------------------
    def set_bias(self, lat_bias_m: float | None = None, yaw_bias_rad: float | None = None):
        if lat_bias_m is not None:
            self.lat_bias_m = float(lat_bias_m)
        if yaw_bias_rad is not None:
            self.yaw_bias_rad = float(yaw_bias_rad)

    def reset_filters(self):
        self._dist_f = None
        self._lat_f = None
        self._yaw_f = None

    # -----------------------------
    # Internals
    # -----------------------------
    def _ema(self, old, new):
        if old is None:
            return new
        a = self.ema_alpha
        return a * new + (1 - a) * old

    def _ema_angle(self, old, new):
        if old is None:
            return new
        a = self.ema_alpha
        d = wrap_pi(new - old)
        return wrap_pi(old + a * d)

    def _R_cam_to_robot(self, pan_rad: float, tilt_rad: float) -> np.ndarray:
        """
        p_rb = R_cr @ p_cam + cam_pos_rb
        """

        # Base mapping OpenCV(cam)->robô quando alinhado
        # x_rb =  z_cam
        # y_rb = -x_cam
        # z_rb = -y_cam
        R_base = np.array([[0,  0,  1],
                           [-1, 0,  0],
                           [0, -1,  0]], dtype=np.float32)

        # montagem (fudge)
        R_base = self.R_mount @ R_base

        # pan/tilt
        pan = self.pan_sign * float(pan_rad)
        tilt = self.tilt_sign * float(tilt_rad)

        # PAN em torno de z do robô
        R_pan = rot_z(pan)

        # TILT: seu servo tilt geralmente é pitch da câmera.
        # Aqui mantemos sua escolha (rot_x(-tilt)).
        # Se seu tilt estiver "estranho", experimente rot_y(tilt) em vez disso.
        R_tilt = rot_x(-tilt)

        R_cr = (R_pan @ R_tilt) @ R_base
        return R_cr

    def _yaw_from_pixel(self, u: float) -> float:
        """
        yaw (no frame da câmera) a partir de deslocamento horizontal em pixels.
        Nota: se a imagem estiver espelhada, o sinal inverte.
        """
        du = float(u - self.cx_cam)
        yaw = math.atan2(du, self.fx)  # rad
        if self.image_is_mirrored:
            yaw = -yaw
        return wrap_pi(yaw)

    def _auto_calibrate_bias(self, ex_px: float, yaw_meas: float, y_lat_meas: float):
        """
        Aprende bias quando a tag está bem centralizada (ex_px~0) e yaw pequeno.
        """
        if not self.auto_calib:
            return
        print("ex_px",ex_px)

        if abs(ex_px) <= self.auto_calib_px_gate and abs(yaw_meas) <= self.auto_calib_yaw_gate:
            lr = self.auto_calib_lr
            print("lr",lr)
            # Queremos que, quando centralizado, yaw final seja 0 e lat final seja 0:
            # yaw_final = yaw_meas + yaw_bias -> 0 => yaw_bias -> -yaw_meas
            # lat_final = y_lat_meas + lat_bias -> 0 => lat_bias -> -y_lat_meas
            self.yaw_bias_rad = (1 - lr) * self.yaw_bias_rad + lr * (-yaw_meas)
            self.lat_bias_m = (1 - lr) * self.lat_bias_m + lr * (-y_lat_meas)

    # -----------------------------
    # Main
    # -----------------------------
    def preprocess_for_tag(self,frame):
        if len(frame.shape) == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        else:
            gray = frame.copy()

        gray = cv2.GaussianBlur(gray, (3, 3), 0)

        clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        gray = clahe.apply(gray)

        gray[gray > 245] = 245
        return gray
    def process(self, frame_bgr):
        if frame_bgr is None:
            return self._empty()

        h, w = frame_bgr.shape[:2]
        gray = self.preprocess_for_tag(frame_bgr)
        results = self.detector.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=self.camera_params,
            tag_size=self.tag_size_m
        )

        # Câmera traseira fixa: sem pan/tilt
        R_cr = self._R_cam_to_robot(0.0, 0.0)

        for r in results:
            if r.tag_id != self.tag_id:
                continue

            t_cam = np.array(r.pose_t, dtype=np.float32).reshape(3)
            R_tag_cam = np.array(r.pose_R, dtype=np.float32)

            corners = np.array(r.corners, dtype=np.float32).reshape(4, 2)

            u = float(np.mean(corners[:, 0]))
            v = float(np.mean(corners[:, 1]))
            ex_px = u - (w * 0.5) + 150
            ey_px = v - (h * 0.5)

            minx = int(np.min(corners[:, 0]))
            miny = int(np.min(corners[:, 1]))
            maxx = int(np.max(corners[:, 0]))
            maxy = int(np.max(corners[:, 1]))

            area = float(cv2.contourArea(corners))

            p_rb = (R_cr @ t_cam) + self.cam_pos_rb
            x_fwd = float(p_rb[0])
            y_left_pos = float(p_rb[1])
            z_up = float(p_rb[2])

            dist_xy = float(math.hypot(x_fwd, y_left_pos))
            yaw_bearing_rb = wrap_pi(math.atan2(y_left_pos, x_fwd))
            yaw_pixel = self._yaw_from_pixel(u)

            if self.yaw_mode == "bearing_rb":
                yaw_meas = yaw_bearing_rb
            elif self.yaw_mode == "pixel":
                yaw_meas = yaw_pixel
            elif self.yaw_mode == "hybrid":
                wp = max(0.0, min(1.0, self.hybrid_w_pixel))
                yaw_meas = wrap_pi(yaw_bearing_rb + wp * wrap_pi(yaw_pixel - yaw_bearing_rb))
            else:
                yaw_meas = yaw_bearing_rb

            if self.lat_mode == "pos_rb":
                y_lat_meas = y_left_pos
            elif self.lat_mode == "from_yaw":
                y_lat_meas = float(x_fwd * math.tan(yaw_meas)) if abs(x_fwd) > 1e-6 else 0.0
            else:
                y_lat_meas = y_left_pos

            self._auto_calibrate_bias(
                ex_px=ex_px,
                yaw_meas=yaw_meas,
                y_lat_meas=y_lat_meas
            )

            y_lat = y_lat_meas + self.lat_bias_m
            yaw = wrap_pi(yaw_meas + self.yaw_bias_rad)

            self._dist_f = self._ema(self._dist_f, dist_xy)
            self._lat_f = self._ema(self._lat_f, y_lat)

            if self.filter_yaw:
                self._yaw_f = self._ema_angle(self._yaw_f, yaw)
            else:
                self._yaw_f = yaw

            tag_yaw_cam = float(np.arctan2(R_tag_cam[1, 0], R_tag_cam[0, 0]))
            tag_yaw_cam = wrap_pi(tag_yaw_cam)

            return {
                "detected": True,

                "distance_m": self._dist_f,
                "lateral_error_m": self._lat_f,
                "yaw_error_rad": self._yaw_f,

                "x_fwd_m": x_fwd,
                "y_left_pos_m": y_left_pos,
                "y_left_meas_m": y_lat_meas,
                "z_up_m": z_up,

                "yaw_bearing_rb_rad": yaw_bearing_rb,
                "yaw_pixel_rad": yaw_pixel,
                "yaw_meas_rad": yaw_meas,

                "lat_bias_m": self.lat_bias_m,
                "yaw_bias_rad": self.yaw_bias_rad,

                "tag_yaw_cam_rad": tag_yaw_cam,
                "center_px": (u, v),
                "error_px": (ex_px, ey_px),
                "area_px2": area,

                "bbox_xyxy": (minx, miny, maxx, maxy),
                "corners_px": corners,
            }

        return self._empty()
 
    def _empty(self):
        return {
            "detected": False,
            "distance_m": None,
            "lateral_error_m": None,
            "yaw_error_rad": None,

            "x_fwd_m": None,
            "y_left_pos_m": None,
            "y_left_meas_m": None,
            "z_up_m": None,

            "yaw_bearing_rb_rad": None,
            "yaw_pixel_rad": None,
            "yaw_meas_rad": None,

            "lat_bias_m": self.lat_bias_m,
            "yaw_bias_rad": self.yaw_bias_rad,

            "tag_yaw_cam_rad": None,
            "center_px": None,
            "error_px": None,
            "area_px2": None,
            "bbox_xyxy": None,
            "corners_px": None,
        }
