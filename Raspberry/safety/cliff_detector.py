# FILE: safety/cliff_detector.py
from dataclasses import dataclass
from typing import Iterable, Optional, Tuple
import math

import numpy as np
try:
    import cv2  # opcional; o módulo funciona mesmo sem OpenCV (pula o score de visão)
except Exception:
    cv2 = None


@dataclass
class CliffDetectorConfig:
    # --- IR (valores normalizados 0..1; se vierem 0..4095, normalizo automaticamente) ---
    ir_high_is_ground: bool = True           # True: valor alto = chão presente. False: invertido.
    ir_present_thr: float = 0.55             # acima disso (ou abaixo, se invertido) = chão "seguro"
    ir_absent_thr: float = 0.40              # abaixo disso (ou acima, se invertido) = "sem chão"
    ir_front_weight: float = 0.7             # peso dos IR dianteiros vs traseiros

    # --- Sonar (frontal, em metros) ---
    sonar_near_m: float = 0.10               # muito próximo => não é degrau
    sonar_far_m: float = 2.00                # muito distante => pode ser vão/queda à frente

    # --- LiDAR (mínimo à frente, em metros) ---
    lidar_near_m: float = 0.1               # obstáculo muito próximo -> não é degrau
    lidar_far_m: float = 2.00                # “nada por perto” à frente -> pode ser vão

    # --- Visão (rodapé do frame) ---
    use_vision: bool = True                  # se cv2 indisponível, é ignorado automaticamente
    roi_height_frac: float = 0.22            # fração inferior do frame (rodapé)
    canny1: int = 80
    canny2: int = 160
    hough_min_len_frac: float = 0.30         # linhas retas mínimas (fração da largura)
    hough_gap_px: int = 12
    horiz_max_slope_deg: float = 10.0        # tolerância p/ linha “horizontal”

    # --- Fusão / decisão ---
    w_ir: float = 0.55
    w_sonar: float = 0.20
    w_lidar: float = 0.15
    w_vision: float = 0.10                   # só conta se use_vision e cv2 estiverem OK

    trig_high: float = 0.60                  # limiar para disparar degrau/escada
    trig_low: float = 0.40                   # limiar para “desarmar” (histerese)
    min_trigger_frames: int = 2              # consecutivos acima de trig_high
    min_clear_frames: int = 3                # consecutivos abaixo de trig_low


class CliffDetector:
    """
    update(frame, sonar_m, lidar_m, ir4) -> bool
    Retorna True quando detecta degrau/escada (risco de queda) e False quando livre.
    """
    def __init__(self, cfg: CliffDetectorConfig = CliffDetectorConfig()):
        self.cfg = cfg
        self._hazard = False
        self._up_cnt = 0
        self._down_cnt = 0

    # --------- API principal ----------
    def update(self,
               frame: Optional[np.ndarray],
               sonar_m: Optional[float],
               lidar_m: Optional[float],
               ir4: Iterable[Optional[float]]) -> bool:
        ir4 = tuple(ir4)
        score_ir = self._score_ir(ir4)
        score_sonar = self._score_sonar(sonar_m)
        score_lidar = self._score_lidar(lidar_m)
        score_vision = self._score_vision(frame) if self.cfg.use_vision and cv2 is not None and frame is not None else 0.0

        # Normaliza pesos se visão estiver desligada
        w_ir, w_sonar, w_lidar, w_vis = self.cfg.w_ir, self.cfg.w_sonar, self.cfg.w_lidar, (self.cfg.w_vision if (self.cfg.use_vision and cv2 is not None and frame is not None) else 0.0)
        w_sum = max(1e-6, w_ir + w_sonar + w_lidar + w_vis)
        w_ir, w_sonar, w_lidar, w_vis = w_ir / w_sum, w_sonar / w_sum, w_lidar / w_sum, w_vis / w_sum

        fused = (w_ir * score_ir +
                 w_sonar * score_sonar +
                 w_lidar * score_lidar +
                 w_vis * score_vision)

        # Histerese com contagem de quadros consecutivos
        if not self._hazard:
            if fused >= self.cfg.trig_high:
                self._up_cnt += 1
                if self._up_cnt >= self.cfg.min_trigger_frames:
                    self._hazard = True
                    self._down_cnt = 0
            else:
                self._up_cnt = 0
        else:
            if fused <= self.cfg.trig_low:
                self._down_cnt += 1
                if self._down_cnt >= self.cfg.min_clear_frames:
                    self._hazard = False
                    self._up_cnt = 0
            else:
                self._down_cnt = 0

        return self._hazard

    # --------- Scorers individuais ----------
    def _score_ir(self, ir4: Tuple[Optional[float], Optional[float], Optional[float], Optional[float]]) -> float:
        """
        Esperado: (FL, FR, RL, RR). Aceita:
         - booleanos 0/1, analógico 0..1, ou 0..4095 (auto-normaliza).
        Saída: 0.0 (chão seguro) .. 1.0 (cliff provável)
        """
        def norm_one(v: Optional[float]) -> float:
            if v is None: return np.nan
            try:
                x = float(v)
            except Exception:
                return np.nan
            if x > 2.0:     # assume 0..4095
                x = max(0.0, min(4095.0, x)) / 4095.0
            else:
                x = max(0.0, min(1.0, x))
            return x

        vals = [norm_one(v) for v in ir4]
        # Se valores são 0/1 e high_is_ground=False, inverte
        if self.cfg.ir_high_is_ground:
            ground_prob = [self._interp01(x, self.cfg.ir_absent_thr, self.cfg.ir_present_thr) for x in vals]
        else:
            # se “alto = buraco”, inverte o mapeamento
            ground_prob = [self._interp01(1.0 - x, self.cfg.ir_absent_thr, self.cfg.ir_present_thr) for x in vals]

        # Média ponderada: dianteiros mais importantes
        front = [ground_prob[0], ground_prob[1]]
        rear  = [ground_prob[2], ground_prob[3]]
        pg_front = np.nanmean(front) if len(front) else np.nan
        pg_rear  = np.nanmean(rear)  if len(rear)  else np.nan

        # se todos NaN, retorna neutro
        if np.isnan(pg_front) and np.isnan(pg_rear):
            return 0.5

        pg_front = 0.0 if np.isnan(pg_front) else pg_front
        pg_rear  = 0.0 if np.isnan(pg_rear)  else pg_rear

        pg = self.cfg.ir_front_weight * pg_front + (1.0 - self.cfg.ir_front_weight) * pg_rear  # prob. de chão
        cliff_prob = 1.0 - pg
        return float(max(0.0, min(1.0, cliff_prob)))

    def _score_sonar(self, d: Optional[float]) -> float:
        if d is None:
            return 0.5

        d = np.asarray(d)

        if not np.all(np.isfinite(d)):
            return 0.5

        d = float(max(0.0, d))
        if d <= self.cfg.sonar_near_m: return 0.0
        if d >= self.cfg.sonar_far_m:  return 1.0
        return (d - self.cfg.sonar_near_m) / (self.cfg.sonar_far_m - self.cfg.sonar_near_m)

    def _score_lidar(self, d: Optional[float]) -> float:
        if d is None:
            return 0.5

        d = np.asarray(d)

        if not np.all(np.isfinite(d)):
            return 0.5
        if isinstance(d, np.ndarray):
            d = float(np.min(d))  # pega o obstáculo mais próximo
        d = max(0.0, d)
        if d <= self.cfg.lidar_near_m: return 0.0
        if d >= self.cfg.lidar_far_m:  return 1.0
        return (d - self.cfg.lidar_near_m) / (self.cfg.lidar_far_m - self.cfg.lidar_near_m)

    def _score_vision(self, frame: np.ndarray) -> float:
        """
        Procura evidência de “borda de piso” na faixa inferior do frame (linhas horizontais fortes).
        Retorna 0..1 (1 = maior chance de degrau/queda).
        """
        if cv2 is None:
            return 0.0
        try:
            h, w = frame.shape[:2]
            y0 = int(max(0, h * (1.0 - self.cfg.roi_height_frac)))
            roi = frame[y0:h, :]
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi.copy()
            edges = cv2.Canny(gray, self.cfg.canny1, self.cfg.canny2)

            lines = cv2.HoughLinesP(edges, 1, np.pi/180.0, threshold=80,
                                    minLineLength=int(w * self.cfg.hough_min_len_frac),
                                    maxLineGap=self.cfg.hough_gap_px)
            if lines is None:
                # sem linha forte -> use densidade de bordas como proxy leve
                dens = float(np.mean(edges > 0))
                # em muitos pisos texturizados, dens alta = chão presente (=> baixo risco)
                return float(max(0.0, min(1.0, 1.0 - dens)))
            # conta linhas aproximadamente horizontais
            horiz = 0
            for l in lines:
                x1, y1, x2, y2 = l[0]
                dy = (y2 - y1)
                dx = (x2 - x1 + 1e-6)
                ang = math.degrees(math.atan2(dy, dx))
                if abs(ang) <= self.cfg.horiz_max_slope_deg:
                    horiz += 1
            # mais linhas horizontais fortes perto do rodapé -> borda do piso -> risco ↑
            return float(max(0.0, min(1.0, horiz / 3.0)))
        except Exception:
            return 0.0

    # --------- util ---------
    @staticmethod
    def _interp01(x: float, lo: float, hi: float) -> float:
        """Mapeia x para [0..1] onde lo->0 e hi->1 (clamp e tolera NaN)."""
        if x is None or not np.isfinite(x):
            return float("nan")
        if hi == lo:
            return 0.0
        t = (x - lo) / (hi - lo)
        return float(max(0.0, min(1.0, t)))


# --------- wrapper simples, stateless (sem histerese) ---------
def detect_step_or_stair(frame, sonar_m, lidar_m, ir4) -> bool:
    """
    Versão rápida (sem memória/histerese). Retorna True = risco de degrau/queda.
    Dica: prefira usar a classe CliffDetector para robustez.
    """
    det = CliffDetector(CliffDetectorConfig(min_trigger_frames=1, min_clear_frames=1))
    return det.update(frame, sonar_m, lidar_m, ir4)
