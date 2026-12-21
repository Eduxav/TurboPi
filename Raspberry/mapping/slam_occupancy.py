#!/usr/bin/env python3
# coding: utf-8
"""
Simple log-odds occupancy grid mapper for 2D lidar + sonar fusion.
- Grid in meters with fixed resolution
- Inverse sensor model with raytracing (Bresenham)
- Inflation by N cells
- Sonar time-in / time-out hysteresis (in meters)
"""
from dataclasses import dataclass
import numpy as np
import math
from typing import List, Tuple, Optional

FREE_L = -0.7
OCC_L  = +0.9
CLAMP_MIN, CLAMP_MAX = -8.0, +8.0

@dataclass
class GridSpec:
    res_m: float = 0.05          # 5 cm
    size_xy_m: Tuple[float,float] = (8.0, 8.0)  # width x height meters
    origin_xy_m: Tuple[float,float] = (0.0, 0.0) # world of cell (0,0) in meters

class OccupancyGridLogOdds:
    def __init__(self, spec: GridSpec, inflate_cells:int = 1):
        self.spec = spec
        H = int(round(spec.size_xy_m[1] / spec.res_m))
        W = int(round(spec.size_xy_m[0] / spec.res_m))
        self.lo = np.zeros((H, W), dtype=np.float32)
        self.inflate_cells = int(inflate_cells)

    # ------------ coords ------------
    def world_to_cell(self, x_m:float, y_m:float) -> Optional[Tuple[int,int]]:

        rows, cols = self.lo.shape

        c = int(cols/2 + math.floor(x_m /  self.spec.res_m))
        r = int(rows/2 - 1 - math.floor(y_m /  self.spec.res_m))

        # clamp dentro do grid
        r = max(0, min(rows - 1, r))
        c = max(0, min(cols - 1, c))
        return r, c
           

    def cell_to_world(self, i:int, j:int) -> Tuple[float,float]:
        x = (j + 0.5) * self.spec.res_m + self.spec.origin_xy_m[0]
        y = (-1*i - 0.5) * self.spec.res_m - self.spec.origin_xy_m[1]
       

        return (x,y)

    # ------------ updates ------------
    def _bresenham(self, i0,j0, i1,j1):
        """Integer grid traversal from (i0,j0) to (i1,j1) inclusive."""
        di = abs(i1 - i0)
        dj = abs(j1 - j0)
        si = 1 if i0 < i1 else -1
        sj = 1 if j0 < j1 else -1
        err = dj - di
        i, j = i0, j0
        H,W = self.lo.shape
        while True:
            if 0 <= i < H and 0 <= j < W:
                yield (i,j)
            if i == i1 and j == j1:
                break
            e2 = 2 * err
            if e2 > -di:
                err -= di
                j += sj
            if e2 < dj:
                err += dj
                i += si

    def integrate_lidar(self,
                        pose_xytheta: Tuple[float, float, float],
                        scan: List[Tuple[float, float]],
                        max_range_m: float = 6.0,
                        min_range_m: float = 0.01):
        """
        pose_xytheta: (x,y,theta_deg) em world
        scan: lista de (angle_deg_in_robot_frame, range_m)
        """
        x, y, th_deg = pose_xytheta
        th = math.radians(th_deg)
        origin = self.world_to_cell(x, y)
        if origin is None:
            return
        oi, oj = origin

        for a_deg, r in scan:
            if not (min_range_m <= r <= max_range_m):
                continue

            # ângulo em radianos (pode somar th se quiser ângulo absoluto)
            a = math.radians(a_deg % 360.0)

            # endpoint em world (como já fazia)
            ex = x + r * math.cos(a)
            ey = y + r * math.sin(a)

            cell_end = self.world_to_cell(ex, ey)
            if cell_end is None:
                continue
            ei, ej = cell_end

            # free cells ao longo do raio (exceto última)
            first = True
            for (ci, cj) in self._bresenham(oi, oj, ei, ej):
                if first:
                    first = False
                    continue
                if (ci, cj) == (ei, ej):
                    break
                # só soma log-odds, sem clip aqui
                self.lo[ci, cj] += FREE_L

            # célula de hit como ocupada
            self.lo[ei, ej] += OCC_L

        # agora sim, clipeia TODO o grid UMA vez
        np.clip(self.lo, CLAMP_MIN, CLAMP_MAX, out=self.lo)

        # inflar obstáculo: não faça toda vez se estiver pesado
        if self.inflate_cells > 0:
            self._inflate_once(self.inflate_cells)

    def integrate_sonar(self, pose_xytheta:Tuple[float,float,float],
                        dist_m: Optional[float], fov_half_deg: float = 10.0,
                        dmax_m: float = 2.0):
        """Sonar cone: frees within cone up to d, marks a short occupied slice at the end."""
        if dist_m is None or not (0.05 <= dist_m <= dmax_m):
            return
        x,y,th_deg = pose_xytheta
        oi, oj = self.world_to_cell(x, y) or (None, None)
        if oi is None:
            return
        # Sweep angles
        th = math.radians(th_deg)
        for delta in np.linspace(-fov_half_deg, +fov_half_deg, num=20):
            a = math.radians(delta)
            ex = x + dist_m * math.cos(a + th)
            ey = y + dist_m * math.sin(a + th)
            end = self.world_to_cell(ex, ey)
            if end is None:
                continue
            ei, ej = end
            first = True
            for (ci,cj) in self._bresenham(oi,oj, ei,ej):
                if first:
                    first = False
                    continue
                if (ci,cj) == (ei,ej):
                    break
                self.lo[ci,cj] = np.clip(self.lo[ci,cj] + FREE_L*0.7, CLAMP_MIN, CLAMP_MAX)
            # end slice marked as occ
            self.lo[ei,ej] = np.clip(self.lo[ei,ej] + OCC_L*0.5, CLAMP_MIN, CLAMP_MAX)
    
    def integrate_lidar_sonar(self,
                              pose_xytheta,
                              scan=None,
                              sonar_dist_m=None,
                              # lidar
                              lidar_max_range_m=6.0,
                              lidar_min_range_m=0.00,
                              # sonar
                              sonar_fov_half_deg=10.0,
                              sonar_dmax_m=2.0,
                              sonar_num_rays=20):
        """
        Integra LIDAR + SONAR com prioridade de obstáculo:
          - Se LIDAR ou SONAR detectarem obstáculo numa célula, ela é tratada como ocupada.
          - FREE não limpa célula que foi hit neste step.
          - Se ambos detectarem o mesmo hit, LIDAR prevalece (peso maior).
        """

        x, y, th_deg = pose_xytheta
        origin = self.world_to_cell(x, y)
        if origin is None:
            return
        oi, oj = origin
        self.lo[oi, oj] = min(self.lo[oi, oj], FREE_L * 4)  # por exemplo, mais negativo ainda

        # -------- normaliza scan SEM truthiness ambígua --------
        if scan is None:
            scan_list = []
        else:
            # se vier np.ndarray (Nx2), converte pra lista de tuplas
            try:
                import numpy as np
                if isinstance(scan, np.ndarray):
                    scan_list = scan.tolist()
                else:
                    scan_list = list(scan)
            except Exception:
                scan_list = list(scan)

        # garante formato (a_deg, r_m)
        # se tiver lixo, ignora silenciosamente
        clean_scan = []
        for it in scan_list:
            try:
                a_deg, r = it
                clean_scan.append( (float(a_deg), float(r)) )
            except Exception:
                continue

        # -------------------------
        # FASE 1: coletar HIT cells deste step
        # -------------------------
        occ_hits = {}  # (i,j) -> weight (max por prioridade)

        # hits do LIDAR (prioridade alta)
        for a_deg, r in clean_scan:
            if not (lidar_min_range_m <= r <= lidar_max_range_m):
                continue

            a = math.radians(a_deg % 360.0)
            ex = x + r * math.cos(a)
            ey = y + r * math.sin(a)

            end = self.world_to_cell(ex, ey)
            if end is None:
                continue

            occ_hits[end] = max(occ_hits.get(end, float("-inf")), OCC_L)

        # hits do SONAR (prioridade menor)
        if sonar_dist_m is not None and (0.05 <= sonar_dist_m <= sonar_dmax_m):
            th = math.radians(th_deg)
            for delta in np.linspace(-sonar_fov_half_deg, +sonar_fov_half_deg, num=sonar_num_rays):
                a = math.radians(delta)
                ex = x + sonar_dist_m * math.cos(a + th)
                ey = y + sonar_dist_m * math.sin(a + th)
                end = self.world_to_cell(ex, ey)
                if end is None:
                    continue

                occ_hits[end] = max(occ_hits.get(end, float("-inf")), OCC_L * 0.5)

        # -------------------------
        # FASE 2: aplicar FREE pulando hits
        # -------------------------

        # FREE do LIDAR ao longo dos raios
        for a_deg, r in clean_scan:
            if not (lidar_min_range_m <= r <= lidar_max_range_m):
                continue

            a = math.radians(a_deg % 360.0)
            ex = x + r * math.cos(a)
            ey = y + r * math.sin(a)
            end = self.world_to_cell(ex, ey)
            if end is None:
                continue
            ei, ej = end

            first = True
            for (ci, cj) in self._bresenham(oi, oj, ei, ej):
                if first:
                    first = False
                    continue
                if (ci, cj) == (ei, ej):
                    break
                if (ci, cj) in occ_hits:
                    continue
                self.lo[ci, cj] += FREE_L

        # FREE do SONAR dentro do cone
        if sonar_dist_m is not None and (0.05 <= sonar_dist_m <= sonar_dmax_m):
            th = math.radians(th_deg)
            for delta in np.linspace(-sonar_fov_half_deg, +sonar_fov_half_deg, num=sonar_num_rays):
                a = math.radians(delta)
                ex = x + sonar_dist_m * math.cos(a + th)
                ey = y + sonar_dist_m * math.sin(a + th)
                end = self.world_to_cell(ex, ey)
                if end is None:
                    continue
                ei, ej = end

                first = True
                for (ci, cj) in self._bresenham(oi, oj, ei, ej):
                    if first:
                        first = False
                        continue
                    if (ci, cj) == (ei, ej):
                        break
                    if (ci, cj) in occ_hits:
                        continue
                    self.lo[ci, cj] += FREE_L * 0.7

        # -------------------------
        # FASE 3: aplicar OCC por último
        # -------------------------
        for (ci, cj), w in occ_hits.items():
            self.lo[ci, cj] += w

        np.clip(self.lo, CLAMP_MIN, CLAMP_MAX, out=self.lo)

        if self.inflate_cells > 0:
            self._inflate_once(self.inflate_cells)

    def _inflate_once(self, r:int=1):
        H,W = self.lo.shape
        occ = self.lo > 0.0
        if not occ.any():
            return
        from scipy.ndimage import maximum_filter
        dil = maximum_filter(occ.astype(np.uint8), size=2*r+1, mode='nearest')
        # push border as slightly occupied
        self.lo[dil.astype(bool)] = np.maximum(self.lo[dil.astype(bool)], 0.1)

    def to_prob(self) -> np.ndarray:
        """Return occupancy in [0,1]."""
        return 1.0 - 1.0/(1.0 + np.exp(self.lo))

    def save_numpy(self, path:str):
        np.save(path, self.to_prob())
