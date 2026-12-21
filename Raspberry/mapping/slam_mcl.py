
#!/usr/bin/env python3
# coding: utf-8
"""
Lightweight Monte Carlo Localization for 2D occupancy grids.
- Particles in (x,y,theta)
- Motion update from v_fwd and yaw_rate
- Measurement update using likelihood field (precomputed distance transform)
"""
from dataclasses import dataclass
import numpy as np
import math
from typing import Tuple, List

@dataclass
class MCLConfig:
    n_particles: int = 400
    trans_noise: float = 0.02   # m per step
    rot_noise: float = 1.0      # deg per step
    z_sigma: float = 0.15       # meters (likelihood field)

class MCL:
    def __init__(self, grid_prob: np.ndarray, grid_res_m: float, origin_xy_m: Tuple[float,float], cfg: MCLConfig = MCLConfig()):
        self.cfg = cfg
        self.res = float(grid_res_m)
        self.origin = origin_xy_m
        H, W = grid_prob.shape
        # Likelihood field = distance to nearest occupied cell
        from scipy.ndimage import distance_transform_edt
        occ = grid_prob >= 0.5
        self.dist_field = distance_transform_edt(~occ) * self.res
        self.grid_prob = grid_prob
        self.H, self.W = H, W
        # Particles uniform
        self.p = np.empty((cfg.n_particles, 3), dtype=np.float32)
        self.p[:,0] = np.random.uniform(0, W*self.res, size=cfg.n_particles) + self.origin[0]
        self.p[:,1] = np.random.uniform(0, H*self.res, size=cfg.n_particles) + self.origin[1]
        self.p[:,2] = np.random.uniform(0, 360, size=cfg.n_particles).astype(np.float32)
        self.w = np.ones(cfg.n_particles, dtype=np.float32) / cfg.n_particles

    def _world_to_cell(self, x_m:float, y_m:float):
        j = int((x_m - self.origin[0]) / self.res)
        i = int((y_m - self.origin[1]) / self.res)
        if 0 <= i < self.H and 0 <= j < self.W:
            return (i,j)
        return None

    def motion_update(self, v_fwd_mps: float, yaw_rate_dps: float, dt: float):
        if dt <= 0: return
        # noise
        trans_n = np.random.normal(0, self.cfg.trans_noise, size=self.p.shape[0])
        rot_n = np.random.normal(0, self.cfg.rot_noise, size=self.p.shape[0])
        # update
        theta = np.deg2rad(self.p[:,2])
        dx = (v_fwd_mps*dt + trans_n) * np.cos(theta)
        dy = (v_fwd_mps*dt + trans_n) * np.sin(theta)
        dth = (yaw_rate_dps*dt + rot_n)
        self.p[:,0] += dx
        self.p[:,1] += dy
        self.p[:,2] = (self.p[:,2] + dth) % 360.0

    def measurement_update(self, scan: List[Tuple[float,float]], max_range_m: float = 6.0, step: int = 6):
        if len(scan) == 0: return
        # sample every 'step' beams for speed
        rays = scan[::max(1,step)]
        sigma2 = self.cfg.z_sigma**2
        w = np.zeros_like(self.w)
        for idx in range(self.p.shape[0]):
            x, y, th = self.p[idx]
            th_rad = math.radians(th)
            q = 1.0
            for a_deg, r in rays:
                if not (0.05 <= r <= max_range_m): 
                    continue
                a = math.radians(a_deg)
                ex = x + r * math.cos(th_rad + a)
                ey = y + r * math.sin(th_rad + a)
                cell = self._world_to_cell(ex, ey)
                if cell is None:
                    continue
                di, dj = cell
                d = self.dist_field[di, dj]
                q *= math.exp(-(d*d)/(2*sigma2)) + 1e-9
            w[idx] = q
        s = w.sum()
        if s <= 0:
            self.w[:] = 1.0/len(self.w)
        else:
            self.w = w / s
        self._resample_systematic()

    def estimate(self):
        # weighted average (theta with sin/cos)
        c = np.cos(np.deg2rad(self.p[:,2]))
        s = np.sin(np.deg2rad(self.p[:,2]))
        th = math.degrees(math.atan2((self.w*s).sum(), (self.w*c).sum())) % 360.0
        x  = (self.w*self.p[:,0]).sum()
        y  = (self.w*self.p[:,1]).sum()
        return (x,y,th)

    def _resample_systematic(self):
        N = len(self.w)
        positions = (np.arange(N) + np.random.uniform()) / N
        indexes = np.zeros(N, 'i')
        cumulative_sum = np.cumsum(self.w)
        i, j = 0, 0
        while i < N:
            if positions[i] < cumulative_sum[j]:
                indexes[i] = j
                i += 1
            else:
                j += 1
        self.p = self.p[indexes]
        self.w = np.ones(N, dtype=np.float32)/N
