import math
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Set, Tuple

import numpy as np

CellRC = Tuple[int, int]


@dataclass
class ExploreConfig:
    min_frontier_size: int = 8
    max_frontier_targets: int = 12
    frontier_pick_radius_m: float = 0.35
    goal_reached_dist_m: float = 0.25
    blacklist_radius_cells: int = 6
    target_timeout_s: float = 12.0
    retry_same_target_max: int = 2
    unknown_is_frontier_value: int = -1   # ajuste se seu grid usar outro valor
    free_value: int = 0
    occ_nonfree_threshold: int = 1        # tudo != 0 livre passa como não-livre
    use_path_distance_score: bool = True
    info_gain_weight: float = 1.0
    dist_weight: float = 1.0
    heading_weight: float = 0.2


@dataclass
class FrontierCandidate:
    cells: List[CellRC]
    centroid_rc: CellRC
    target_rc: CellRC
    size: int
    info_gain: float
    path_len_cells: Optional[int] = None
    score: float = -1e9


class FrontierExplorer:
    """
    Explorador baseado em fronteiras para SLAM2.

    Responsabilidades:
      - detectar fronteiras (livre vizinho de desconhecido)
      - agrupar fronteiras
      - escolher melhor alvo
      - pedir path ao planner
      - fazer fallback para outro alvo se travar
    """

    def __init__(self, planner, cfg: Optional[ExploreConfig] = None):
        self.planner = planner
        self.cfg = cfg or ExploreConfig()

        self.state: str = "IDLE"
        self.current_target: Optional[CellRC] = None
        self.current_frontier: Optional[FrontierCandidate] = None
        self.current_path: Optional[List[CellRC]] = None

        self.target_start_ts: float = 0.0
        self.target_retry_count: int = 0

        self.blacklist: Set[CellRC] = set()
        self.rejected_targets: Dict[CellRC, float] = {}

        self.last_debug: Dict[str, Any] = {}

    # ------------------------------------------------------------
    # helpers
    # ------------------------------------------------------------
    @staticmethod
    def _inb(r: int, c: int, H: int, W: int) -> bool:
        return 0 <= r < H and 0 <= c < W

    @staticmethod
    def _neighbors8(r: int, c: int):
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                yield r + dr, c + dc

    @staticmethod
    def _neighbors4(r: int, c: int):
        yield r - 1, c
        yield r + 1, c
        yield r, c - 1
        yield r, c + 1

    @staticmethod
    def _dist_cells(a: CellRC, b: CellRC) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    @staticmethod
    def _angle_wrap(a: float) -> float:
        while a > math.pi:
            a -= 2.0 * math.pi
        while a < -math.pi:
            a += 2.0 * math.pi
        return a

    # ------------------------------------------------------------
    # conversões
    # ------------------------------------------------------------
    def world_to_cell(self, x_m: float, y_m: float, origin_xy: Tuple[float, float], resolution_m: float) -> CellRC:
        ox, oy = origin_xy
        c = int((x_m - ox) / resolution_m)
        r = int((y_m - oy) / resolution_m)
        return (r, c)

    def cell_to_world(self, rc: CellRC, origin_xy: Tuple[float, float], resolution_m: float) -> Tuple[float, float]:
        ox, oy = origin_xy
        r, c = rc
        x = ox + (c + 0.5) * resolution_m
        y = oy + (r + 0.5) * resolution_m
        return x, y

    # ------------------------------------------------------------
    # fronteiras
    # ------------------------------------------------------------
    def detect_frontier_cells(self, grid: np.ndarray) -> np.ndarray:
        """
        Retorna máscara uint8 com 1 nas células de fronteira.
        Convenção esperada:
          livre = 0
          desconhecido = cfg.unknown_is_frontier_value
          ocupado = != livre e != desconhecido
        """
        H, W = grid.shape
        free_val = self.cfg.free_value
        unk_val = self.cfg.unknown_is_frontier_value

        frontier = np.zeros((H, W), dtype=np.uint8)

        free_mask = (grid == free_val)
        unk_mask = (grid == unk_val)

        # livre com algum vizinho desconhecido
        for r in range(1, H - 1):
            rowf = free_mask[r]
            for c in range(1, W - 1):
                if not rowf[c]:
                    continue
                has_unknown = False
                for rr, cc in self._neighbors8(r, c):
                    if unk_mask[rr, cc]:
                        has_unknown = True
                        break
                if has_unknown:
                    frontier[r, c] = 1

        return frontier

    def cluster_frontiers(self, frontier_mask: np.ndarray) -> List[List[CellRC]]:
        H, W = frontier_mask.shape
        visited = np.zeros_like(frontier_mask, dtype=np.uint8)
        clusters: List[List[CellRC]] = []

        for r in range(H):
            for c in range(W):
                if frontier_mask[r, c] == 0 or visited[r, c]:
                    continue

                q = [(r, c)]
                visited[r, c] = 1
                comp: List[CellRC] = []

                while q:
                    rr, cc = q.pop()
                    comp.append((rr, cc))

                    for nr, nc in self._neighbors8(rr, cc):
                        if not self._inb(nr, nc, H, W):
                            continue
                        if visited[nr, nc]:
                            continue
                        if frontier_mask[nr, nc] == 0:
                            continue
                        visited[nr, nc] = 1
                        q.append((nr, nc))

                if len(comp) >= self.cfg.min_frontier_size:
                    clusters.append(comp)

        return clusters

    def _cluster_centroid(self, cells: List[CellRC]) -> CellRC:
        arr = np.asarray(cells, dtype=np.float32)
        r = int(np.mean(arr[:, 0]))
        c = int(np.mean(arr[:, 1]))
        return (r, c)

    def _pick_target_in_cluster(self, cells: List[CellRC], centroid: CellRC) -> CellRC:
        """
        Escolhe a célula do cluster mais próxima do centroide.
        """
        best = cells[0]
        best_d = 1e9
        for rc in cells:
            d = self._dist_cells(rc, centroid)
            if d < best_d:
                best_d = d
                best = rc
        return best

    def build_frontier_candidates(self, grid: np.ndarray) -> List[FrontierCandidate]:
        frontier_mask = self.detect_frontier_cells(grid)
        clusters = self.cluster_frontiers(frontier_mask)

        out: List[FrontierCandidate] = []
        for comp in clusters:
            centroid = self._cluster_centroid(comp)
            target = self._pick_target_in_cluster(comp, centroid)
            cand = FrontierCandidate(
                cells=comp,
                centroid_rc=centroid,
                target_rc=target,
                size=len(comp),
                info_gain=float(len(comp)),
            )
            out.append(cand)

        out.sort(key=lambda x: x.size, reverse=True)
        return out[: self.cfg.max_frontier_targets]

    # ------------------------------------------------------------
    # blacklist / rejeição
    # ------------------------------------------------------------
    def _is_blacklisted(self, rc: CellRC) -> bool:
        if rc in self.blacklist:
            return True
        if rc in self.rejected_targets:
            return True
        return False

    def blacklist_target(self, rc: CellRC):
        rad = int(self.cfg.blacklist_radius_cells)
        rr, cc = rc
        for r in range(rr - rad, rr + rad + 1):
            for c in range(cc - rad, cc + rad + 1):
                if self._dist_cells((r, c), rc) <= rad:
                    self.blacklist.add((r, c))

    # ------------------------------------------------------------
    # scoring
    # ------------------------------------------------------------
    def score_candidates(
        self,
        candidates: List[FrontierCandidate],
        start_cell: CellRC,
        pose_xyth: Tuple[float, float, float],
        origin_xy: Tuple[float, float],
        resolution_m: float,
        grid: np.ndarray,
        cell_cost: Optional[np.ndarray] = None,
    ) -> List[FrontierCandidate]:
        x, y, th = pose_xyth

        scored: List[FrontierCandidate] = []
        for cand in candidates:
            if self._is_blacklisted(cand.target_rc):
                continue

            # distância simples
            d_cells = self._dist_cells(start_cell, cand.target_rc)

            # heading score
            tx, ty = self.cell_to_world(cand.target_rc, origin_xy, resolution_m)
            ang = math.atan2(ty - y, tx - x)
            dang = abs(self._angle_wrap(ang - th))

            score = (
                self.cfg.info_gain_weight * cand.info_gain
                - self.cfg.dist_weight * d_cells
                - self.cfg.heading_weight * dang
            )

            # opcional: tentar path para avaliar custo real
            if self.cfg.use_path_distance_score:
                path, dbg = self.planner.plan_smart(
                    grid,
                    start_cell,
                    cand.target_rc,
                    return_debug=True,
                    cell_cost=cell_cost,
                )
                if path is None:
                    continue
                cand.path_len_cells = len(path)
                score -= 0.35 * len(path)

            cand.score = float(score)
            scored.append(cand)

        scored.sort(key=lambda c: c.score, reverse=True)
        return scored

    # ------------------------------------------------------------
    # escolha do alvo
    # ------------------------------------------------------------
    def choose_target(
        self,
        grid: np.ndarray,
        start_cell: CellRC,
        pose_xyth: Tuple[float, float, float],
        origin_xy: Tuple[float, float],
        resolution_m: float,
        cell_cost: Optional[np.ndarray] = None,
    ) -> Tuple[Optional[CellRC], Dict[str, Any]]:
        dbg: Dict[str, Any] = {}

        candidates = self.build_frontier_candidates(grid)
        dbg["n_candidates_raw"] = len(candidates)

        if not candidates:
            dbg["reason"] = "no_frontiers"
            return None, dbg

        scored = self.score_candidates(
            candidates,
            start_cell,
            pose_xyth,
            origin_xy,
            resolution_m,
            grid,
            cell_cost=cell_cost,
        )
        dbg["n_candidates_scored"] = len(scored)

        if not scored:
            dbg["reason"] = "no_reachable_frontiers"
            return None, dbg

        best = scored[0]
        dbg["reason"] = "ok"
        dbg["best_target"] = best.target_rc
        dbg["best_score"] = best.score
        dbg["best_size"] = best.size
        dbg["best_path_len_cells"] = best.path_len_cells
        return best.target_rc, dbg

    # ------------------------------------------------------------
    # execução de exploração
    # ------------------------------------------------------------
    def start(self):
        self.state = "PICK_FRONTIER"
        self.current_target = None
        self.current_frontier = None
        self.current_path = None
        self.target_retry_count = 0
        self.target_start_ts = 0.0
        self.last_debug = {}

    def stop(self):
        self.state = "IDLE"
        self.current_target = None
        self.current_frontier = None
        self.current_path = None

    def update(
        self,
        *,
        grid: np.ndarray,
        pose_xyth: Tuple[float, float, float],
        start_cell: CellRC,
        origin_xy: Tuple[float, float],
        resolution_m: float,
        cell_cost: Optional[np.ndarray] = None,
    ) -> Dict[str, Any]:
        """
        Retorna um dicionário com:
          - state
          - target_cell
          - path_cells
          - done
          - dbg
        """
        now = time.perf_counter()
        dbg: Dict[str, Any] = {}

        if self.state == "IDLE":
            self.start()

        if self.state == "PICK_FRONTIER":
            target, dsel = self.choose_target(
                grid,
                start_cell,
                pose_xyth,
                origin_xy,
                resolution_m,
                cell_cost=cell_cost,
            )
            dbg["select"] = dsel

            if target is None:
                self.state = "DONE"
                self.last_debug = dbg
                return {
                    "state": self.state,
                    "target_cell": None,
                    "path_cells": None,
                    "done": True,
                    "dbg": dbg,
                }

            self.current_target = target
            self.target_start_ts = now
            self.state = "PLAN_TO_FRONTIER"

        if self.state == "PLAN_TO_FRONTIER":
            path, dplan = self.planner.plan_smart(
                grid,
                start_cell,
                self.current_target,
                return_debug=True,
                cell_cost=cell_cost,
            )
            dbg["plan"] = dplan

            if path is None:
                if self.current_target is not None:
                    self.blacklist_target(self.current_target)
                self.current_target = None
                self.state = "PICK_FRONTIER"
                self.last_debug = dbg
                return {
                    "state": self.state,
                    "target_cell": None,
                    "path_cells": None,
                    "done": False,
                    "dbg": dbg,
                }

            self.current_path = path
            self.state = "GOING_TO_FRONTIER"

        if self.state == "GOING_TO_FRONTIER":
            tx, ty = self.cell_to_world(self.current_target, origin_xy, resolution_m)
            x, y, _ = pose_xyth
            dist_m = math.hypot(tx - x, ty - y)

            dbg["target_dist_m"] = dist_m
            dbg["target_cell"] = self.current_target

            if dist_m <= self.cfg.goal_reached_dist_m:
                self.state = "GOAL_REACHED"

            elif (now - self.target_start_ts) > self.cfg.target_timeout_s:
                self.target_retry_count += 1
                if self.target_retry_count >= self.cfg.retry_same_target_max:
                    if self.current_target is not None:
                        self.blacklist_target(self.current_target)
                self.current_target = None
                self.current_path = None
                self.state = "PICK_FRONTIER"

            self.last_debug = dbg
            return {
                "state": self.state,
                "target_cell": self.current_target,
                "path_cells": self.current_path,
                "done": False,
                "dbg": dbg,
            }

        if self.state == "GOAL_REACHED":
            self.current_target = None
            self.current_path = None
            self.target_retry_count = 0
            self.state = "PICK_FRONTIER"
            self.last_debug = dbg
            return {
                "state": self.state,
                "target_cell": None,
                "path_cells": None,
                "done": False,
                "dbg": dbg,
            }

        if self.state == "DONE":
            self.last_debug = dbg
            return {
                "state": self.state,
                "target_cell": None,
                "path_cells": None,
                "done": True,
                "dbg": dbg,
            }

        self.last_debug = dbg
        return {
            "state": self.state,
            "target_cell": self.current_target,
            "path_cells": self.current_path,
            "done": False,
            "dbg": dbg,
        }
