import heapq
import math,time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple
from app_config import calconfig
cfg = calconfig.load_config()
import numpy as np

CellRC = Tuple[int, int]  # (r, c)


@dataclass
class AStarOptions:
    allow_diagonal: bool = True
    corner_cutting: bool = True

    # A* base
    use_weighted_a_star: bool = True
    w_heur: float = 1.05

    # suavização do bruto
    turn_penalty: float = 0.10

    # prefere centro do corredor
    use_cell_cost: bool = True
    w_cost: float = 0.2

    # desempate
    tie_breaker: float = 1e-3

    # pós-processamento
    post_smooth: bool = True
    los_check: bool = True

    # -------- NOVOS PARÂMETROS HIERÁRQUICOS --------
    use_hierarchical: bool = True
    coarse_factor: int = 2                 # 2 => 10 cm se grid fino = 5 cm
    corridor_radius: int = 8               # em células do grid fino
    max_expand: int = 400000
    max_expand_coarse: int = 120000
    max_expand_fine: int = 250000

    # se quiser comportamento diferente entre coarse/fine
    coarse_w_heur: float = 1.15
    fine_w_heur: float = 1.05
    coarse_turn_penalty: float = 0.05
    fine_turn_penalty: float = 0.12


class AStarPlanner:
    """
    Grid: 0 livre, !=0 bloqueado
    start/goal: (r,c)

    Melhorias:
      - plan(): A* base original
      - plan_with_mask(): A* restringido por corredor
      - plan_hierarchical(): coarse + corridor + fine + fallback
    """

    def __init__(self):
        self.opts = cfg.planner
        calconfig.subscribe(self)

        s2 = math.sqrt(2.0)
        self._steps4 = [(-1, 0, 1.0), (+1, 0, 1.0), (0, -1, 1.0), (0, +1, 1.0)]
        self._steps8 = self._steps4 + [
            (-1, -1, s2), (-1, +1, s2), (+1, -1, s2), (+1, +1, s2)
        ]

    # ------------------------------------------------------------
    # Utilidades
    # ------------------------------------------------------------
    @staticmethod
    def _inb(r: int, c: int, H: int, W: int) -> bool:
        return 0 <= r < H and 0 <= c < W

    @staticmethod
    def _heuristic_octile(a: CellRC, b: CellRC) -> float:
        dr = abs(a[0] - b[0])
        dc = abs(a[1] - b[1])
        D = 1.0
        D2 = 1.41421356237
        return D * (dr + dc) + (D2 - 2.0 * D) * min(dr, dc)

    @staticmethod
    def _dir_code(dr: int, dc: int) -> int:
        if dr == 0 and dc == 0:
            return 0
        drn = -1 if dr < 0 else (1 if dr > 0 else 0)
        dcn = -1 if dc < 0 else (1 if dc > 0 else 0)
        if drn == -1 and dcn == -1: return 1
        if drn == -1 and dcn ==  0: return 2
        if drn == -1 and dcn ==  1: return 3
        if drn ==  0 and dcn == -1: return 4
        if drn ==  0 and dcn ==  1: return 5
        if drn ==  1 and dcn == -1: return 6
        if drn ==  1 and dcn ==  0: return 7
        return 8

    @staticmethod
    def _cleanup_path_colinear(path: List[CellRC]) -> List[CellRC]:
        if len(path) <= 2:
            return path

        out = [path[0]]
        pr, pc = path[0]
        r1, c1 = path[1]
        dr0 = r1 - pr
        dc0 = c1 - pc
        dr0 = -1 if dr0 < 0 else (1 if dr0 > 0 else 0)
        dc0 = -1 if dc0 < 0 else (1 if dc0 > 0 else 0)

        for i in range(2, len(path)):
            r2, c2 = path[i]
            dr1 = r2 - r1
            dc1 = c2 - c1
            dr1 = -1 if dr1 < 0 else (1 if dr1 > 0 else 0)
            dc1 = -1 if dc1 < 0 else (1 if dc1 > 0 else 0)
            if dr1 != dr0 or dc1 != dc0:
                out.append((r1, c1))
                dr0, dc0 = dr1, dc1
            r1, c1 = r2, c2

        out.append(path[-1])
        return out

    @staticmethod
    def _line_of_sight_supercover(grid: np.ndarray, a: CellRC, b: CellRC) -> bool:
        (r0, c0) = a
        (r1, c1) = b
        dr = r1 - r0
        dc = c1 - c0
        ar = abs(dr)
        ac = abs(dc)
        sr = 1 if dr > 0 else -1
        sc = 1 if dc > 0 else -1

        r, c = r0, c0

        if grid[r, c] != 0 or grid[r1, c1] != 0:
            return False

        if ac == 0 and ar == 0:
            return True

        if ac >= ar:
            err = ac // 2
            for _ in range(ac):
                c += sc
                err -= ar
                if err < 0:
                    rr = r + sr
                    if rr < 0 or rr >= grid.shape[0] or c < 0 or c >= grid.shape[1]:
                        return False
                    if grid[rr, c] != 0:
                        return False
                    r += sr
                    err += ac
                if r < 0 or r >= grid.shape[0] or c < 0 or c >= grid.shape[1]:
                    return False
                if grid[r, c] != 0:
                    return False
        else:
            err = ar // 2
            for _ in range(ar):
                r += sr
                err -= ac
                if err < 0:
                    cc = c + sc
                    if r < 0 or r >= grid.shape[0] or cc < 0 or cc >= grid.shape[1]:
                        return False
                    if grid[r, cc] != 0:
                        return False
                    c += sc
                    err += ar
                if r < 0 or r >= grid.shape[0] or c < 0 or c >= grid.shape[1]:
                    return False
                if grid[r, c] != 0:
                    return False
        return True

    def _string_pull(self, grid: np.ndarray, path: List[CellRC]) -> List[CellRC]:
        if len(path) <= 2:
            return path
        out = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1:
                if self._line_of_sight_supercover(grid, path[i], path[j]):
                    break
                j -= 1
            out.append(path[j])
            i = j
        return out

    # ------------------------------------------------------------
    # Novas utilidades do planner hierárquico
    # ------------------------------------------------------------
    def _opt(self, name: str, default):
        return getattr(self.opts, name, default)

    def _downsample_blocked(self, grid: np.ndarray, factor: int) -> np.ndarray:
        """
        Downsample binário rápido:
          0 = livre
          1 = bloqueado

        Regra conservadora:
          se qualquer célula do bloco estiver bloqueada, o bloco vira bloqueado.

        Observação:
          corta a sobra da borda para ganhar velocidade.
        """
        H, W = grid.shape
        H2 = H // factor
        W2 = W // factor

        if H2 <= 0 or W2 <= 0:
            return (grid != 0).astype(np.uint8)

        g = grid[:H2 * factor, :W2 * factor]
        g = (g != 0).astype(np.uint8)
        g = g.reshape(H2, factor, W2, factor)

        out = g.max(axis=(1, 3)).astype(np.uint8)
        return out
   
    def _downsample_cost(
        self,
        cell_cost: Optional[np.ndarray],
        factor: int,
        shape_hw: Tuple[int, int]
    ) -> Optional[np.ndarray]:
        if cell_cost is None:
            return None

        H2, W2 = shape_hw
        out = np.ones((H2, W2), dtype=np.float32)
        H, W = cell_cost.shape

        for r2 in range(H2):
            r0 = r2 * factor
            r1 = min(r0 + factor, H)
            for c2 in range(W2):
                c0 = c2 * factor
                c1 = min(c0 + factor, W)
                block = cell_cost[r0:r1, c0:c1]
                vals = block[np.isfinite(block)]
                out[r2, c2] = float(np.mean(vals)) if vals.size else 1.0

        return out

    @staticmethod
    def _to_coarse(cell: CellRC, factor: int) -> CellRC:
        return (cell[0] // factor, cell[1] // factor)

    @staticmethod
    def _coarse_to_fine_center(cell: CellRC, factor: int) -> CellRC:
        return (cell[0] * factor + factor // 2, cell[1] * factor + factor // 2)

    def _raster_line(self, a: CellRC, b: CellRC) -> List[CellRC]:
        r0, c0 = a
        r1, c1 = b
        pts = []

        dr = abs(r1 - r0)
        dc = abs(c1 - c0)
        sr = 1 if r0 < r1 else -1
        sc = 1 if c0 < c1 else -1

        err = dr - dc
        r, c = r0, c0

        while True:
            pts.append((r, c))
            if r == r1 and c == c1:
                break
            e2 = 2 * err
            if e2 > -dc:
                err -= dc
                r += sr
            if e2 < dr:
                err += dr
                c += sc

        return pts

    def _build_corridor_mask(
        self,
        fine_shape: Tuple[int, int],
        coarse_path: List[CellRC],
        factor: int,
        radius: int,
    ) -> np.ndarray:
        H, W = fine_shape
        mask = np.zeros((H, W), dtype=np.uint8)

        if not coarse_path:
            return mask

        pts = [self._coarse_to_fine_center(p, factor) for p in coarse_path]

        for i in range(len(pts) - 1):
            a = pts[i]
            b = pts[i + 1]
            seg = self._raster_line(a, b)

            for r, c in seg:
                r0 = max(0, r - radius)
                r1 = min(H, r + radius + 1)
                c0 = max(0, c - radius)
                c1 = min(W, c + radius + 1)
                mask[r0:r1, c0:c1] = 1

        for r, c in pts:
            r0 = max(0, r - radius)
            r1 = min(H, r + radius + 1)
            c0 = max(0, c - radius)
            c1 = min(W, c + radius + 1)
            mask[r0:r1, c0:c1] = 1

        return mask

    # ------------------------------------------------------------
    # Núcleo interno genérico
    # ------------------------------------------------------------
    def _plan_impl(
        self,
        grid: np.ndarray,
        start: CellRC,
        goal: CellRC,
        *,
        max_expand: int,
        return_debug: bool,
        cell_cost: Optional[np.ndarray],
        allowed_mask: Optional[np.ndarray] = None,
        override_w_heur: Optional[float] = None,
        override_turn_penalty: Optional[float] = None,
    ):
        opts = self.opts
        best_h = float("inf")
        best_cell = None

        grid = np.asarray(grid)
        H, W = grid.shape
        min_r = H
        max_r = 0
        min_c = W
        max_c = 0

        sr, sc = int(start[0]), int(start[1])
        gr, gc = int(goal[0]), int(goal[1])

        if not self._inb(sr, sc, H, W) or not self._inb(gr, gc, H, W):
            return (None, {"reason": "out_of_bounds"}) if return_debug else None

        if grid[sr, sc] != 0 or grid[gr, gc] != 0:
            return (None, {"reason": "start_or_goal_blocked"}) if return_debug else None

        if allowed_mask is not None:
            if allowed_mask.shape != grid.shape:
                return (None, {"reason": "allowed_mask_shape_mismatch"}) if return_debug else None
            if allowed_mask[sr, sc] == 0 or allowed_mask[gr, gc] == 0:
                return (None, {"reason": "start_or_goal_outside_mask"}) if return_debug else None

        if (sr, sc) == (gr, gc):
            p = [(sr, sc)]
            return (p, {"expanded": 0, "heap_max": 1, "reason": "ok"}) if return_debug else p

        ccost = None
        if self._opt("use_cell_cost", True) and cell_cost is not None and self._opt("w_cost", 0.2) > 0.0:
            cc = np.asarray(cell_cost, dtype=np.float32)
            if cc.shape == (H, W):
                ccost = cc

        steps = self._steps8 if self._opt("allow_diagonal", True) else self._steps4

        use_weighted = self._opt("use_weighted_a_star", True)
        w_heur = float(self._opt("w_heur", 1.05) if override_w_heur is None else override_w_heur)
        turn_penalty = float(self._opt("turn_penalty", 0.10) if override_turn_penalty is None else override_turn_penalty)
        tie_breaker = float(self._opt("tie_breaker", 1e-3))
        w_cost = float(self._opt("w_cost", 0.2))

        INF = np.float32(1e9)
        g = np.full((H, W), INF, dtype=np.float32)
        g[sr, sc] = 0.0

        came_r = np.full((H, W), -1, dtype=np.int32)
        came_c = np.full((H, W), -1, dtype=np.int32)
        came_dir = np.zeros((H, W), dtype=np.uint8)
        closed = np.zeros((H, W), dtype=np.uint8)

        open_heap: List[Tuple[float, float, int, int]] = []
        h0 = self._heuristic_octile((sr, sc), (gr, gc))
        f0 = (w_heur * h0) if use_weighted else h0
        f0 += tie_breaker * h0
        heapq.heappush(open_heap, (float(f0), 0.0, sr, sc))

        expanded = 0
        heap_max = 1
        dbg: Dict[str, int | float | str] = {
            "skip_oob": 0,
            "skip_closed": 0,
            "skip_blocked": 0,
            "skip_corner": 0,
            "skip_mask": 0,
            "relax": 0
        }

        while open_heap and expanded < max_expand:
            f, gcurr, r, c = heapq.heappop(open_heap)

            if closed[r, c]:
                continue

            closed[r, c] = 1
            expanded += 1

            h_now = self._heuristic_octile((r, c), (gr, gc))
            if h_now < best_h:
                best_h = h_now
                best_cell = (r, c)

            min_r = min(min_r, r)
            max_r = max(max_r, r)
            min_c = min(min_c, c)
            max_c = max(max_c, c)

            if (r, c) == (gr, gc):
                path = [(r, c)]
                while not (r == sr and c == sc):
                    pr = int(came_r[r, c])
                    pc = int(came_c[r, c])
                    if pr < 0:
                        break
                    r, c = pr, pc
                    path.append((r, c))
                path.reverse()

                if self._opt("post_smooth", True):
                    path = self._cleanup_path_colinear(path)
                    if self._opt("los_check", True):
                        path = self._string_pull(grid, path)

                info = {
                    "expanded": expanded,
                    "heap_max": heap_max,
                    "reason": "ok",
                    "w_heur_used": w_heur,
                    "turn_penalty_used": turn_penalty,
                    **dbg
                }
                return (path, info) if return_debug else path

            if gcurr > float(g[r, c]) + 1e-6:
                continue

            prev_dir = int(came_dir[r, c])

            for dr, dc, w in steps:
                rr = r + dr
                cc = c + dc

                if rr < 0 or rr >= H or cc < 0 or cc >= W:
                    dbg["skip_oob"] += 1
                    continue
                if closed[rr, cc]:
                    dbg["skip_closed"] += 1
                    continue
                if grid[rr, cc] != 0:
                    dbg["skip_blocked"] += 1
                    continue
                if allowed_mask is not None and allowed_mask[rr, cc] == 0:
                    dbg["skip_mask"] += 1
                    continue

                if self._opt("allow_diagonal", True) and (dr != 0 and dc != 0) and (not self._opt("corner_cutting", True)):
                    if grid[r, cc] != 0 or grid[rr, c] != 0:
                        dbg["skip_corner"] += 1
                        continue

                step_cost = w

                if turn_penalty > 0.0:
                    ndir = self._dir_code(dr, dc)
                    if prev_dir != 0 and ndir != prev_dir:
                        step_cost += turn_penalty

                if ccost is not None:
                    v = float(ccost[rr, cc])
                    if not (v > 0.0) or math.isinf(v) or math.isnan(v):
                        v = 1.0
                    step_cost *= (1.0 + w_cost * (v - 1.0))

                ng = gcurr + step_cost
                if ng + 1e-6 < float(g[rr, cc]):
                    g[rr, cc] = np.float32(ng)
                    came_r[rr, cc] = r
                    came_c[rr, cc] = c
                    came_dir[rr, cc] = self._dir_code(dr, dc)

                    h = self._heuristic_octile((rr, cc), (gr, gc))
                    wh = (w_heur * h) if use_weighted else h
                    nf = ng + wh + tie_breaker * h
                    heapq.heappush(open_heap, (float(nf), float(ng), rr, cc))
                    dbg["relax"] += 1

            if len(open_heap) > heap_max:
                heap_max = len(open_heap)

        free_neighbors = 0
        for dr, dc, _ in steps:
            rr = gr + dr
            cc = gc + dc
            if 0 <= rr < H and 0 <= cc < W and grid[rr, cc] == 0:
                free_neighbors += 1

        reachable = int(closed.sum())

        reason = (
            "no_path_open_empty"
            if not open_heap
            else ("max_expand_reached" if expanded >= max_expand else "stopped_unknown")
        )

        info = {
            "expanded": expanded,
            "heap_max": heap_max,
            "reason": reason,
            "reachable_nodes": reachable,
            "total_free": int((grid == 0).sum()),
            "best_h": best_h,
            "best_cell": best_cell,
            "bbox": (min_r, max_r, min_c, max_c),
            "goal_free_neighbors": free_neighbors,
            "w_heur_used": w_heur,
            "turn_penalty_used": turn_penalty,
            **dbg
        }
        return (None, info) if return_debug else None

    # ------------------------------------------------------------
    # Planner base original
    # ------------------------------------------------------------
    def plan(
        self,
        grid: np.ndarray,
        start: CellRC,
        goal: CellRC,
        *,
        max_expand: Optional[int] = None,
        return_debug: bool = False,
        cell_cost: Optional[np.ndarray] = None,
    ):
        if max_expand is None:
            max_expand = int(self._opt("max_expand", 400000))

        return self._plan_impl(
            grid,
            start,
            goal,
            max_expand=max_expand,
            return_debug=return_debug,
            cell_cost=cell_cost,
            allowed_mask=None,
            override_w_heur=None,
            override_turn_penalty=None,
        )

    # ------------------------------------------------------------
    # Planner com máscara de corredor
    # ------------------------------------------------------------
    def plan_with_mask(
        self,
        grid: np.ndarray,
        start: CellRC,
        goal: CellRC,
        *,
        allowed_mask: Optional[np.ndarray] = None,
        max_expand: Optional[int] = None,
        return_debug: bool = False,
        cell_cost: Optional[np.ndarray] = None,
        override_w_heur: Optional[float] = None,
        override_turn_penalty: Optional[float] = None,
    ):
        if max_expand is None:
            max_expand = int(self._opt("max_expand_fine", 250000))

        return self._plan_impl(
            grid,
            start,
            goal,
            max_expand=max_expand,
            return_debug=return_debug,
            cell_cost=cell_cost,
            allowed_mask=allowed_mask,
            override_w_heur=override_w_heur,
            override_turn_penalty=override_turn_penalty,
        )

    # ------------------------------------------------------------
    # Planner hierárquico
    # ------------------------------------------------------------
    def plan_hierarchical(
        self,
        grid: np.ndarray,
        start: CellRC,
        goal: CellRC,
        *,
        coarse_factor: Optional[int] = None,
        corridor_radius: Optional[int] = None,
        max_expand_coarse: Optional[int] = None,
        max_expand_fine: Optional[int] = None,
        return_debug: bool = False,
        cell_cost: Optional[np.ndarray] = None,
    ):
        import time

        t_total0 = time.perf_counter()
        timing = {}

        grid = np.asarray(grid)
        H, W = grid.shape

        sr, sc = int(start[0]), int(start[1])
        gr, gc = int(goal[0]), int(goal[1])

        # ------------------------------------------------------------
        # 0) validação inicial
        # ------------------------------------------------------------
        t0 = time.perf_counter()

        if not self._inb(sr, sc, H, W) or not self._inb(gr, gc, H, W):
            timing["validate"] = time.perf_counter() - t0
            timing["total"] = time.perf_counter() - t_total0
            info = {
                "reason": "out_of_bounds",
                "timing": timing,
            }
            return (None, info) if return_debug else None

        if grid[sr, sc] != 0 or grid[gr, gc] != 0:
            timing["validate"] = time.perf_counter() - t0
            timing["total"] = time.perf_counter() - t_total0
            info = {
                "reason": "start_or_goal_blocked",
                "start_value": int(grid[sr, sc]),
                "goal_value": int(grid[gr, gc]),
                "timing": timing,
            }
            return (None, info) if return_debug else None

        coarse_factor = int(self._opt("coarse_factor", 2) if coarse_factor is None else coarse_factor)
        corridor_radius = int(self._opt("corridor_radius", 8) if corridor_radius is None else corridor_radius)
        max_expand_coarse = int(self._opt("max_expand_coarse", 120000) if max_expand_coarse is None else max_expand_coarse)
        max_expand_fine = int(self._opt("max_expand_fine", 250000) if max_expand_fine is None else max_expand_fine)

        coarse_w_heur = float(self._opt("coarse_w_heur", 1.15))
        fine_w_heur = float(self._opt("fine_w_heur", 1.05))
        coarse_turn_penalty = float(self._opt("coarse_turn_penalty", 0.05))
        fine_turn_penalty = float(self._opt("fine_turn_penalty", 0.12))

        timing["validate"] = time.perf_counter() - t0

        # ------------------------------------------------------------
        # 1) bypass hierarquia para trajetos curtos
        # ------------------------------------------------------------
        t0 = time.perf_counter()
        dist_rc = max(abs(gr - sr), abs(gc - sc))
        timing["short_check"] = time.perf_counter() - t0

        if dist_rc < 40:
            t0 = time.perf_counter()
            path, dbg = self.plan(
                grid,
                start,
                goal,
                max_expand=max_expand_fine,
                return_debug=True,
                cell_cost=cell_cost,
            )
            timing["direct_plan"] = time.perf_counter() - t0
            timing["total"] = time.perf_counter() - t_total0

            if return_debug:
                info = dbg if dbg is not None else {}
                info = {
                    **info,
                    "reason": "direct_short" if path else info.get("reason", "direct_short_failed"),
                    "timing": timing,
                }
                return path, info
            return path

        # ------------------------------------------------------------
        # 2) coarse grid
        # ------------------------------------------------------------
        t0 = time.perf_counter()
        coarse_grid = self._downsample_blocked(grid, coarse_factor)
        timing["downsample_blocked"] = time.perf_counter() - t0

        # ------------------------------------------------------------
        # 3) coords coarse
        # ------------------------------------------------------------
        t0 = time.perf_counter()
        coarse_start = self._to_coarse(start, coarse_factor)
        coarse_goal = self._to_coarse(goal, coarse_factor)
        timing["coarse_coords"] = time.perf_counter() - t0

        ch, cw = coarse_grid.shape
        coarse_start = (min(max(coarse_start[0], 0), ch - 1), min(max(coarse_start[1], 0), cw - 1))
        coarse_goal = (min(max(coarse_goal[0], 0), ch - 1), min(max(coarse_goal[1], 0), cw - 1))

        # ------------------------------------------------------------
        # 4) libera start/goal coarse
        # ------------------------------------------------------------
        t0 = time.perf_counter()
        csr, csc = coarse_start
        cgr, cgc = coarse_goal
        coarse_grid[csr, csc] = 0
        coarse_grid[cgr, cgc] = 0
        timing["coarse_force_free"] = time.perf_counter() - t0

        # ------------------------------------------------------------
        # 5) coarse astar
        # ------------------------------------------------------------
        t0 = time.perf_counter()
        coarse_path, dbg_coarse = self._plan_impl(
            coarse_grid,
            coarse_start,
            coarse_goal,
            max_expand=max_expand_coarse,
            return_debug=True,
            cell_cost=None,
            allowed_mask=None,
            override_w_heur=coarse_w_heur,
            override_turn_penalty=coarse_turn_penalty,
        )
        timing["coarse_astar"] = time.perf_counter() - t0

        if not coarse_path:
            t0 = time.perf_counter()
            fallback_path, dbg_fallback = self.plan(
                grid,
                start,
                goal,
                max_expand=max_expand_fine,
                return_debug=True,
                cell_cost=cell_cost,
            )
            timing["fallback_astar"] = time.perf_counter() - t0
            timing["total"] = time.perf_counter() - t_total0

            info = {
                "reason": "coarse_fallback_ok" if fallback_path else "coarse_failed",
                "coarse_factor": coarse_factor,
                "corridor_radius": corridor_radius,
                "coarse_debug": dbg_coarse,
                "fallback_debug": dbg_fallback,
                "timing": timing,
            }
            return (fallback_path, info) if return_debug else fallback_path

        # ------------------------------------------------------------
        # 6) corredor
        # ------------------------------------------------------------
        t0 = time.perf_counter()
        corridor = self._build_corridor_mask(
            grid.shape,
            coarse_path,
            coarse_factor,
            corridor_radius,
        )
        corridor[sr, sc] = 1
        corridor[gr, gc] = 1
        timing["build_corridor"] = time.perf_counter() - t0

        # ------------------------------------------------------------
        # 7) fine astar
        # ------------------------------------------------------------
        t0 = time.perf_counter()
        fine_path, dbg_fine = self.plan_with_mask(
            grid,
            start,
            goal,
            allowed_mask=corridor,
            max_expand=max_expand_fine,
            return_debug=True,
            cell_cost=cell_cost,
            override_w_heur=fine_w_heur,
            override_turn_penalty=fine_turn_penalty,
        )
        timing["fine_astar"] = time.perf_counter() - t0

        if fine_path:
            timing["total"] = time.perf_counter() - t_total0
            info = {
                "reason": "ok",
                "coarse_factor": coarse_factor,
                "corridor_radius": corridor_radius,
                "coarse_len": len(coarse_path),
                "fine_len": len(fine_path),
                "coarse_debug": dbg_coarse,
                "fine_debug": dbg_fine,
                "timing": timing,
            }
            return (fine_path, info) if return_debug else fine_path

        # ------------------------------------------------------------
        # 8) fallback global
        # ------------------------------------------------------------
        t0 = time.perf_counter()
        fallback_path, dbg_fallback = self.plan(
            grid,
            start,
            goal,
            max_expand=max_expand_fine,
            return_debug=True,
            cell_cost=cell_cost,
        )
        timing["fallback_astar"] = time.perf_counter() - t0
        timing["total"] = time.perf_counter() - t_total0

        info = {
            "reason": "fine_fallback_ok" if fallback_path else "fine_failed",
            "coarse_factor": coarse_factor,
            "corridor_radius": corridor_radius,
            "coarse_len": len(coarse_path),
            "coarse_debug": dbg_coarse,
            "fine_debug": dbg_fine,
            "fallback_debug": dbg_fallback,
            "timing": timing,
        }
        return (fallback_path, info) if return_debug else fallback_path
  
    # ------------------------------------------------------------
    # API principal
    # ------------------------------------------------------------
    def plan_smart(
        self,
        grid: np.ndarray,
        start: CellRC,
        goal: CellRC,
        *,
        return_debug: bool = False,
        cell_cost: Optional[np.ndarray] = None,
    ):
        """
        Estratégia:
          1) tenta planner normal/hierárquico
          2) se falhar e houver best_cell alcançável, tenta path até best_cell
        """
        use_h = bool(self._opt("use_hierarchical", True))

        if use_h:
            path, dbg = self.plan_hierarchical(
                grid,
                start,
                goal,
                return_debug=True,
                cell_cost=cell_cost,
            )
        else:
            path, dbg = self.plan(
                grid,
                start,
                goal,
                return_debug=True,
                cell_cost=cell_cost,
            )

        if path is not None:
            return (path, dbg) if return_debug else path

        # ------------------------------------------------------------
        # fallback para best_cell
        # ------------------------------------------------------------
        best_cell = self._extract_best_cell_from_debug(dbg)

        # se não tem best_cell útil, devolve falha normal
        if best_cell is None or tuple(best_cell) == tuple(start):
            return (None, dbg) if return_debug else None

        br, bc = int(best_cell[0]), int(best_cell[1])
        H, W = grid.shape

        if not self._inb(br, bc, H, W):
            return (None, dbg) if return_debug else None

        if grid[br, bc] != 0:
            return (None, dbg) if return_debug else None

        alt_path, alt_dbg = self.plan(
            grid,
            start,
            (br, bc),
            return_debug=True,
            cell_cost=cell_cost,
        )

        if alt_path is not None:
            out_dbg = dict(dbg or {})
            out_dbg["reason"] = "best_cell_fallback"
            out_dbg["best_cell_used"] = (br, bc)
            out_dbg["best_cell_debug"] = alt_dbg
            return (alt_path, out_dbg) if return_debug else alt_path

        # se até o best_cell falhar, retorna debug original + tentativa
        out_dbg = dict(dbg or {})
        out_dbg["best_cell_used"] = (br, bc)
        out_dbg["best_cell_debug"] = alt_dbg
        out_dbg["reason"] = out_dbg.get("reason", "failed") + "_best_cell_failed"
        return (None, out_dbg) if return_debug else None
    def _extract_best_cell_from_debug(self, dbg: Optional[dict]):
        """
        Procura best_cell no debug principal, fallback_debug ou coarse_debug.
        """
        if not dbg:
            return None

        bc = dbg.get("best_cell")
        if bc is not None:
            return tuple(bc)

        fd = dbg.get("fallback_debug")
        if isinstance(fd, dict):
            bc = fd.get("best_cell")
            if bc is not None:
                return tuple(bc)

        cd = dbg.get("coarse_debug")
        if isinstance(cd, dict):
            bc = cd.get("best_cell")
            if bc is not None:
                return tuple(bc)

        return None
    def on_calibration_update(self, cfg_new):
        self.opts = cfg_new.planner
