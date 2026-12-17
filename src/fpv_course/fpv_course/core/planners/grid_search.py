from __future__ import annotations

import heapq
import itertools
import math
from typing import List, Tuple

import numpy as np

from fpv_course.core.grid_map import Cell, CostGrid
from fpv_course.core.planners.base import GridPathPlanner, PlanResult
from fpv_course.core.planners.heuristics import SQRT2, get_heuristic

NEIGHBORS_4: Tuple[Tuple[int, int, float], ...] = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0))
NEIGHBORS_8: Tuple[Tuple[int, int, float], ...] = NEIGHBORS_4 + (
    (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2))


class GridSearchPlanner(GridPathPlanner):
    def __init__(self, name: str, connectivity: int = 8, heuristic: str = "octile",
                 weight: float = 1.0) -> None:
        if connectivity not in (4, 8):
            raise ValueError("connectivity must be 4 or 8")
        if weight < 0:
            raise ValueError("weight must be non-negative")
        self.name = name
        self.connectivity = connectivity
        self.heuristic_name = heuristic
        self.heuristic = get_heuristic(heuristic)
        self.weight = float(weight)
        self.moves = NEIGHBORS_8 if connectivity == 8 else NEIGHBORS_4

    def describe(self) -> dict:
        return {"name": self.name, "connectivity": self.connectivity,
                "heuristic": self.heuristic_name, "weight": self.weight}

    def plan(self, grid: CostGrid, start: Cell, goal: Cell) -> PlanResult:
        if not grid.grid.in_bounds(*start):
            return PlanResult(False, reason="start outside map")
        if not grid.grid.in_bounds(*goal):
            return PlanResult(False, reason="goal outside map")
        if not grid.traversable(*goal):
            return PlanResult(False, reason="goal blocked")
        if not grid.traversable(*start):
            return PlanResult(False, reason="start blocked")

        width, height = grid.width, grid.height
        g_score = np.full(width * height, math.inf)
        parent = np.full(width * height, -1, dtype=np.int64)
        closed = np.zeros(width * height, dtype=bool)
        blocked = grid.blocked
        cost = grid.cost

        start_idx = start[1] * width + start[0]
        goal_idx = goal[1] * width + goal[0]
        g_score[start_idx] = 0.0
        counter = itertools.count()
        h0 = self.heuristic(start, goal)
        open_heap: List[Tuple[float, float, int, int]] = [(self.weight * h0, h0, next(counter), start_idx)]
        expanded = 0

        while open_heap:
            _, _, _, idx = heapq.heappop(open_heap)
            if closed[idx]:
                continue
            closed[idx] = True
            expanded += 1
            if idx == goal_idx:
                return PlanResult(True, self._reconstruct(parent, goal_idx, width), expanded,
                                  float(g_score[goal_idx]))
            row, col = divmod(idx, width)
            g_current = g_score[idx]
            for dc, dr, step in self.moves:
                nc, nr = col + dc, row + dr
                if nc < 0 or nr < 0 or nc >= width or nr >= height or blocked[nr, nc]:
                    continue
                if dc != 0 and dr != 0 and (blocked[row, nc] or blocked[nr, col]):
                    continue
                n_idx = nr * width + nc
                if closed[n_idx]:
                    continue
                candidate = g_current + step * cost[nr, nc]
                if candidate < g_score[n_idx]:
                    g_score[n_idx] = candidate
                    parent[n_idx] = idx
                    h = self.heuristic((nc, nr), goal)
                    heapq.heappush(open_heap, (candidate + self.weight * h, h, next(counter), n_idx))

        return PlanResult(False, expanded=expanded, reason="no path")

    @staticmethod
    def _reconstruct(parent: np.ndarray, goal_idx: int, width: int) -> List[Cell]:
        cells: List[Cell] = []
        idx = goal_idx
        while idx != -1:
            row, col = divmod(int(idx), width)
            cells.append((col, row))
            idx = int(parent[idx])
        cells.reverse()
        return cells
