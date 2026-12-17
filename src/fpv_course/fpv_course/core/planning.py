from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from fpv_course.core.geometry import Point, closest_point_index, count_turns, path_length
from fpv_course.core.grid_map import Cell, CostGrid, GridMap
from fpv_course.core.planners import GridPathPlanner
from fpv_course.core.smoothing import smooth_path


@dataclass
class PlanningConfig:
    safety_margin: float = 0.8
    planning_resolution: float = 0.1
    occupied_threshold: int = 65
    allow_unknown: bool = True
    unknown_cost: float = 2.0
    smoothing: str = "until_converged"
    max_smoothing_iterations: int = 100
    start_snap_radius: float = 1.0
    goal_snap_radius: float = 0.6
    block_check_margin: float = 0.7
    turn_threshold_deg: float = 1.0


@dataclass
class PlannedPath:
    success: bool
    points: List[Point] = field(default_factory=list)
    stats: Dict[str, object] = field(default_factory=dict)
    reason: str = ""


def count_moves(cells: Sequence[Cell]) -> Tuple[int, int, int]:
    horizontal = vertical = diagonal = 0
    for a, b in zip(cells, cells[1:]):
        dc, dr = b[0] - a[0], b[1] - a[1]
        if dc != 0 and dr != 0:
            diagonal += 1
        elif dc != 0:
            horizontal += 1
        elif dr != 0:
            vertical += 1
    return horizontal, vertical, diagonal


class PathPlanningService:
    def __init__(self, config: PlanningConfig, planner: GridPathPlanner,
                 timer: Callable[[], float] = time.perf_counter) -> None:
        self.config = config
        self.planner = planner
        self.timer = timer
        self.cost_grid: Optional[CostGrid] = None
        self.map_version = 0

    @property
    def has_map(self) -> bool:
        return self.cost_grid is not None

    def update_map(self, grid_map: GridMap) -> None:
        cfg = self.config
        reduced = grid_map.downsample(cfg.planning_resolution, cfg.occupied_threshold)
        self.cost_grid = CostGrid(reduced, cfg.safety_margin, cfg.occupied_threshold,
                                  cfg.allow_unknown, cfg.unknown_cost,
                                  min(cfg.block_check_margin, cfg.safety_margin))
        self.map_version += 1

    def _to_cell_coords(self, point: Sequence[float]) -> Tuple[float, float]:
        grid = self.cost_grid.grid
        return ((point[0] - grid.origin_x) / grid.resolution - 0.5,
                (point[1] - grid.origin_y) / grid.resolution - 0.5)

    def _to_world(self, cell: Sequence[float]) -> Point:
        return self.cost_grid.grid.cell_to_world(cell[0], cell[1])

    def plan(self, start: Sequence[float], goal: Sequence[float]) -> PlannedPath:
        if self.cost_grid is None:
            return PlannedPath(False, reason="no map")
        cfg = self.config
        grid = self.cost_grid
        t0 = self.timer()
        start_cell = grid.grid.world_to_cell(start[0], start[1])
        goal_cell = grid.grid.world_to_cell(goal[0], goal[1])
        if not grid.grid.in_bounds(*goal_cell):
            return self._failure("goal outside map", t0, 0)
        if grid.is_lethal(*goal_cell):
            return self._failure("goal occupied", t0, 0)

        res = grid.grid.resolution
        plan_start = grid.nearest_traversable(start_cell, int(math.ceil(cfg.start_snap_radius / res)))
        if plan_start is None:
            return self._failure("start blocked", t0, 0)
        plan_goal = grid.nearest_traversable(goal_cell, int(math.ceil(cfg.goal_snap_radius / res)))
        if plan_goal is None:
            return self._failure("goal blocked by safety margin", t0, 0)

        result = self.planner.plan(grid, plan_start, plan_goal)
        if not result.success:
            return self._failure(result.reason, t0, result.expanded)

        smoothed, iterations = smooth_path(result.cells, cfg.smoothing, grid.segment_free,
                                           cfg.max_smoothing_iterations)
        points = [self._to_world(c) for c in smoothed]
        start_xy = (float(start[0]), float(start[1]))
        goal_xy = (float(goal[0]), float(goal[1]))
        points[0] = start_xy
        if plan_goal == goal_cell:
            points[-1] = goal_xy
        else:
            points.append(goal_xy)
        if len(points) >= 2 and math.hypot(points[1][0] - points[0][0], points[1][1] - points[0][1]) < 1e-6:
            points.pop(1)
        elapsed_ms = (self.timer() - t0) * 1000.0

        h_moves, v_moves, d_moves = count_moves(result.cells)
        raw_points = [self._to_world(c) for c in result.cells]
        stats = {
            "algorithm": self.planner.describe(),
            "planning_ms": round(elapsed_ms, 3),
            "expanded": int(result.expanded),
            "length": round(path_length(points), 4),
            "raw_length": round(path_length(raw_points), 4),
            "raw_cells": len(result.cells),
            "horizontal_moves": h_moves,
            "vertical_moves": v_moves,
            "diagonal_moves": d_moves,
            "turns": count_turns(points, cfg.turn_threshold_deg),
            "vertices": len(points),
            "smoothing": cfg.smoothing,
            "smoothing_iterations": iterations,
            "start_snapped": plan_start != start_cell,
            "goal_snapped": plan_goal != goal_cell,
            "map_version": self.map_version,
            "safety_margin": cfg.safety_margin,
        }
        return PlannedPath(True, points, stats)

    def _failure(self, reason: str, t0: float, expanded: int) -> PlannedPath:
        return PlannedPath(False, reason=reason, stats={
            "planning_ms": round((self.timer() - t0) * 1000.0, 3), "expanded": int(expanded)})

    def validate(self, points: Sequence[Sequence[float]]) -> bool:
        if self.cost_grid is None or len(points) < 2:
            return False
        cells = [self._to_cell_coords(p) for p in points]
        tail = list(zip(cells[1:], cells[2:]))
        return all(self.cost_grid.segment_clear_for_check(a, b) for a, b in tail)

    def first_conflict(self, points: Sequence[Sequence[float]],
                       position: Optional[Sequence[float]]) -> Optional[float]:
        if self.cost_grid is None or len(points) < 2:
            return None
        remaining: List[Tuple[float, float]] = [(float(p[0]), float(p[1])) for p in points]
        if position is not None:
            index, projected = closest_point_index(points, position)
            remaining = [projected] + remaining[index + 1:]
        travelled = 0.0
        for a, b in zip(remaining, remaining[1:]):
            if not self.cost_grid.segment_clear_for_check(self._to_cell_coords(a), self._to_cell_coords(b)):
                length = math.hypot(b[0] - a[0], b[1] - a[1])
                steps = max(1, int(math.ceil(length / (self.cost_grid.grid.resolution * 0.5))))
                for k in range(steps + 1):
                    t = k / steps
                    q = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                    if not self.cost_grid.segment_clear_for_check(self._to_cell_coords(q), self._to_cell_coords(q)):
                        return travelled + t * length
                return travelled
            travelled += math.hypot(b[0] - a[0], b[1] - a[1])
        return None

    def is_path_blocked(self, points: Sequence[Sequence[float]], position: Optional[Sequence[float]]) -> bool:
        return self.first_conflict(points, position) is not None
