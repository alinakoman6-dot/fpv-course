from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

from fpv_course.core.geometry import Point
from fpv_course.core.grid_map import GridMap
from fpv_course.core.planning import PathPlanningService, PlannedPath

STATUS_IDLE = "IDLE"
STATUS_OK = "OK"
STATUS_WAITING = "WAITING"
STATUS_NO_PATH = "NO_PATH"


@dataclass
class ControllerConfig:
    retry_interval: float = 0.5
    replan_delay: float = 1.0
    urgent_distance: float = 2.0
    blocked_replan_interval: float = 1.0
    goal_change_epsilon: float = 1e-3


@dataclass
class PlannerAction:
    kind: str
    path: Optional[PlannedPath] = None
    reason: str = ""
    data: dict = field(default_factory=dict)


class PlannerController:
    def __init__(self, service: PathPlanningService, config: Optional[ControllerConfig] = None) -> None:
        self.service = service
        self.config = config or ControllerConfig()
        self.goal: Optional[Point] = None
        self.goal_index = 0
        self.current_path: Optional[PlannedPath] = None
        self.needs_plan = False
        self.pending_reason = ""
        self.last_attempt = -math.inf
        self.last_blocked_replan = -math.inf
        self.plans_for_goal = 0
        self.replan_count = 0
        self.status = STATUS_IDLE
        self.status_reason = ""
        self.no_path_since: Optional[float] = None
        self.invalidated_at = -math.inf
        self._clock_hint = -math.inf

    def set_goal(self, goal: Sequence[float], index: int = 0) -> List[PlannerAction]:
        new_goal = (float(goal[0]), float(goal[1]))
        if (self.goal is not None and index == self.goal_index
                and math.hypot(new_goal[0] - self.goal[0], new_goal[1] - self.goal[1])
                < self.config.goal_change_epsilon):
            return []
        self.goal = new_goal
        self.goal_index = index
        self.plans_for_goal = 0
        self.needs_plan = True
        self.pending_reason = "new_goal"
        self.last_attempt = -math.inf
        self.no_path_since = None
        actions = []
        if self.current_path is not None:
            self.current_path = None
            actions.append(PlannerAction("clear", reason="new_goal"))
        self.status = STATUS_WAITING
        return actions

    def cancel(self, reason: str = "cancelled") -> List[PlannerAction]:
        had_path = self.current_path is not None
        self.goal = None
        self.current_path = None
        self.needs_plan = False
        self.status = STATUS_IDLE
        self.no_path_since = None
        return [PlannerAction("clear", reason=reason)] if had_path else []

    def on_map(self, grid_map: GridMap, position: Optional[Sequence[float]],
               now: Optional[float] = None) -> List[PlannerAction]:
        if now is not None:
            self._clock_hint = now
        self.service.update_map(grid_map)
        if self.current_path is None or self.needs_plan:
            return []
        conflict = self.service.first_conflict(self.current_path.points, position)
        if conflict is None:
            return []
        if conflict <= self.config.urgent_distance:
            return self._invalidate("map_changed", conflict)
        self.needs_plan = True
        self.pending_reason = "map_refined"
        self.last_attempt = -math.inf
        return [PlannerAction("event", reason="path_conflict_ahead", data={"distance": round(conflict, 3)})]

    def on_blocked(self, now: float) -> List[PlannerAction]:
        if self.goal is None or self.needs_plan:
            return []
        if now - self.last_blocked_replan < self.config.blocked_replan_interval:
            return []
        self.last_blocked_replan = now
        self._clock_hint = now
        return self._invalidate("lidar_blocked")

    def _invalidate(self, reason: str, distance: Optional[float] = None) -> List[PlannerAction]:
        self.current_path = None
        self.needs_plan = True
        self.pending_reason = reason
        self.invalidated_at = self._clock_hint
        self.status = STATUS_WAITING
        return [PlannerAction("clear", reason=reason), PlannerAction("event", reason="path_invalidated",
                                                                      data={"cause": reason, "distance": None if distance is None else round(distance, 3)})]

    def step(self, now: float, position: Optional[Sequence[float]]) -> List[PlannerAction]:
        if not self.needs_plan or self.goal is None:
            return []
        if position is None or not self.service.has_map:
            self.status = STATUS_WAITING
            self.status_reason = "no pose" if position is None else "no map"
            return []
        if now - self.last_attempt < self.config.retry_interval:
            return []
        if now - self.invalidated_at < self.config.replan_delay:
            self.status_reason = "waiting for map update"
            return []
        self.last_attempt = now
        result = self.service.plan(position, self.goal)
        if result.success and self.service.validate(result.points):
            kind = "initial" if self.plans_for_goal == 0 else "replan"
            if kind == "replan":
                self.replan_count += 1
            self.plans_for_goal += 1
            self.current_path = result
            self.needs_plan = False
            self.status = STATUS_OK
            self.status_reason = self.pending_reason
            self.no_path_since = None
            result.stats.update({"kind": kind, "cause": self.pending_reason,
                                 "goal_index": self.goal_index, "replan_count": self.replan_count})
            return [PlannerAction("path", path=result, reason=kind)]
        if result.success:
            result = PlannedPath(False, reason="path failed validation", stats=result.stats)
        if self.no_path_since is None:
            self.no_path_since = now
        self.status = STATUS_NO_PATH
        self.status_reason = result.reason
        return [PlannerAction("no_path", path=result, reason=result.reason)]

    def status_report(self, now: float) -> dict:
        return {
            "status": self.status,
            "reason": self.status_reason,
            "goal_index": self.goal_index,
            "goal": list(self.goal) if self.goal else None,
            "replan_count": self.replan_count,
            "no_path_for": None if self.no_path_since is None else round(now - self.no_path_since, 3),
            "has_path": self.current_path is not None,
        }

    def current_points(self) -> List[Tuple[float, float]]:
        return list(self.current_path.points) if self.current_path else []
