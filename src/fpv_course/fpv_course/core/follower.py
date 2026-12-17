from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

from fpv_course.core.geometry import clamp, distance, path_length, turn_angle

IDLE = "IDLE"
FOLLOWING = "FOLLOWING"
BLOCKED = "BLOCKED"
ARRIVED = "ARRIVED"


@dataclass
class FollowerConfig:
    max_speed: float = 0.7
    min_speed: float = 0.1
    kp: float = 0.8
    switch_radius: float = 0.3
    arrive_radius: float = 0.08
    corner_slowdown: float = 0.6
    slowdown_distance: float = 0.8
    stop_distance: float = 0.6

    def __post_init__(self) -> None:
        if self.max_speed <= 0 or self.min_speed < 0 or self.min_speed > self.max_speed:
            raise ValueError("invalid speed limits")


@dataclass
class FollowerCommand:
    vx: float
    vy: float
    state: str
    target_index: int
    remaining: float
    speed: float


class PathFollower:
    def __init__(self, config: FollowerConfig) -> None:
        self.config = config
        self.path: List[Tuple[float, float]] = []
        self.index = 0
        self.last_direction: Tuple[float, float] = (0.0, 0.0)
        self.arrived = False

    @property
    def has_path(self) -> bool:
        return len(self.path) >= 2

    def set_path(self, points: Sequence[Sequence[float]]) -> None:
        self.path = [(float(p[0]), float(p[1])) for p in points]
        self.index = 1 if len(self.path) >= 2 else 0
        self.last_direction = (0.0, 0.0)
        self.arrived = False

    def clear(self) -> None:
        self.set_path([])

    def intended_direction(self, position: Sequence[float]) -> Tuple[float, float]:
        if not self.has_path:
            return (0.0, 0.0)
        target = self.path[self.index]
        d = distance(position, target)
        if d < 1e-9:
            return (0.0, 0.0)
        return ((target[0] - position[0]) / d, (target[1] - position[1]) / d)

    def _advance(self, position: Sequence[float]) -> None:
        last = len(self.path) - 1
        while self.index < last and distance(position, self.path[self.index]) < self.config.switch_radius:
            self.index += 1

    def _stop(self, state: str, remaining: float = 0.0) -> FollowerCommand:
        return FollowerCommand(0.0, 0.0, state, self.index, remaining, 0.0)

    def update(self, position: Sequence[float], obstacle_distance: Optional[float] = None) -> FollowerCommand:
        cfg = self.config
        if not self.has_path:
            return self._stop(IDLE)
        self._advance(position)
        target = self.path[self.index]
        to_target = distance(position, target)
        remaining = to_target + path_length(self.path[self.index:])
        last = len(self.path) - 1
        arrive_limit = cfg.arrive_radius * (3.0 if self.arrived else 1.0)
        if self.index == last and to_target <= arrive_limit:
            self.arrived = True
            return self._stop(ARRIVED, remaining)
        self.arrived = False
        if obstacle_distance is not None and obstacle_distance < cfg.stop_distance:
            return self._stop(BLOCKED, remaining)

        speed = clamp(cfg.kp * remaining, cfg.min_speed, cfg.max_speed)
        if self.index < last and to_target < cfg.slowdown_distance:
            angle = turn_angle(position, target, self.path[self.index + 1])
            closeness = 1.0 - to_target / cfg.slowdown_distance
            factor = 1.0 - cfg.corner_slowdown * (angle / math.pi) * closeness
            speed = max(cfg.min_speed, min(speed, cfg.max_speed * factor))
        if self.index == last:
            speed = min(speed, max(cfg.kp * to_target, cfg.min_speed))
        speed = min(speed, cfg.max_speed)
        direction = ((target[0] - position[0]) / to_target, (target[1] - position[1]) / to_target)
        self.last_direction = direction
        return FollowerCommand(direction[0] * speed, direction[1] * speed, FOLLOWING, self.index,
                               remaining, speed)
