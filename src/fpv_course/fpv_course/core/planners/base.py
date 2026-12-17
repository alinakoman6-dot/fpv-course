from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List

from fpv_course.core.grid_map import Cell, CostGrid


@dataclass
class PlanResult:
    success: bool
    cells: List[Cell] = field(default_factory=list)
    expanded: int = 0
    cost: float = 0.0
    reason: str = ""


class GridPathPlanner(ABC):
    name: str = "planner"

    @abstractmethod
    def plan(self, grid: CostGrid, start: Cell, goal: Cell) -> PlanResult:
        raise NotImplementedError

    def describe(self) -> dict:
        return {"name": self.name}
