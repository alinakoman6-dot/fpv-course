from __future__ import annotations

import math
from typing import Callable, Dict

from fpv_course.core.grid_map import Cell

SQRT2 = math.sqrt(2.0)

Heuristic = Callable[[Cell, Cell], float]


def manhattan(a: Cell, b: Cell) -> float:
    return float(abs(a[0] - b[0]) + abs(a[1] - b[1]))


def octile(a: Cell, b: Cell) -> float:
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    return float(max(dx, dy) + (SQRT2 - 1.0) * min(dx, dy))


def euclidean(a: Cell, b: Cell) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def zero(a: Cell, b: Cell) -> float:
    return 0.0


HEURISTICS: Dict[str, Heuristic] = {
    "manhattan": manhattan,
    "octile": octile,
    "diagonal": octile,
    "euclidean": euclidean,
    "none": zero,
    "zero": zero,
}


def get_heuristic(name: str) -> Heuristic:
    try:
        return HEURISTICS[name]
    except KeyError as error:
        raise ValueError(f"unknown heuristic '{name}'") from error
