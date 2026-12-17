from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

Cell = Tuple[int, int]

UNKNOWN_VALUE = -1
FREE_VALUE = 0
OCCUPIED_VALUE = 100


@dataclass
class GridMap:
    resolution: float
    origin_x: float
    origin_y: float
    data: np.ndarray

    def __post_init__(self) -> None:
        if self.resolution <= 0:
            raise ValueError("resolution must be positive")
        self.data = np.asarray(self.data, dtype=np.int16)
        if self.data.ndim != 2:
            raise ValueError("map data must be two-dimensional")

    @classmethod
    def from_flat(cls, width: int, height: int, resolution: float, origin_x: float,
                  origin_y: float, values: Sequence[int]) -> "GridMap":
        array = np.asarray(values, dtype=np.int16)
        if array.size != width * height:
            raise ValueError("map size does not match width * height")
        return cls(resolution, origin_x, origin_y, array.reshape((height, width)))

    @property
    def width(self) -> int:
        return int(self.data.shape[1])

    @property
    def height(self) -> int:
        return int(self.data.shape[0])

    def world_to_cell(self, x: float, y: float) -> Cell:
        col = int(math.floor((x - self.origin_x) / self.resolution))
        row = int(math.floor((y - self.origin_y) / self.resolution))
        return col, row

    def cell_to_world(self, col: float, row: float) -> Tuple[float, float]:
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)

    def in_bounds(self, col: int, row: int) -> bool:
        return 0 <= col < self.width and 0 <= row < self.height

    def value(self, col: int, row: int) -> int:
        if not self.in_bounds(col, row):
            return UNKNOWN_VALUE
        return int(self.data[row, col])

    def downsample(self, target_resolution: float, occupied_threshold: int) -> "GridMap":
        factor = int(round(target_resolution / self.resolution))
        if factor <= 1:
            return GridMap(self.resolution, self.origin_x, self.origin_y, self.data.copy())
        height = int(math.ceil(self.height / factor))
        width = int(math.ceil(self.width / factor))
        padded = np.full((height * factor, width * factor), UNKNOWN_VALUE, dtype=np.int16)
        padded[:self.height, :self.width] = self.data
        blocks = padded.reshape(height, factor, width, factor).swapaxes(1, 2).reshape(height, width, -1)
        occupied = (blocks >= occupied_threshold).any(axis=2)
        known_free = ((blocks >= 0) & (blocks < occupied_threshold)).any(axis=2)
        result = np.full((height, width), UNKNOWN_VALUE, dtype=np.int16)
        result[known_free] = FREE_VALUE
        result[occupied] = OCCUPIED_VALUE
        return GridMap(self.resolution * factor, self.origin_x, self.origin_y, result)


def shift(array: np.ndarray, d_row: int, d_col: int) -> np.ndarray:
    out = np.zeros_like(array)
    h, w = array.shape
    if abs(d_row) >= h or abs(d_col) >= w:
        return out
    dst_r = slice(max(d_row, 0), h + min(d_row, 0))
    src_r = slice(max(-d_row, 0), h + min(-d_row, 0))
    dst_c = slice(max(d_col, 0), w + min(d_col, 0))
    src_c = slice(max(-d_col, 0), w + min(-d_col, 0))
    out[dst_r, dst_c] = array[src_r, src_c]
    return out


def inflate(mask: np.ndarray, radius_cells: float) -> np.ndarray:
    mask = np.asarray(mask, dtype=bool)
    if radius_cells <= 0 or not mask.any():
        return mask.copy()
    r = int(math.floor(radius_cells))
    horizontal = [mask.copy()]
    for s in range(1, r + 1):
        horizontal.append(horizontal[-1] | shift(mask, 0, s) | shift(mask, 0, -s))
    out = mask.copy()
    for d_row in range(-r, r + 1):
        span = int(math.floor(math.sqrt(max(radius_cells * radius_cells - d_row * d_row, 0.0))))
        out |= shift(horizontal[span], d_row, 0)
    return out


class CostGrid:
    def __init__(self, grid: GridMap, safety_margin: float, occupied_threshold: int = 65,
                 allow_unknown: bool = True, unknown_cost: float = 2.0,
                 check_margin: Optional[float] = None) -> None:
        self.grid = grid
        self.safety_margin = safety_margin
        self.unknown_cost = unknown_cost
        self.allow_unknown = allow_unknown
        self.lethal = grid.data >= occupied_threshold
        self.unknown = grid.data < 0
        radius = safety_margin / grid.resolution + 0.5 if safety_margin > 0 else 0.0
        self.blocked = inflate(self.lethal, radius)
        if not allow_unknown:
            self.blocked |= self.unknown
        margin = safety_margin if check_margin is None else check_margin
        check_radius = margin / grid.resolution + 0.5 if margin > 0 else 0.0
        self.check_blocked = inflate(self.lethal, check_radius)
        self.cost = np.where(self.unknown, unknown_cost, 1.0)

    @property
    def width(self) -> int:
        return self.grid.width

    @property
    def height(self) -> int:
        return self.grid.height

    def traversable(self, col: int, row: int) -> bool:
        return self.grid.in_bounds(col, row) and not self.blocked[row, col]

    def is_lethal(self, col: int, row: int) -> bool:
        return self.grid.in_bounds(col, row) and bool(self.lethal[row, col])

    def cell_cost(self, col: int, row: int) -> float:
        return float(self.cost[row, col])

    def _segment_samples(self, a: Sequence[float], b: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(2, int(math.ceil(length / 0.25)) + 1)
        t = np.linspace(0.0, 1.0, steps)
        cols = np.floor(a[0] + 0.5 + t * (b[0] - a[0])).astype(int)
        rows = np.floor(a[1] + 0.5 + t * (b[1] - a[1])).astype(int)
        return cols, rows

    def _segment_hits(self, mask: np.ndarray, a: Sequence[float], b: Sequence[float],
                      outside_blocked: bool) -> bool:
        cols, rows = self._segment_samples(a, b)
        inside = (cols >= 0) & (cols < self.width) & (rows >= 0) & (rows < self.height)
        if not inside.all() and outside_blocked:
            return True
        return bool(mask[rows[inside], cols[inside]].any())

    def segment_free(self, a: Sequence[float], b: Sequence[float]) -> bool:
        return not self._segment_hits(self.blocked, a, b, outside_blocked=True)

    def segment_clear_for_check(self, a: Sequence[float], b: Sequence[float]) -> bool:
        return not self._segment_hits(self.check_blocked, a, b, outside_blocked=False)

    def nearest_traversable(self, cell: Cell, max_radius_cells: int) -> Optional[Cell]:
        col0, row0 = cell
        if self.traversable(col0, row0):
            return cell
        seen = {cell}
        queue = deque([cell])
        while queue:
            col, row = queue.popleft()
            for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nxt = (col + dc, row + dr)
                if nxt in seen or abs(nxt[0] - col0) > max_radius_cells or abs(nxt[1] - row0) > max_radius_cells:
                    continue
                if not self.grid.in_bounds(*nxt):
                    continue
                if self.traversable(*nxt):
                    return nxt
                seen.add(nxt)
                queue.append(nxt)
        return None
