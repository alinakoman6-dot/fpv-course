from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from fpv_course.core.grid_map import GridMap


class OccupancyMapper:
    def __init__(self, resolution: float, x_min: float, x_max: float, y_min: float, y_max: float,
                 hit_logodds: float = 0.9, miss_logodds: float = -0.4, clamp_logodds: float = 4.0,
                 free_range_limit: float = 8.0) -> None:
        self.resolution = resolution
        self.origin_x = x_min
        self.origin_y = y_min
        self.width = int(math.ceil((x_max - x_min) / resolution))
        self.height = int(math.ceil((y_max - y_min) / resolution))
        self.logodds = np.zeros((self.height, self.width), dtype=np.float32)
        self.observed = np.zeros((self.height, self.width), dtype=bool)
        self.hit = hit_logodds
        self.miss = miss_logodds
        self.clamp = clamp_logodds
        self.free_range_limit = free_range_limit

    def _cells(self, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
        cols = np.floor((xs - self.origin_x) / self.resolution).astype(np.int64)
        rows = np.floor((ys - self.origin_y) / self.resolution).astype(np.int64)
        inside = (cols >= 0) & (cols < self.width) & (rows >= 0) & (rows < self.height)
        return np.unique(rows[inside] * self.width + cols[inside])

    def integrate_scan(self, x: float, y: float, yaw: float, ranges: Sequence[float], angle_min: float,
                       angle_increment: float, range_min: float, range_max: float) -> None:
        values = np.asarray(ranges, dtype=float)
        if values.size == 0:
            return
        angles = yaw + angle_min + angle_increment * np.arange(values.size)
        finite = np.isfinite(values)
        hits = finite & (values >= range_min) & (values <= range_max)
        beyond = np.isposinf(values) | (finite & (values > range_max))
        free_len = np.where(hits, values - self.resolution, 0.0)
        free_len = np.where(beyond, min(range_max, self.free_range_limit), free_len)
        free_len = np.clip(free_len, 0.0, self.free_range_limit)
        step = self.resolution * 0.5
        max_steps = int(np.ceil(free_len.max() / step)) + 1 if free_len.size else 0
        if max_steps > 1:
            t = np.arange(max_steps) * step
            dist = np.minimum(t[None, :], free_len[:, None])
            fx = x + dist * np.cos(angles)[:, None]
            fy = y + dist * np.sin(angles)[:, None]
            free_idx = self._cells(fx.ravel(), fy.ravel())
        else:
            free_idx = np.array([], dtype=np.int64)
        hx = x + values[hits] * np.cos(angles[hits])
        hy = y + values[hits] * np.sin(angles[hits])
        hit_idx = self._cells(hx, hy)
        free_idx = np.setdiff1d(free_idx, hit_idx, assume_unique=True)
        flat = self.logodds.ravel()
        observed = self.observed.ravel()
        flat[free_idx] = np.maximum(flat[free_idx] + self.miss, -self.clamp)
        flat[hit_idx] = np.minimum(flat[hit_idx] + self.hit, self.clamp)
        observed[free_idx] = True
        observed[hit_idx] = True

    def to_grid_map(self) -> GridMap:
        probability = 1.0 - 1.0 / (1.0 + np.exp(self.logodds))
        data = np.round(probability * 100).astype(np.int16)
        data[~self.observed] = -1
        return GridMap(self.resolution, self.origin_x, self.origin_y, data)
