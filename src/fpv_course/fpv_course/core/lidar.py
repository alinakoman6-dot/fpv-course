from __future__ import annotations

import math
from typing import Optional, Sequence

import numpy as np


def valid_mask(ranges: Sequence[float], range_min: float, range_max: float) -> np.ndarray:
    values = np.asarray(ranges, dtype=float)
    return np.isfinite(values) & (values >= range_min) & (values <= range_max)


def min_valid_range(ranges: Sequence[float], range_min: float, range_max: float) -> Optional[float]:
    values = np.asarray(ranges, dtype=float)
    mask = valid_mask(values, range_min, range_max)
    if not mask.any():
        return None
    return float(values[mask].min())


def min_range_in_sector(ranges: Sequence[float], angle_min: float, angle_increment: float,
                        range_min: float, range_max: float, center: float,
                        half_width: float) -> Optional[float]:
    values = np.asarray(ranges, dtype=float)
    if values.size == 0:
        return None
    angles = angle_min + angle_increment * np.arange(values.size)
    diff = np.abs(np.arctan2(np.sin(angles - center), np.cos(angles - center)))
    mask = valid_mask(values, range_min, range_max) & (diff <= half_width)
    if not mask.any():
        return None
    return float(values[mask].min())


def obstacle_ahead(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_min: float, range_max: float, velocity_world: Sequence[float],
                   yaw: float, half_width_deg: float, sensor_yaw_offset: float = 0.0) -> Optional[float]:
    vx, vy = velocity_world[0], velocity_world[1]
    if math.hypot(vx, vy) < 1e-6:
        return None
    direction_body = math.atan2(vy, vx) - yaw - sensor_yaw_offset
    return min_range_in_sector(ranges, angle_min, angle_increment, range_min, range_max,
                               direction_body, math.radians(half_width_deg))
