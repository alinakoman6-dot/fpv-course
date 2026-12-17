from __future__ import annotations

import math
from typing import Sequence, Tuple

Point = Tuple[float, float]


def distance(a: Sequence[float], b: Sequence[float]) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def waypoint_error(actual: Sequence[float], target: Sequence[float]) -> float:
    return math.sqrt((actual[0] - target[0]) ** 2 + (actual[1] - target[1]) ** 2)


def is_within_tolerance(actual: Sequence[float], target: Sequence[float], tolerance: float) -> bool:
    return waypoint_error(actual, target) <= tolerance


def path_length(points: Sequence[Sequence[float]]) -> float:
    return sum(distance(points[i], points[i + 1]) for i in range(len(points) - 1))


def heading(a: Sequence[float], b: Sequence[float]) -> float:
    return math.atan2(b[1] - a[1], b[0] - a[0])


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def turn_angle(a: Sequence[float], b: Sequence[float], c: Sequence[float]) -> float:
    if distance(a, b) < 1e-9 or distance(b, c) < 1e-9:
        return 0.0
    return abs(normalize_angle(heading(b, c) - heading(a, b)))


def count_turns(points: Sequence[Sequence[float]], min_angle_deg: float = 1.0) -> int:
    threshold = math.radians(min_angle_deg)
    return sum(
        1 for i in range(1, len(points) - 1)
        if turn_angle(points[i - 1], points[i], points[i + 1]) > threshold
    )


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def closest_point_index(points: Sequence[Sequence[float]], position: Sequence[float]) -> Tuple[int, Point]:
    best_index = 0
    best_point: Point = (float(points[0][0]), float(points[0][1]))
    best_dist = math.inf
    for i in range(len(points) - 1):
        ax, ay = points[i][0], points[i][1]
        bx, by = points[i + 1][0], points[i + 1][1]
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        t = 0.0 if seg2 < 1e-12 else clamp(((position[0] - ax) * dx + (position[1] - ay) * dy) / seg2, 0.0, 1.0)
        px, py = ax + t * dx, ay + t * dy
        d = math.hypot(position[0] - px, position[1] - py)
        if d < best_dist:
            best_dist, best_index, best_point = d, i, (px, py)
    return best_index, best_point
