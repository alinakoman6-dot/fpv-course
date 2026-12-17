from __future__ import annotations

from typing import Callable, List, Sequence, Tuple

SegmentCheck = Callable[[Sequence[float], Sequence[float]], bool]
Vertex = Tuple[float, float]

NONE = "none"
ONE_ITERATION = "one_iteration"
UNTIL_CONVERGED = "until_converged"
MODES = (NONE, ONE_ITERATION, UNTIL_CONVERGED)


def compress_collinear(points: Sequence[Sequence[float]]) -> List[Vertex]:
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) <= 2:
        return pts
    result = [pts[0]]
    for i in range(1, len(pts) - 1):
        ax, ay = result[-1]
        bx, by = pts[i]
        cx, cy = pts[i + 1]
        cross = (bx - ax) * (cy - by) - (by - ay) * (cx - bx)
        if abs(cross) > 1e-9:
            result.append(pts[i])
    result.append(pts[-1])
    return result


def shortcut_iteration(points: Sequence[Vertex], segment_free: SegmentCheck) -> List[Vertex]:
    pts = list(points)
    if len(pts) <= 2:
        return pts
    result = [pts[0]]
    previous_removed = False
    for i in range(1, len(pts) - 1):
        if not previous_removed and segment_free(result[-1], pts[i + 1]):
            previous_removed = True
            continue
        result.append(pts[i])
        previous_removed = False
    result.append(pts[-1])
    return result


def smooth_path(points: Sequence[Sequence[float]], mode: str, segment_free: SegmentCheck,
                max_iterations: int = 100) -> Tuple[List[Vertex], int]:
    if mode not in MODES:
        raise ValueError(f"unknown smoothing mode '{mode}', expected one of {MODES}")
    current = compress_collinear(points)
    if mode == NONE:
        return current, 0
    limit = 1 if mode == ONE_ITERATION else max(1, max_iterations)
    iterations = 0
    while iterations < limit:
        updated = shortcut_iteration(current, segment_free)
        iterations += 1
        if len(updated) == len(current):
            break
        current = updated
    return current, iterations
