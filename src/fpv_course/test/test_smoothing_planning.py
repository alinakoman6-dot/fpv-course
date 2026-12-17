import numpy as np
import pytest

from fpv_course.core.grid_map import GridMap
from fpv_course.core.planners import create_planner
from fpv_course.core.planning import PathPlanningService, PlanningConfig, count_moves
from fpv_course.core.smoothing import (MODES, compress_collinear, shortcut_iteration, smooth_path)


def always_free(a, b):
    return True


def staircase(n=10):
    cells = [(0, 0)]
    for i in range(n):
        cells.append((cells[-1][0] + 1, cells[-1][1]))
        cells.append((cells[-1][0], cells[-1][1] + 1))
    return cells


def test_compress_collinear_removes_only_middle_points():
    assert compress_collinear([(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]) == [(0, 0), (2, 0), (2, 2)]
    assert compress_collinear([(0, 0), (1, 1)]) == [(0.0, 0.0), (1.0, 1.0)]


def test_one_iteration_never_removes_neighbours():
    points = compress_collinear(staircase())
    once = shortcut_iteration(points, always_free)
    assert once[0] == points[0] and once[-1] == points[-1]
    assert len(points) // 2 <= len(once) < len(points)


def test_modes_are_ordered_by_vertex_count():
    points = staircase()
    none, it0 = smooth_path(points, "none", always_free)
    one, it1 = smooth_path(points, "one_iteration", always_free)
    full, it2 = smooth_path(points, "until_converged", always_free)
    assert it0 == 0 and it1 == 1 and it2 > 1
    assert len(none) > len(one) > len(full) == 2


def test_smoothing_respects_collision_check():
    points = [(0, 0), (5, 0), (5, 5)]
    result, _ = smooth_path(points, "until_converged", lambda a, b: False)
    assert result == [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)]


def test_unknown_smoothing_mode():
    assert set(MODES) == {"none", "one_iteration", "until_converged"}
    with pytest.raises(ValueError):
        smooth_path([(0, 0), (1, 1)], "chaikin", always_free)


def test_count_moves():
    assert count_moves([(0, 0), (1, 0), (1, 1), (2, 2), (2, 1)]) == (1, 2, 1)


def arena_map():
    data = np.zeros((60, 100), dtype=np.int16)
    data[0, :] = data[-1, :] = 100
    data[:, 0] = data[:, -1] = 100
    data[10:40, 50] = 100
    return GridMap(0.05, -2.5, -1.5, data)


def service(smoothing="until_converged", margin=0.3):
    cfg = PlanningConfig(safety_margin=margin, planning_resolution=0.1, smoothing=smoothing)
    svc = PathPlanningService(cfg, create_planner("C"))
    svc.update_map(arena_map())
    return svc


def test_service_plans_and_reports_metrics():
    svc = service()
    result = svc.plan((-2.0, -0.5), (2.0, -0.5))
    assert result.success
    assert result.points[0] == (-2.0, -0.5) and result.points[-1] == (2.0, -0.5)
    stats = result.stats
    for key in ("planning_ms", "expanded", "length", "horizontal_moves", "vertical_moves", "diagonal_moves",
                "turns", "smoothing_iterations"):
        assert key in stats
    assert stats["length"] >= 4.0
    assert svc.validate(result.points)
    assert not svc.is_path_blocked(result.points, (-2.0, -0.5))


def test_smoothing_reduces_turns_and_length():
    raw = service("none").plan((-2.0, -0.5), (2.0, -0.5))
    full = service("until_converged").plan((-2.0, -0.5), (2.0, -0.5))
    assert full.stats["turns"] <= raw.stats["turns"]
    assert full.stats["length"] <= raw.stats["length"] + 1e-6
    assert full.stats["expanded"] == raw.stats["expanded"]


def test_path_keeps_safety_margin():
    svc = service(margin=0.3)
    result = svc.plan((-2.0, -0.5), (2.0, -0.5))
    wall_x = -2.5 + 50 * 0.05
    top = -1.5 + 40 * 0.05
    for (ax, ay), (bx, by) in zip(result.points[1:], result.points[2:]):
        for t in np.linspace(0, 1, 50):
            x, y = ax + t * (bx - ax), ay + t * (by - ay)
            if wall_x - 0.05 <= x <= wall_x + 0.1:
                assert y >= top + 0.25


def test_failures_are_reported():
    empty = PathPlanningService(PlanningConfig(), create_planner("C"))
    assert empty.plan((0, 0), (1, 1)).reason == "no map"
    assert not empty.validate([(0, 0), (1, 1)])
    assert empty.first_conflict([(0, 0), (1, 1)], None) is None
    svc = service()
    assert svc.plan((0, 0), (40.0, 0)).reason == "goal outside map"
    assert svc.plan((0, 0), (0.02, -0.5)).reason == "goal occupied"


def test_goal_inside_margin_is_snapped():
    svc = service(margin=0.3)
    result = svc.plan((-2.0, -0.5), (0.2, -0.5))
    assert result.success and result.stats["goal_snapped"]
    assert result.points[-1] == (0.2, -0.5)


def test_new_obstacle_blocks_existing_path():
    svc = service()
    result = svc.plan((-2.0, 1.0), (2.0, 1.0))
    grid = arena_map()
    grid.data[30:58, 30] = 100
    svc.update_map(grid)
    conflict = svc.first_conflict(result.points, (-2.0, 1.0))
    assert conflict is not None and 0 < conflict < 2.0
    assert svc.is_path_blocked(result.points, None)
