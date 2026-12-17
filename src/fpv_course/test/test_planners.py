import math

import numpy as np
import pytest

from fpv_course.core.grid_map import CostGrid, GridMap
from fpv_course.core.planners import (GridPathPlanner, GridSearchPlanner, PlanResult, create_planner,
                                      register_planner, resolve_planner_spec)
from fpv_course.core.planners.heuristics import euclidean, get_heuristic, manhattan, octile, zero


def open_grid(width=40, height=30):
    return CostGrid(GridMap(0.1, 0.0, 0.0, np.zeros((height, width), dtype=np.int16)), safety_margin=0.0)


def wall_grid():
    data = np.zeros((30, 40), dtype=np.int16)
    data[0:25, 20] = 100
    return CostGrid(GridMap(0.1, 0.0, 0.0, data), safety_margin=0.0)


def path_cost(cells):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(cells, cells[1:]))


def test_heuristics_values():
    assert manhattan((0, 0), (3, 4)) == 7
    assert octile((0, 0), (3, 4)) == pytest.approx(4 + (math.sqrt(2) - 1) * 3)
    assert euclidean((0, 0), (3, 4)) == 5
    assert zero((0, 0), (3, 4)) == 0
    with pytest.raises(ValueError):
        get_heuristic("nope")


def test_variant_c_is_weighted_astar_octile_8():
    planner = create_planner("C")
    assert isinstance(planner, GridSearchPlanner)
    assert planner.describe() == {"name": "weighted_astar", "connectivity": 8, "heuristic": "octile",
                                  "weight": 1.5}


@pytest.mark.parametrize("code,connectivity,heuristic,weight", [
    ("A", 4, "manhattan", 1.0), ("B", 8, "octile", 1.0), ("D", 8, "zero", 0.0)])
def test_all_variant_algorithms_available(code, connectivity, heuristic, weight):
    d = create_planner(code).describe()
    assert (d["connectivity"], d["heuristic"], d["weight"]) == (connectivity, heuristic, weight)


def test_custom_spec_and_errors():
    spec = resolve_planner_spec({"code": "C", "weight": 2.0})
    assert spec["weight"] == 2.0 and spec["heuristic"] == "octile"
    with pytest.raises(ValueError):
        create_planner("Z")
    with pytest.raises(ValueError):
        create_planner({"type": "rrt"})
    with pytest.raises(ValueError):
        GridSearchPlanner("x", connectivity=6)
    with pytest.raises(ValueError):
        GridSearchPlanner("x", weight=-1)


def test_planner_registry_allows_replacement():
    class StraightPlanner(GridPathPlanner):
        name = "straight"

        def plan(self, grid, start, goal):
            return PlanResult(True, [start, goal], 2, 1.0)

    register_planner("straight", lambda spec: StraightPlanner())
    assert create_planner({"type": "straight"}).plan(open_grid(), (0, 0), (1, 1)).cells == [(0, 0), (1, 1)]


def test_four_connected_path_has_no_diagonals():
    result = create_planner("A").plan(open_grid(), (2, 2), (12, 9))
    assert result.success
    assert all(abs(b[0] - a[0]) + abs(b[1] - a[1]) == 1 for a, b in zip(result.cells, result.cells[1:]))
    assert result.cost == pytest.approx(17)


def test_weighted_astar_finds_path_around_wall():
    result = create_planner("C").plan(wall_grid(), (5, 5), (35, 5))
    assert result.success
    assert result.cells[0] == (5, 5) and result.cells[-1] == (35, 5)
    assert all(c[0] != 20 or c[1] >= 25 for c in result.cells)


def test_weighted_astar_expands_less_than_dijkstra_and_bounded_suboptimal():
    grid = wall_grid()
    weighted = create_planner("C").plan(grid, (5, 5), (35, 5))
    optimal = create_planner("D").plan(grid, (5, 5), (35, 5))
    astar = create_planner("B").plan(grid, (5, 5), (35, 5))
    assert weighted.expanded < astar.expanded < optimal.expanded
    assert astar.cost == pytest.approx(optimal.cost)
    assert weighted.cost <= 1.5 * optimal.cost + 1e-9


def test_no_corner_cutting_between_occupied_cells():
    data = np.zeros((5, 5), dtype=np.int16)
    data[1, 2] = 100
    data[2, 1] = 100
    grid = CostGrid(GridMap(1.0, 0.0, 0.0, data), safety_margin=0.0)
    result = create_planner("B").plan(grid, (1, 1), (2, 2))
    assert result.success
    assert (1, 1) in result.cells and len(result.cells) > 2
    for a, b in zip(result.cells, result.cells[1:]):
        if a[0] != b[0] and a[1] != b[1]:
            assert grid.traversable(b[0], a[1]) and grid.traversable(a[0], b[1])


def test_no_path_and_invalid_endpoints():
    data = np.zeros((10, 10), dtype=np.int16)
    data[:, 5] = 100
    grid = CostGrid(GridMap(0.1, 0.0, 0.0, data), safety_margin=0.0)
    planner = create_planner("C")
    result = planner.plan(grid, (1, 1), (8, 8))
    assert not result.success and result.reason == "no path" and result.expanded > 0
    assert planner.plan(grid, (1, 1), (5, 5)).reason == "goal blocked"
    assert planner.plan(grid, (5, 1), (8, 8)).reason == "start blocked"
    assert planner.plan(grid, (-1, 1), (8, 8)).reason == "start outside map"
    assert planner.plan(grid, (1, 1), (80, 8)).reason == "goal outside map"


def test_unknown_cells_cost_more():
    data = np.zeros((20, 30), dtype=np.int16)
    data[5:15, 5:25] = -1
    grid = CostGrid(GridMap(0.1, 0.0, 0.0, data), safety_margin=0.0, unknown_cost=5.0)
    result = create_planner("D").plan(grid, (0, 10), (29, 10))
    assert result.success
    assert not any(5 <= r < 15 and 5 <= c < 25 for c, r in result.cells)


def test_start_equals_goal():
    result = create_planner("C").plan(open_grid(), (3, 3), (3, 3))
    assert result.success and result.cells == [(3, 3)] and result.cost == 0
