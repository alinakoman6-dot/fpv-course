import numpy as np
import pytest

from fpv_course.core.grid_map import CostGrid, GridMap, inflate, shift


def make_grid(width=20, height=10, resolution=0.1, value=0):
    return GridMap(resolution, -1.0, -0.5, np.full((height, width), value, dtype=np.int16))


def test_world_cell_conversion_formulas_5_6():
    grid = make_grid()
    assert grid.world_to_cell(-1.0, -0.5) == (0, 0)
    assert grid.world_to_cell(-0.951, -0.451) == (0, 0)
    assert grid.world_to_cell(-0.89, -0.39) == (1, 1)
    assert grid.world_to_cell(-1.01, -0.5) == (-1, 0)
    x, y = grid.cell_to_world(3, 2)
    assert (x, y) == pytest.approx((-0.65, -0.25))
    assert grid.world_to_cell(x, y) == (3, 2)


def test_from_flat_and_bounds():
    grid = GridMap.from_flat(3, 2, 0.5, 0.0, 0.0, [0, 100, -1, 0, 0, 0])
    assert grid.width == 3 and grid.height == 2
    assert grid.value(1, 0) == 100
    assert grid.value(5, 5) == -1
    with pytest.raises(ValueError):
        GridMap.from_flat(3, 3, 0.5, 0, 0, [0])
    with pytest.raises(ValueError):
        GridMap(0.0, 0, 0, np.zeros((2, 2)))
    with pytest.raises(ValueError):
        GridMap(0.1, 0, 0, np.zeros(4))


def test_downsample_keeps_obstacles_and_unknown():
    data = np.full((4, 4), -1, dtype=np.int16)
    data[0, 0] = 0
    data[3, 3] = 100
    grid = GridMap(0.05, 0.0, 0.0, data)
    small = grid.downsample(0.1, 65)
    assert small.resolution == pytest.approx(0.1)
    assert small.data.tolist() == [[0, -1], [-1, 100]]
    same = grid.downsample(0.05, 65)
    assert same.data.shape == (4, 4)


def test_shift_and_inflate_disk():
    mask = np.zeros((11, 11), dtype=bool)
    mask[5, 5] = True
    assert shift(mask, 1, 0)[6, 5]
    assert not shift(mask, 20, 0).any()
    inflated = inflate(mask, 2.5)
    assert inflated[5, 7] and inflated[7, 5] and inflated[6, 7]
    assert not inflated[7, 7]
    assert inflated.sum() == 21
    assert (inflate(mask, 0) == mask).all()


def test_cost_grid_margin_and_unknown_cost():
    grid = make_grid(30, 30)
    grid.data[15, 15] = 100
    grid.data[0:3, 0:3] = -1
    cost = CostGrid(grid, safety_margin=0.3, allow_unknown=True, unknown_cost=3.0)
    assert not cost.traversable(15, 18)
    assert cost.traversable(15, 20)
    assert cost.cell_cost(0, 0) == 3.0 and cost.cell_cost(10, 10) == 1.0
    strict = CostGrid(grid, safety_margin=0.3, allow_unknown=False)
    assert not strict.traversable(0, 0)


def test_segment_checks_and_nearest_free():
    grid = make_grid(30, 30)
    grid.data[10:20, 15] = 100
    cost = CostGrid(grid, safety_margin=0.1, check_margin=0.0)
    assert not cost.segment_free((5, 15), (25, 15))
    assert cost.segment_free((5, 2), (25, 2))
    assert not cost.segment_free((5, 2), (40, 2))
    assert cost.segment_clear_for_check((5, 2), (25, 2))
    assert not cost.segment_clear_for_check((5, 15), (25, 15))
    nearest = cost.nearest_traversable((15, 15), 5)
    assert nearest is not None and cost.traversable(*nearest)
    assert cost.nearest_traversable((3, 3), 2) == (3, 3)
    assert cost.is_lethal(15, 12) and not cost.is_lethal(0, 0)


def test_nearest_free_none_when_enclosed():
    grid = make_grid(10, 10, value=100)
    cost = CostGrid(grid, safety_margin=0.0)
    assert cost.nearest_traversable((5, 5), 3) is None
