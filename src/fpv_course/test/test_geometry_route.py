import math

import pytest

from fpv_course.core.geometry import (closest_point_index, count_turns, distance, is_within_tolerance,
                                      normalize_angle, path_length, turn_angle, waypoint_error,
                                      yaw_from_quaternion)
from fpv_course.core.route import Route, RouteError, route_from_dict

R09 = {"code": "R09", "waypoints": [[4.6, 0.5], [6.4, -1.4], [8.2, -0.4], [7.0, 0.8], [4.6, 1.4]]}


def test_waypoint_error_matches_formula_8():
    assert waypoint_error((1.0, 2.0), (4.0, 6.0)) == pytest.approx(5.0)
    assert waypoint_error((0.0, 0.0), (0.0, 0.0)) == 0.0


@pytest.mark.parametrize("actual,expected", [((0.2, 0.0), True), ((0.2001, 0.0), False), ((0.1, 0.1), True)])
def test_tolerance_boundary(actual, expected):
    assert is_within_tolerance(actual, (0.0, 0.0), 0.2) is expected


def test_path_length_and_turns():
    pts = [(0, 0), (3, 0), (3, 4), (3, 8)]
    assert path_length(pts) == pytest.approx(11.0)
    assert count_turns(pts) == 1
    assert count_turns([(0, 0), (1, 0)]) == 0


def test_turn_angle_and_normalize():
    assert turn_angle((0, 0), (1, 0), (1, 1)) == pytest.approx(math.pi / 2)
    assert turn_angle((0, 0), (0, 0), (1, 1)) == 0.0
    assert normalize_angle(3 * math.pi) == pytest.approx(math.pi)


def test_yaw_from_quaternion():
    half = math.radians(90) / 2
    assert yaw_from_quaternion(0, 0, math.sin(half), math.cos(half)) == pytest.approx(math.pi / 2)


def test_closest_point_projection():
    index, point = closest_point_index([(0, 0), (10, 0), (10, 10)], (4, 2))
    assert index == 0
    assert point == pytest.approx((4.0, 0.0))
    assert distance(point, (4, 2)) == pytest.approx(2.0)


def test_route_r09_targets_follow_formulas_3_4():
    route = route_from_dict(R09)
    targets = route.absolute_targets((1.0, 2.0), x_sign=-1.0, y_sign=-1.0)
    assert len(route) == 5
    assert targets[0] == pytest.approx((1.0 - 4.6, 2.0 - 0.5))
    assert targets[-1] == pytest.approx((1.0 - 4.6, 2.0 - 1.4))


def test_route_sign_is_configurable():
    route = route_from_dict(R09)
    assert route.absolute_targets((0, 0), 1.0, 1.0)[1] == pytest.approx((6.4, -1.4))


def test_route_accepts_dict_waypoints():
    route = route_from_dict({"code": "X", "waypoints": [{"dx": 1, "dy": 0}] * 4})
    assert route.offsets[0] == (1.0, 0.0)


@pytest.mark.parametrize("data", [{"waypoints": [[1, 1]] * 3}, {"code": "x"}, {"waypoints": [[1]] * 4},
                                  {"waypoints": [{"dx": 1}] * 4}, []])
def test_route_validation_errors(data):
    with pytest.raises(RouteError):
        route_from_dict(data)


def test_route_minimum_points_constructor():
    with pytest.raises(RouteError):
        Route("short", ((0.0, 0.0),))
