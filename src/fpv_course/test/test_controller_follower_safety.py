import math

import numpy as np
import pytest

from fpv_course.core.follower import ARRIVED, BLOCKED, FOLLOWING, IDLE, FollowerConfig, PathFollower
from fpv_course.core.grid_map import GridMap
from fpv_course.core.lidar import min_range_in_sector, min_valid_range, obstacle_ahead, valid_mask
from fpv_course.core.planner_controller import ControllerConfig, PlannerController
from fpv_course.core.planners import create_planner
from fpv_course.core.planning import PathPlanningService, PlanningConfig
from fpv_course.core.safety import CRITICAL, OK, WARN, SafetyConfig, SafetyMonitor


def open_map(blocked_column=None):
    data = np.zeros((60, 100), dtype=np.int16)
    if blocked_column is not None:
        data[:, blocked_column] = 100
    return GridMap(0.1, 0.0, 0.0, data)


def make_controller(**kwargs):
    svc = PathPlanningService(PlanningConfig(safety_margin=0.3, block_check_margin=0.2), create_planner("C"))
    return PlannerController(svc, ControllerConfig(**kwargs))


def kinds(actions):
    return [a.kind for a in actions]


def test_controller_waits_for_map_then_plans():
    ctrl = make_controller()
    ctrl.set_goal((8.0, 3.0), 1)
    assert ctrl.step(0.0, (1.0, 3.0)) == []
    assert ctrl.status_report(0.0)["status"] == "WAITING"
    ctrl.on_map(open_map(), (1.0, 3.0), 0.0)
    actions = ctrl.step(0.1, (1.0, 3.0))
    assert kinds(actions) == ["path"]
    assert actions[0].path.stats["kind"] == "initial"
    assert ctrl.status_report(0.1)["status"] == "OK"
    assert ctrl.step(0.2, (1.0, 3.0)) == []


def test_same_goal_is_ignored_new_goal_clears_path():
    ctrl = make_controller()
    ctrl.on_map(open_map(), None, 0.0)
    ctrl.set_goal((8.0, 3.0), 1)
    ctrl.step(0.0, (1.0, 3.0))
    assert ctrl.set_goal((8.0, 3.0), 1) == []
    assert kinds(ctrl.set_goal((5.0, 1.0), 2)) == ["clear"]
    assert kinds(ctrl.cancel()) == []
    assert ctrl.status == "IDLE"


def test_obstacle_on_path_triggers_stop_and_replan():
    ctrl = make_controller(replan_delay=1.0, urgent_distance=5.0)
    ctrl.on_map(open_map(), None, 0.0)
    ctrl.set_goal((8.0, 3.0), 1)
    ctrl.step(0.0, (1.0, 3.0))
    blocked = open_map()
    blocked.data[20:40, 50] = 100
    actions = ctrl.on_map(blocked, (1.0, 3.0), 1.0)
    assert kinds(actions) == ["clear", "event"]
    assert actions[1].reason == "path_invalidated"
    assert ctrl.step(1.5, (1.0, 3.0)) == []
    actions = ctrl.step(2.1, (1.0, 3.0))
    assert kinds(actions) == ["path"]
    assert actions[0].path.stats["kind"] == "replan"
    assert ctrl.replan_count == 1


def test_far_conflict_replans_without_stopping():
    ctrl = make_controller(urgent_distance=0.5)
    ctrl.on_map(open_map(), None, 0.0)
    ctrl.set_goal((8.0, 3.0), 1)
    ctrl.step(0.0, (1.0, 3.0))
    blocked = open_map()
    blocked.data[20:40, 60] = 100
    actions = ctrl.on_map(blocked, (1.0, 3.0), 1.0)
    assert kinds(actions) == ["event"] and actions[0].reason == "path_conflict_ahead"
    assert ctrl.current_path is not None
    assert kinds(ctrl.step(1.1, (1.0, 3.0))) == ["path"]


def test_lidar_block_is_rate_limited():
    ctrl = make_controller(blocked_replan_interval=1.0, replan_delay=0.0)
    ctrl.on_map(open_map(), None, 0.0)
    assert ctrl.on_blocked(0.0) == []
    ctrl.set_goal((8.0, 3.0), 1)
    ctrl.step(0.0, (1.0, 3.0))
    assert kinds(ctrl.on_blocked(1.0)) == ["clear", "event"]
    assert ctrl.on_blocked(1.2) == []


def test_no_path_reported_with_duration():
    ctrl = make_controller(retry_interval=0.5)
    ctrl.on_map(open_map(blocked_column=50), None, 0.0)
    ctrl.set_goal((8.0, 3.0), 1)
    assert kinds(ctrl.step(0.0, (1.0, 3.0))) == ["no_path"]
    assert ctrl.step(0.2, (1.0, 3.0)) == []
    ctrl.step(1.0, (1.0, 3.0))
    report = ctrl.status_report(3.0)
    assert report["status"] == "NO_PATH" and report["no_path_for"] == pytest.approx(3.0)
    assert ctrl.current_points() == []


def follower(**kwargs):
    return PathFollower(FollowerConfig(**kwargs))


def test_follower_respects_speed_limit_and_slows_down():
    f = follower(max_speed=0.7, kp=0.8)
    f.set_path([(0, 0), (10, 0)])
    far = f.update((0.0, 0.0))
    assert far.state == FOLLOWING and math.hypot(far.vx, far.vy) == pytest.approx(0.7)
    near = f.update((9.6, 0.0))
    assert math.hypot(near.vx, near.vy) < 0.7
    assert near.vx > 0


def test_follower_switches_vertices_and_slows_at_corners():
    f = follower(switch_radius=0.3, slowdown_distance=1.0, corner_slowdown=0.6)
    f.set_path([(0, 0), (5, 0), (5, 5)])
    straight = f.update((2.0, 0.0)).speed
    corner = f.update((4.5, 0.0))
    assert corner.speed < straight
    assert f.update((4.8, 0.0)).target_index == 2


def test_follower_arrival_hysteresis_and_idle():
    f = follower(arrive_radius=0.1)
    assert f.update((0, 0)).state == IDLE
    f.set_path([(0, 0), (1, 0)])
    assert f.update((0.95, 0.0)).state == ARRIVED
    assert f.update((1.2, 0.0)).state == ARRIVED
    assert f.update((1.5, 0.0)).state == FOLLOWING
    f.clear()
    assert not f.has_path and f.intended_direction((0, 0)) == (0.0, 0.0)


def test_follower_blocks_on_close_obstacle():
    f = follower(stop_distance=0.6)
    f.set_path([(0, 0), (5, 0)])
    command = f.update((1.0, 0.0), obstacle_distance=0.4)
    assert command.state == BLOCKED and command.vx == 0 and command.vy == 0
    assert f.update((1.0, 0.0), obstacle_distance=2.0).state == FOLLOWING


def test_follower_config_validation():
    with pytest.raises(ValueError):
        FollowerConfig(max_speed=0.5, min_speed=0.6)


def test_lidar_helpers():
    ranges = [1.0, float("inf"), 0.05, float("nan"), 3.0, 0.5, 2.0, 2.0]
    assert valid_mask(ranges, 0.1, 10).tolist() == [True, False, False, False, True, True, True, True]
    assert min_valid_range(ranges, 0.1, 10) == 0.5
    assert min_valid_range([float("inf")], 0.1, 10) is None
    angle_min, inc = -math.pi, 2 * math.pi / 8
    assert min_range_in_sector(ranges, angle_min, inc, 0.1, 10, 0.0, 0.1) == 3.0
    assert min_range_in_sector([], angle_min, inc, 0.1, 10, 0.0, 0.1) is None
    assert min_range_in_sector(ranges, angle_min, inc, 0.1, 10, -3 * math.pi / 4, 0.1) is None
    assert obstacle_ahead(ranges, angle_min, inc, 0.1, 10, (1.0, 0.0), 0.0, 10) == 3.0
    assert obstacle_ahead(ranges, angle_min, inc, 0.1, 10, (0.0, 1.0), math.pi / 2, 10) == 3.0
    assert obstacle_ahead(ranges, angle_min, inc, 0.1, 10, (0.0, 0.0), 0.0, 10) is None


def test_safety_timeouts_and_distances():
    mon = SafetyMonitor(SafetyConfig(odom_timeout=1, scan_timeout=1, map_timeout=5, pose_timeout=1,
                                     status_timeout=0, critical_distance=0.35, warn_distance=0.6))
    verdict = mon.evaluate(0.0)
    assert verdict.level == CRITICAL and "no_odometry" in verdict.reasons and verdict.data_loss
    for source in ("odometry", "pose", "map", "status"):
        mon.note(source, 10.0)
    mon.note_scan(10.0, 2.0)
    assert mon.evaluate(10.5).level == OK
    mon.note_scan(10.6, 0.5)
    assert mon.evaluate(10.7).level == WARN
    mon.note_scan(10.8, 0.3)
    v = mon.evaluate(10.9)
    assert v.level == CRITICAL and v.obstacle_critical and not v.data_loss
    late = mon.evaluate(30.0)
    assert "odometry_timeout" in late.reasons and "status_timeout" not in late.reasons
    assert late.to_dict()["level"] == CRITICAL
    with pytest.raises(KeyError):
        mon.note("gps", 1.0)


def test_safety_map_optional():
    mon = SafetyMonitor(SafetyConfig(require_map=False))
    assert "map" not in mon.timeouts()
