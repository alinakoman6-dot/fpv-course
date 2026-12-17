from typing import List, Optional, Tuple

import pytest

from fpv_course.core.mission import (GUIDED_MODE, LAND_MODE, MissionConfig, MissionIO, MissionMachine,
                                     NavCommand, PlannerStatus)
from fpv_course.core.route import Route
from fpv_course.core.safety import SafetyVerdict
from fpv_course.sim.vehicle import SimVehicle, VehicleModel

ROUTE = Route("T", ((1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0)))


class FakeIO(MissionIO):
    def __init__(self, vehicle: SimVehicle) -> None:
        self.vehicle = vehicle
        self.goal: Optional[Tuple[int, Tuple[float, float]]] = None
        self.events: List[Tuple[str, dict]] = []
        self.safety_verdict: Optional[SafetyVerdict] = None
        self.planner: Optional[PlannerStatus] = None
        self.missing: List[str] = []
        self.stale_commands = False

    def now(self) -> float:
        return self.vehicle.now

    def publish_goal(self, index, target):
        self.goal = (index, target)

    def cancel_goal(self):
        self.goal = None

    def nav_command(self):
        if self.goal is None or self.stale_commands:
            return None
        pos = self.vehicle.true_position()
        dx, dy = self.goal[1][0] - pos[0], self.goal[1][1] - pos[1]
        d = max((dx * dx + dy * dy) ** 0.5, 1e-9)
        speed = min(0.7, 0.8 * d)
        return NavCommand(dx / d * speed, dy / d * speed, self.now())

    def planner_status(self):
        return self.planner

    def safety(self):
        return self.safety_verdict

    def emit(self, event, **data):
        self.events.append((event, data))

    def system_readiness(self):
        return list(self.missing)

    def names(self):
        return [e for e, _ in self.events]


def setup(model=None, **config):
    vehicle = SimVehicle((0.0, 0.0, 0.0), model or VehicleModel(position_noise=0.0))
    io = FakeIO(vehicle)
    cfg = MissionConfig(x_sign=1.0, y_sign=1.0, stabilize_time=0.5, waypoint_pause=0.3, hold_time=0.2,
                        **config)
    machine = MissionMachine(vehicle, io, ROUTE, cfg)
    return vehicle, io, machine


def run(vehicle, machine, seconds, dt=0.05, hook=None):
    machine.start() if machine.state is None else None
    steps = int(seconds / dt)
    for _ in range(steps):
        vehicle.step(dt)
        if hook:
            hook()
        machine.tick()
        if machine.finished:
            break


def test_full_mission_reaches_all_points_and_lands():
    vehicle, io, machine = setup()
    run(vehicle, machine, 120)
    assert machine.finished and machine.success
    assert len(machine.waypoint_results) == 4
    assert all(r["error"] <= 0.2 for r in machine.waypoint_results)
    assert not vehicle.flying and not vehicle.armed
    assert vehicle.mode == LAND_MODE
    names = io.names()
    assert names.index("takeoff_start") < names.index("navigate_start") < names.index("landing_started")
    assert names[-1] == "mission_end"
    sent_before = vehicle.commands_after_landing
    for _ in range(20):
        machine.tick()
    assert vehicle.commands_after_landing == sent_before


def test_targets_computed_from_start_pose():
    vehicle, io, machine = setup()
    vehicle.x, vehicle.y = 3.0, -2.0
    run(vehicle, machine, 0.5)
    assert machine.targets[0] == pytest.approx((4.0, -2.0))


def test_waits_until_system_ready_then_aborts_on_timeout():
    vehicle, io, machine = setup(ready_timeout=2.0)
    io.missing = ["map"]
    run(vehicle, machine, 5)
    assert machine.finished and not machine.success
    assert "system not ready" in machine.result_message
    assert not vehicle.armed


def test_prearm_retries_then_succeeds():
    vehicle, io, machine = setup(model=VehicleModel(prearm_failures=2, position_noise=0.0),
                                 prearm_retry_interval=0.2)
    run(vehicle, machine, 3)
    assert vehicle.prearm_calls == 3
    assert machine.state_name in ("TAKEOFF", "STABILIZE", "NAVIGATE")


def test_prearm_gives_up():
    vehicle, io, machine = setup(model=VehicleModel(prearm_failures=100, position_noise=0.0),
                                 prearm_retries=3, prearm_retry_interval=0.1)
    run(vehicle, machine, 5)
    assert machine.finished and "pre-arm failed" in machine.result_message


def test_arm_rejected_aborts_without_flight():
    vehicle, io, machine = setup(model=VehicleModel(reject_arm=True, position_noise=0.0))
    run(vehicle, machine, 5)
    assert machine.finished and not machine.success and "arming rejected" in machine.result_message
    assert not vehicle.flying


def test_service_timeout():
    vehicle, io, machine = setup(service_timeout=0.5)
    vehicle.set_mode = lambda mode, done: None
    run(vehicle, machine, 3)
    assert machine.finished and "service timeout" in machine.result_message


def test_takeoff_timeout_triggers_emergency_landing():
    vehicle, io, machine = setup(model=VehicleModel(climb_rate=0.01, position_noise=0.0), takeoff_timeout=2.0)
    run(vehicle, machine, 60)
    names = io.names()
    assert "failsafe" in names and machine.finished and not machine.success
    assert "takeoff timeout" in machine.result_message
    assert not vehicle.flying


def test_no_path_timeout_lands():
    vehicle, io, machine = setup(no_path_timeout=1.0)

    def hook():
        if machine.state_name == "NAVIGATE":
            io.planner = PlannerStatus("NO_PATH", io.now(), "no path", 2.0)
    run(vehicle, machine, 60, hook=hook)
    assert machine.finished and not machine.success
    assert "no path to waypoint 1" in machine.result_message
    assert vehicle.mode == LAND_MODE


def test_critical_obstacle_holds_then_lands():
    vehicle, io, machine = setup(obstacle_hold_timeout=1.0)

    def hook():
        if machine.state_name == "NAVIGATE":
            io.safety_verdict = SafetyVerdict("CRITICAL", ["obstacle_too_close"], 0.2)
    run(vehicle, machine, 60, hook=hook)
    assert "obstacle_critical" in io.names()
    assert "critical distance" in machine.result_message


def test_data_loss_triggers_failsafe():
    vehicle, io, machine = setup()

    def hook():
        if machine.state_name == "STABILIZE":
            io.safety_verdict = SafetyVerdict("CRITICAL", ["scan_timeout"], None)
    run(vehicle, machine, 60, hook=hook)
    assert "critical data lost: scan_timeout" in machine.result_message


def test_unexpected_disarm_stops_commands():
    vehicle, io, machine = setup()

    def hook():
        if machine.state_name == "NAVIGATE" and vehicle.armed:
            vehicle.disarm()
            vehicle._flying = False
    run(vehicle, machine, 60, hook=hook)
    assert machine.finished and "disarmed unexpectedly" in machine.result_message


def test_stale_follower_commands_mean_zero_velocity():
    vehicle, io, machine = setup(segment_timeout=3.0)
    io.stale_commands = True
    run(vehicle, machine, 60)
    assert "segment 1 timeout" in machine.result_message
    assert vehicle.cmd[0] == 0.0 and vehicle.cmd[1] == 0.0


def test_mission_timeout():
    vehicle, io, machine = setup(mission_timeout=3.0)
    run(vehicle, machine, 60)
    assert "mission timeout" in machine.result_message


def test_internal_error_goes_to_failsafe():
    vehicle, io, machine = setup()

    def hook():
        if machine.state_name == "NAVIGATE":
            io.nav_command = lambda: (_ for _ in ()).throw(RuntimeError("boom"))
    run(vehicle, machine, 60, hook=hook)
    assert "internal error" in machine.result_message


def test_speed_is_clipped():
    vehicle, io, machine = setup(max_speed=0.5)
    machine.start_pose = (0.0, 0.0, 0.0)
    vehicle._armed = True
    machine.send(3.0, 4.0)
    assert (vehicle.cmd[0] ** 2 + vehicle.cmd[1] ** 2) ** 0.5 == pytest.approx(0.5)
    assert machine.snapshot()["state"] == "NONE"


def test_mission_config_validation():
    with pytest.raises(ValueError):
        MissionConfig(tolerance=0)
    with pytest.raises(ValueError):
        MissionConfig(altitude=-1)
    assert GUIDED_MODE == 4 and LAND_MODE == 9
