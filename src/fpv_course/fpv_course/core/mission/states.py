from __future__ import annotations

from typing import TYPE_CHECKING, Callable, Optional, Tuple

from fpv_course.core.geometry import waypoint_error
from fpv_course.core.mission.interfaces import GUIDED_MODE, LAND_MODE

if TYPE_CHECKING:
    from fpv_course.core.mission.machine import MissionMachine


class MissionState:
    name = "BASE"

    def __init__(self, machine: "MissionMachine") -> None:
        self.m = machine
        self.entered_at = 0.0

    def enter(self) -> None:
        self.entered_at = self.m.io.now()
        self.on_enter()

    def on_enter(self) -> None:
        pass

    def update(self) -> None:
        pass

    def elapsed(self) -> float:
        return self.m.io.now() - self.entered_at


class ServiceState(MissionState):
    def __init__(self, machine: "MissionMachine") -> None:
        super().__init__(machine)
        self.result: Optional[Tuple[bool, str]] = None
        self.request_time = 0.0
        self.waiting = False

    def on_enter(self) -> None:
        self.send_request()

    def send_request(self) -> None:
        self.result = None
        self.waiting = True
        self.request_time = self.m.io.now()
        self.request(self._store)

    def _store(self, ok: bool, message: str = "") -> None:
        self.result = (bool(ok), message)

    def request(self, done: Callable[[bool, str], None]) -> None:
        raise NotImplementedError

    def on_success(self) -> None:
        raise NotImplementedError

    def on_failure(self, message: str) -> None:
        raise NotImplementedError

    def update(self) -> None:
        if not self.waiting:
            self.while_idle()
            return
        if self.result is None:
            if self.m.io.now() - self.request_time > self.m.config.service_timeout:
                self.waiting = False
                self.on_failure(f"{self.name}: service timeout")
            return
        ok, message = self.result
        self.waiting = False
        if ok:
            self.on_success()
        else:
            self.on_failure(message)

    def while_idle(self) -> None:
        pass


class WaitReadyState(MissionState):
    name = "WAIT_READY"

    def __init__(self, machine: "MissionMachine") -> None:
        super().__init__(machine)
        self.last_report = -1e9

    def update(self) -> None:
        ready, missing = self.m.vehicle.readiness()
        missing = list(missing) + list(self.m.io.system_readiness())
        position = self.m.vehicle.position()
        if ready and not missing and position is not None:
            self.m.begin_mission(position)
            self.m.transition(PrearmState(self.m))
            return
        now = self.m.io.now()
        if now - self.last_report > 5.0:
            self.last_report = now
            self.m.io.log("info", f"waiting for: {', '.join(missing) or 'vehicle'}")
        if self.elapsed() > self.m.config.ready_timeout:
            self.m.abort(f"system not ready: {', '.join(missing) or 'vehicle'}")


class PrearmState(ServiceState):
    name = "PREARM"

    def __init__(self, machine: "MissionMachine") -> None:
        super().__init__(machine)
        self.attempts = 0
        self.retry_at: Optional[float] = None

    def request(self, done) -> None:
        self.attempts += 1
        self.m.vehicle.prearm_check(done)

    def on_success(self) -> None:
        self.m.transition(GuidedState(self.m))

    def on_failure(self, message: str) -> None:
        if self.attempts >= self.m.config.prearm_retries:
            self.m.abort(f"pre-arm failed: {message}")
            return
        self.retry_at = self.m.io.now() + self.m.config.prearm_retry_interval

    def while_idle(self) -> None:
        if self.retry_at is not None and self.m.io.now() >= self.retry_at:
            self.retry_at = None
            self.send_request()


class GuidedState(ServiceState):
    name = "GUIDED"

    def request(self, done) -> None:
        self.m.vehicle.set_mode(GUIDED_MODE, done)

    def on_success(self) -> None:
        self.m.transition(ArmingState(self.m))

    def on_failure(self, message: str) -> None:
        self.m.abort(f"could not enable GUIDED: {message}")


class ArmingState(ServiceState):
    name = "ARMING"

    def request(self, done) -> None:
        self.m.vehicle.arm(done)

    def on_success(self) -> None:
        self.m.transition(TakeoffState(self.m))

    def on_failure(self, message: str) -> None:
        self.m.abort(f"arming rejected: {message}")


class TakeoffState(ServiceState):
    name = "TAKEOFF"

    def request(self, done) -> None:
        self.m.vehicle.takeoff(self.m.config.altitude, done)

    def on_success(self) -> None:
        self.m.mark_takeoff()

    def on_failure(self, message: str) -> None:
        if self.m.vehicle.flying:
            self.m.failsafe(f"takeoff rejected: {message}")
        else:
            self.m.abort(f"takeoff rejected: {message}")

    def while_idle(self) -> None:
        if not self.m.vehicle.armed and self.elapsed() > 2.0:
            self.m.abort("disarmed during takeoff")
            return
        if self.m.altitude_above_start() >= self.m.config.altitude - self.m.config.altitude_reached_margin:
            self.m.transition(StabilizeState(self.m))
        elif self.elapsed() > self.m.config.takeoff_timeout:
            self.m.failsafe("takeoff timeout")


class StabilizeState(MissionState):
    name = "STABILIZE"

    def update(self) -> None:
        if self.m.check_flight_health():
            return
        self.m.send(0.0, 0.0)
        if self.elapsed() >= self.m.config.stabilize_time:
            self.m.transition(NavigateState(self.m, 0))


class NavigateState(MissionState):
    name = "NAVIGATE"

    def __init__(self, machine: "MissionMachine", index: int) -> None:
        super().__init__(machine)
        self.index = index
        self.inside_since: Optional[float] = None
        self.obstacle_since: Optional[float] = None

    def on_enter(self) -> None:
        self.m.waypoint_index = self.index
        target = self.m.targets[self.index]
        self.m.io.publish_goal(self.index + 1, target)
        self.m.io.emit("navigate_start", index=self.index + 1, target=list(target))

    def update(self) -> None:
        m, cfg, now = self.m, self.m.config, self.m.io.now()
        if m.check_flight_health():
            return
        if self.elapsed() > cfg.segment_timeout:
            m.failsafe(f"segment {self.index + 1} timeout")
            return
        safety = m.io.safety()
        if safety is not None and safety.obstacle_critical:
            if self.obstacle_since is None:
                self.obstacle_since = now
                m.io.emit("obstacle_critical", min_range=safety.min_range)
            m.send(0.0, 0.0)
            if now - self.obstacle_since > cfg.obstacle_hold_timeout:
                m.failsafe("obstacle closer than critical distance")
            return
        self.obstacle_since = None
        status = m.io.planner_status()
        if (status is not None and status.status == "NO_PATH" and status.no_path_for is not None
                and status.no_path_for >= cfg.no_path_timeout):
            m.failsafe(f"no path to waypoint {self.index + 1}: {status.reason}")
            return

        position = m.vehicle.position()
        target = m.targets[self.index]
        error = waypoint_error(position, target)
        if error <= cfg.tolerance:
            if self.inside_since is None:
                self.inside_since = now
            if now - self.inside_since >= cfg.hold_time:
                m.transition(WaypointHoldState(m, self.index, error))
                return
        else:
            self.inside_since = None

        command = m.io.nav_command()
        if command is not None and now - command.stamp <= cfg.cmd_timeout:
            m.send(command.vx, command.vy)
        else:
            m.send(0.0, 0.0)


class WaypointHoldState(MissionState):
    name = "WAYPOINT_HOLD"

    def __init__(self, machine: "MissionMachine", index: int, error_at_reach: float) -> None:
        super().__init__(machine)
        self.index = index
        self.error_at_reach = error_at_reach

    def on_enter(self) -> None:
        self.m.send(0.0, 0.0)
        self.m.io.emit("waypoint_reached", index=self.index + 1, error=round(self.error_at_reach, 4))

    def update(self) -> None:
        if self.m.check_flight_health():
            return
        self.m.send(0.0, 0.0)
        if self.elapsed() < self.m.config.waypoint_pause:
            return
        self.m.record_waypoint(self.index, self.error_at_reach)
        if self.index + 1 < len(self.m.targets):
            self.m.transition(NavigateState(self.m, self.index + 1))
        else:
            self.m.io.cancel_goal()
            self.m.transition(LandingState(self.m))


class LandingState(ServiceState):
    name = "LANDING"

    def request(self, done) -> None:
        self.m.vehicle.set_mode(LAND_MODE, done)

    def on_success(self) -> None:
        self.m.io.emit("landing_started")

    def on_failure(self, message: str) -> None:
        self.m.complete(False, f"could not enable LAND: {message}")

    def while_idle(self) -> None:
        if not self.m.vehicle.flying:
            self.m.complete(True, "mission completed")
        elif self.elapsed() > self.m.config.landing_timeout:
            self.m.complete(False, "landing timeout")


class FailsafeState(ServiceState):
    name = "FAILSAFE"

    def __init__(self, machine: "MissionMachine", reason: str) -> None:
        super().__init__(machine)
        self.reason = reason

    def on_enter(self) -> None:
        self.m.io.cancel_goal()
        self.m.io.emit("failsafe", reason=self.reason)
        self.m.io.log("error", f"FAILSAFE: {self.reason}")
        if not self.m.vehicle.flying:
            self.m.complete(False, self.reason)
            return
        self.m.vehicle.send_velocity(0.0, 0.0, 0.0)
        self.send_request()

    def request(self, done) -> None:
        self.m.vehicle.set_mode(LAND_MODE, done)

    def on_success(self) -> None:
        self.m.io.emit("emergency_landing")

    def on_failure(self, message: str) -> None:
        self.m.complete(False, f"{self.reason}; LAND failed: {message}")

    def while_idle(self) -> None:
        if not self.m.vehicle.flying:
            self.m.complete(False, self.reason)
        elif self.elapsed() > self.m.config.landing_timeout:
            self.m.complete(False, f"{self.reason}; emergency landing timeout")


class DoneState(MissionState):
    name = "DONE"
