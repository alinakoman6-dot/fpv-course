from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence, Tuple

from fpv_course.core.geometry import clamp, waypoint_error
from fpv_course.core.mission.config import MissionConfig
from fpv_course.core.mission.interfaces import MissionIO, VehicleInterface
from fpv_course.core.mission.states import (DoneState, FailsafeState, MissionState,
                                            WaitReadyState)
from fpv_course.core.route import Route


class MissionMachine:
    TERMINAL = ("FAILSAFE", "DONE")

    def __init__(self, vehicle: VehicleInterface, io: MissionIO, route: Route,
                 config: MissionConfig) -> None:
        self.vehicle = vehicle
        self.io = io
        self.route = route
        self.config = config
        self.state: Optional[MissionState] = None
        self.start_pose: Optional[Tuple[float, float, float]] = None
        self.targets: List[Tuple[float, float]] = []
        self.waypoint_index = -1
        self.waypoint_results: List[Dict[str, object]] = []
        self.takeoff_time: Optional[float] = None
        self.mission_started: Optional[float] = None
        self.finished = False
        self.success = False
        self.result_message = ""

    @property
    def state_name(self) -> str:
        return self.state.name if self.state else "NONE"

    def start(self) -> None:
        self.transition(WaitReadyState(self))

    def transition(self, state: MissionState) -> None:
        previous = self.state_name
        self.state = state
        self.io.emit("state", previous=previous, state=state.name,
                     waypoint=self.waypoint_index + 1 if self.waypoint_index >= 0 else 0)
        self.io.log("info", f"state {previous} -> {state.name}")
        state.enter()

    def tick(self) -> None:
        if self.finished or self.state is None:
            return
        try:
            self.state.update()
        except Exception as error:
            self.io.log("error", f"unhandled error in {self.state_name}: {error!r}")
            if self.state_name not in self.TERMINAL:
                self.failsafe(f"internal error: {error!r}")
            else:
                self.complete(False, f"internal error: {error!r}")

    def begin_mission(self, position: Sequence[float]) -> None:
        self.start_pose = (float(position[0]), float(position[1]), float(position[2]))
        self.targets = self.route.absolute_targets(self.start_pose, self.config.x_sign, self.config.y_sign)
        self.mission_started = self.io.now()
        self.io.emit("mission_start", route=self.route.code, start=list(self.start_pose),
                     targets=[list(t) for t in self.targets])

    def mark_takeoff(self) -> None:
        self.takeoff_time = self.io.now()
        self.io.emit("takeoff_start", altitude=self.config.altitude)

    def altitude_above_start(self) -> float:
        position = self.vehicle.position()
        if position is None or self.start_pose is None:
            return 0.0
        return position[2] - self.start_pose[2]

    def vertical_command(self) -> float:
        if self.start_pose is None:
            return 0.0
        error = self.config.altitude - self.altitude_above_start()
        limit = self.config.max_vertical_speed
        return clamp(self.config.altitude_kp * error, -limit, limit)

    def send(self, vx: float, vy: float) -> None:
        speed = math.hypot(vx, vy)
        if speed > self.config.max_speed > 0:
            scale = self.config.max_speed / speed
            vx, vy = vx * scale, vy * scale
        self.vehicle.send_velocity(vx, vy, self.vertical_command())

    def check_flight_health(self) -> bool:
        if not self.vehicle.armed:
            self.abort("drone disarmed unexpectedly")
            return True
        now = self.io.now()
        if self.mission_started is not None and now - self.mission_started > self.config.mission_timeout:
            self.failsafe("mission timeout")
            return True
        safety = self.io.safety()
        if safety is not None and safety.data_loss:
            self.failsafe("critical data lost: " + ", ".join(safety.reasons))
            return True
        return False

    def record_waypoint(self, index: int, error_at_reach: float) -> None:
        position = self.vehicle.position()
        target = self.targets[index]
        error = waypoint_error(position, target)
        record = {
            "index": index + 1,
            "target": [round(target[0], 4), round(target[1], 4)],
            "actual": [round(position[0], 4), round(position[1], 4)],
            "error": round(error, 4),
            "error_at_reach": round(error_at_reach, 4),
            "time": round(self.io.now() - (self.takeoff_time or 0.0), 3),
        }
        self.waypoint_results.append(record)
        self.io.emit("waypoint_result", **record)
        self.io.log("info", f"waypoint {index + 1}: e = {error:.3f} m")

    def failsafe(self, reason: str) -> None:
        if self.state_name in self.TERMINAL:
            return
        self.transition(FailsafeState(self, reason))

    def abort(self, reason: str) -> None:
        if self.vehicle.flying and self.vehicle.armed:
            self.failsafe(reason)
            return
        self.complete(False, reason)

    def complete(self, success: bool, message: str) -> None:
        if self.finished:
            return
        self.success = success
        self.result_message = message
        self.transition(DoneState(self))
        self.finished = True
        self.io.emit("mission_end", success=success, message=message,
                     waypoints_reached=len(self.waypoint_results), waypoints_total=len(self.targets))
        self.io.log("info" if success else "error", f"mission finished: {message}")

    def snapshot(self) -> dict:
        target = None
        if 0 <= self.waypoint_index < len(self.targets):
            target = list(self.targets[self.waypoint_index])
        return {"state": self.state_name, "waypoint": self.waypoint_index + 1,
                "waypoints_total": len(self.targets), "target": target,
                "finished": self.finished, "success": self.success}
