from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

import numpy as np

from fpv_course.core.mission.interfaces import GUIDED_MODE, LAND_MODE, ResultCallback, VehicleInterface


@dataclass
class VehicleModel:
    tau: float = 0.45
    max_accel: float = 1.5
    climb_rate: float = 0.6
    land_rate: float = 0.5
    service_delay: float = 0.2
    position_noise: float = 0.01
    command_timeout: float = 1.0
    drone_radius: float = 0.25
    prearm_failures: int = 0
    reject_arm: bool = False


class SimVehicle(VehicleInterface):
    def __init__(self, start: Tuple[float, float, float], model: Optional[VehicleModel] = None,
                 seed: int = 0) -> None:
        self.model = model or VehicleModel()
        self.rng = np.random.default_rng(seed)
        self.x, self.y, self.z = start
        self.ground_z = start[2]
        self.vx = self.vy = self.vz = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = -math.inf
        self.mode = 0
        self._armed = False
        self._flying = False
        self.takeoff_target: Optional[float] = None
        self.now = 0.0
        self.pending: List[Tuple[float, Callable[[], None]]] = []
        self.prearm_calls = 0
        self.commands_after_landing = 0
        self.landed_at: Optional[float] = None
        self.ready = True

    def readiness(self) -> Tuple[bool, List[str]]:
        return (self.ready, [] if self.ready else ["ardupilot"])

    def _schedule(self, callback: Callable[[], None]) -> None:
        self.pending.append((self.now + self.model.service_delay, callback))

    def prearm_check(self, done: ResultCallback) -> None:
        self.prearm_calls += 1
        ok = self.prearm_calls > self.model.prearm_failures
        self._schedule(lambda: done(ok, "" if ok else "EKF not ready"))

    def set_mode(self, mode: int, done: ResultCallback) -> None:
        def apply() -> None:
            self.mode = mode
            done(True, "")
        self._schedule(apply)

    def arm(self, done: ResultCallback) -> None:
        def apply() -> None:
            if self.model.reject_arm or self.mode != GUIDED_MODE:
                done(False, "arming rejected")
                return
            self._armed = True
            done(True, "")
        self._schedule(apply)

    def takeoff(self, altitude: float, done: ResultCallback) -> None:
        def apply() -> None:
            if not self._armed:
                done(False, "not armed")
                return
            self.takeoff_target = self.ground_z + altitude
            self._flying = True
            done(True, "")
        self._schedule(apply)

    def send_velocity(self, vx: float, vy: float, vz: float) -> None:
        if not self._armed:
            self.commands_after_landing += 1
            return
        self.cmd = (float(vx), float(vy), float(vz))
        self.cmd_time = self.now

    def position(self) -> Optional[Tuple[float, float, float]]:
        noise = self.model.position_noise
        return (self.x + float(self.rng.normal(0, noise)), self.y + float(self.rng.normal(0, noise)), self.z)

    def true_position(self) -> Tuple[float, float, float]:
        return (self.x, self.y, self.z)

    @property
    def armed(self) -> bool:
        return self._armed

    @property
    def flying(self) -> bool:
        return self._flying

    def disarm(self) -> None:
        self._armed = False

    def step(self, dt: float) -> None:
        self.now += dt
        due = [cb for t, cb in self.pending if t <= self.now]
        self.pending = [(t, cb) for t, cb in self.pending if t > self.now]
        for callback in due:
            callback()
        if not self._flying:
            self.vx = self.vy = self.vz = 0.0
            return
        m = self.model
        target_vx, target_vy, target_vz = 0.0, 0.0, 0.0
        if self.mode == LAND_MODE:
            target_vz = -m.land_rate
        elif self.takeoff_target is not None and self.z < self.takeoff_target - 0.05:
            target_vz = m.climb_rate
        else:
            self.takeoff_target = None
            if self.now - self.cmd_time <= m.command_timeout:
                target_vx, target_vy, target_vz = self.cmd
        alpha = min(1.0, dt / m.tau)
        for name, target in (("vx", target_vx), ("vy", target_vy)):
            current = getattr(self, name)
            delta = (target - current) * alpha
            limit = m.max_accel * dt
            setattr(self, name, current + max(-limit, min(limit, delta)))
        self.vz = target_vz
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.z += self.vz * dt
        if self.mode == LAND_MODE and self.z <= self.ground_z:
            self.z = self.ground_z
            self._flying = False
            self._armed = False
            self.landed_at = self.now
            self.vx = self.vy = self.vz = 0.0
