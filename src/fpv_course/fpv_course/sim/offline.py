from __future__ import annotations

import math
import os
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from fpv_course.core import config as cfgmod
from fpv_course.core.follower import BLOCKED, FollowerCommand, PathFollower
from fpv_course.core.grid_map import GridMap
from fpv_course.core.lidar import min_valid_range, obstacle_ahead
from fpv_course.core.mapping import OccupancyMapper
from fpv_course.core.metrics import MetricsAccumulator
from fpv_course.core.mission import MissionIO, MissionMachine, NavCommand, PlannerStatus
from fpv_course.core.planner_controller import PlannerAction, PlannerController
from fpv_course.core.planners import create_planner
from fpv_course.core.planning import PathPlanningService
from fpv_course.core.recorder import RunRecorder
from fpv_course.core.safety import SafetyMonitor, SafetyVerdict
from fpv_course.core.scenario import Obstacle, TriggerTracker, parse_obstacles
from fpv_course.sim.vehicle import SimVehicle, VehicleModel
from fpv_course.sim.world import Box, SimWorld


class _OfflineIO(MissionIO):
    def __init__(self, sim: "OfflineSimulation") -> None:
        self.sim = sim

    def now(self) -> float:
        return self.sim.time

    def publish_goal(self, index: int, target: Tuple[float, float]) -> None:
        self.sim.handle_actions(self.sim.controller.set_goal(target, index))

    def cancel_goal(self) -> None:
        self.sim.handle_actions(self.sim.controller.cancel("mission"))

    def nav_command(self) -> Optional[NavCommand]:
        return self.sim.nav_command

    def planner_status(self) -> Optional[PlannerStatus]:
        report = self.sim.controller.status_report(self.sim.time)
        return PlannerStatus(report["status"], self.sim.time, report["reason"], report["no_path_for"])

    def safety(self) -> Optional[SafetyVerdict]:
        return self.sim.safety.evaluate(self.sim.time)

    def emit(self, event: str, **data) -> None:
        self.sim.on_event(event, data)

    def log(self, level: str, message: str) -> None:
        self.sim.log_lines.append(f"[{self.sim.time:8.2f}] {level.upper()}: {message}")


class OfflineSimulation:
    def __init__(self, config: Dict, world: SimWorld, scenario: Optional[Dict] = None,
                 run_dir: Optional[str] = None, dt: float = 0.05, seed: int = 0,
                 vehicle_model: Optional[VehicleModel] = None, scan_beams: int = 360,
                 lidar_range: Tuple[float, float] = (0.2, 10.0)) -> None:
        scenario = scenario or {}
        self.config = config
        self.scenario = scenario
        self.world = world
        self.dt = dt
        self.time = 0.0
        spawn = cfgmod.get(config, "world.spawn", [0.0, 0.0, 0.2])
        self.vehicle = SimVehicle((float(spawn[0]), float(spawn[1]), float(spawn[2])), vehicle_model, seed)
        self.route = cfgmod.load_route(config)
        self.mission_cfg = cfgmod.mission_config(config)
        self.follower_cfg = cfgmod.follower_config(config)
        self.service = PathPlanningService(cfgmod.planning_config(config), create_planner(cfgmod.planner_spec(config)))
        self.controller = PlannerController(self.service, cfgmod.controller_config(config))
        self.follower = PathFollower(self.follower_cfg)
        self.safety = SafetyMonitor(cfgmod.safety_config(config))
        bounds = cfgmod.get(config, "mapping.bounds", [-12.0, 3.0, -5.0, 5.0])
        self.mapper = OccupancyMapper(float(cfgmod.get(config, "mapping.resolution", 0.05)), *map(float, bounds))
        self.metrics = MetricsAccumulator()
        self.recorder = RunRecorder(run_dir) if run_dir else None
        self.io = _OfflineIO(self)
        self.machine = MissionMachine(self.vehicle, self.io, self.route, self.mission_cfg)
        self.nav_command: Optional[NavCommand] = None
        self.follower_state = "IDLE"
        self.scan_angles = np.linspace(-math.pi, math.pi, scan_beams, endpoint=False)
        self.angle_increment = 2.0 * math.pi / scan_beams
        self.range_min, self.range_max = lidar_range
        self.min_valid = max(self.range_min, float(cfgmod.get(config, "follower.min_valid_range", 0.2)))
        self.half_width = float(cfgmod.get(config, "follower.sector_half_angle_deg", 35.0))
        self.last_scan: Optional[np.ndarray] = None
        self.last_min_range: Optional[float] = None
        self.grid: Optional[GridMap] = None
        self.tracker = TriggerTracker(parse_obstacles(scenario.get("dynamic_obstacles")))
        self.log_lines: List[str] = []
        self.events: List[Dict] = []
        self.paths: List[Dict] = []
        self.trajectory: List[Tuple[float, float, float]] = []
        self.min_true_clearance = math.inf
        self.collision = False
        self.commands_sent = 0
        for obstacle in parse_obstacles(scenario.get("static_obstacles")):
            self._spawn(obstacle)

    def _spawn(self, obstacle: Obstacle) -> None:
        self.world.add_box(Box(obstacle.name, obstacle.x, obstacle.y, obstacle.size[0], obstacle.size[1]))
        self.on_event("obstacle_spawned", {"name": obstacle.name, "x": obstacle.x, "y": obstacle.y,
                                           "size": list(obstacle.size)})

    def on_event(self, event: str, data: Dict) -> None:
        self.events.append({"t": self.time, "event": event, **data})
        self.metrics.on_event(self.time, event, data)
        self.tracker.on_event(self.time, event, data)
        if self.recorder:
            self.recorder.event(self.time, event, data, source="offline")

    def handle_actions(self, actions: Sequence[PlannerAction]) -> None:
        for action in actions:
            if action.kind == "path" and action.path is not None:
                self.follower.set_path(action.path.points)
                self.metrics.on_plan(action.path.stats)
                self.paths.append({"t": self.time, "points": action.path.points, "stats": action.path.stats})
                if self.recorder:
                    self.recorder.path(self.time, action.path.points, action.path.stats)
                self.on_event("path_published", {"kind": action.reason, "length": action.path.stats.get("length"),
                                                 "planning_ms": action.path.stats.get("planning_ms")})
            elif action.kind == "clear":
                self.follower.clear()
            elif action.kind == "no_path":
                self.metrics.on_no_path()
                self.on_event("no_path", {"reason": action.reason})
            elif action.kind == "event":
                self.on_event(action.reason, action.data)

    def _scan(self, position: Tuple[float, float, float]) -> None:
        ranges = self.world.raycast(position[0], position[1], self.scan_angles, self.range_max)
        self.last_scan = ranges
        self.last_min_range = min_valid_range(ranges, self.min_valid, self.range_max)
        self.safety.note_scan(self.time, self.last_min_range)
        self.metrics.on_min_range(self.last_min_range)
        self.mapper.integrate_scan(position[0], position[1], 0.0, ranges, float(self.scan_angles[0]),
                                   self.angle_increment, self.range_min, self.range_max)

    def _follow(self, position: Tuple[float, float, float]) -> None:
        ahead = None
        if self.last_scan is not None:
            direction = self.follower.intended_direction(position)
            ahead = obstacle_ahead(self.last_scan, float(self.scan_angles[0]), self.angle_increment,
                                   self.min_valid, self.range_max, direction, 0.0, self.half_width)
        command: FollowerCommand = self.follower.update(position, ahead)
        if command.state != self.follower_state:
            self.on_event("follower_state", {"state": command.state, "previous": self.follower_state})
            self.follower_state = command.state
        if command.state == BLOCKED:
            self.handle_actions(self.controller.on_blocked(self.time))
        self.nav_command = NavCommand(command.vx, command.vy, self.time, command.state)

    def _every(self, period: float) -> bool:
        step = int(round(self.time / self.dt))
        return step % max(1, int(round(period / self.dt))) == 0

    def run(self, max_time: float = 900.0) -> Dict:
        self.machine.start()
        while not self.machine.finished and self.time < max_time:
            self.time = round(self.time + self.dt, 6)
            self.vehicle.step(self.dt)
            for obstacle in self.tracker.due(self.time):
                self._spawn(obstacle)
            true_pos = self.vehicle.true_position()
            position = self.vehicle.position()
            self.trajectory.append((self.time, true_pos[0], true_pos[1]))
            if self.vehicle.flying:
                clearance = self.world.clearance(true_pos[0], true_pos[1])
                self.min_true_clearance = min(self.min_true_clearance, clearance)
                if clearance < self.vehicle.model.drone_radius:
                    self.collision = True
            for source in ("odometry", "pose", "status"):
                self.safety.note(source, self.time)
            self.metrics.on_position(true_pos[0], true_pos[1])
            if self._every(0.1):
                self._scan(position)
            if self._every(0.5):
                self.grid = self.mapper.to_grid_map()
                self.safety.note("map", self.time)
                self.handle_actions(self.controller.on_map(self.grid, position[:2], self.time))
            if self._every(0.2):
                self.handle_actions(self.controller.step(self.time, position[:2]))
            self._follow(position)
            self.machine.tick()
            if self.recorder and self._every(0.1):
                self.recorder.telemetry({
                    "t": self.time, "state": self.machine.state_name,
                    "waypoint": self.machine.waypoint_index + 1, "x": true_pos[0], "y": true_pos[1],
                    "z": true_pos[2], "vx_cmd": self.vehicle.cmd[0], "vy_cmd": self.vehicle.cmd[1],
                    "vz_cmd": self.vehicle.cmd[2], "min_range": self.last_min_range,
                    "follower_state": self.follower_state})
        if not self.machine.finished:
            self.machine.complete(False, "simulation time limit")
        return self.finish()

    def finish(self) -> Dict:
        summary = self.metrics.summary()
        summary.update({
            "scenario": self.scenario.get("name", "default"),
            "algorithm": cfgmod.get(self.config, "planner.algorithm"),
            "smoothing": cfgmod.get(self.config, "planner.smoothing"),
            "safety_margin": cfgmod.get(self.config, "planner.safety_margin"),
            "max_speed": cfgmod.get(self.config, "follower.max_speed"),
            "tolerance": cfgmod.get(self.config, "mission.tolerance"),
            "environment": "offline kinematic simulator",
            "collision": self.collision,
            "min_true_clearance_m": round(self.min_true_clearance, 3) if math.isfinite(self.min_true_clearance) else None,
            "commands_after_landing": self.vehicle.commands_after_landing,
        })
        if self.recorder:
            if self.grid is not None:
                self.recorder.save_map(self.grid)
            self.recorder.write_json("summary.json", summary)
            self.recorder.write_json("config_used.json", {k: v for k, v in self.config.items() if k != "_base_dir"})
            with open(os.path.join(self.recorder.directory, "mission.log"), "w") as handle:
                handle.write("\n".join(self.log_lines) + "\n")
            self.recorder.close()
        return summary


def run_scenario(config_path: str, scenario_path: Optional[str], world_sdf: Optional[str],
                 run_dir: Optional[str], extra_overrides: Sequence[str] = (), seed: int = 0) -> Dict:
    scenario = cfgmod.load_scenario(scenario_path)
    overrides = list(scenario.get("overrides", [])) + list(extra_overrides)
    config = cfgmod.load_config(config_path, overrides)
    world_path = world_sdf or cfgmod.resolve_path(config, cfgmod.get(config, "world.sdf"))
    sim = OfflineSimulation(config, SimWorld.from_sdf(world_path), scenario, run_dir, seed=seed)
    return sim.run()
