from __future__ import annotations

import shutil
import subprocess
from typing import List

from rclpy.node import Node
from std_msgs.msg import String

from fpv_course.core import config as cfgmod
from fpv_course.core.scenario import Obstacle, TriggerTracker, parse_obstacles
from fpv_course.nodes.ros_utils import (RELIABLE_QOS, EventEmitter, load_node_config, now_seconds,
                                        parse_json, spin_node, topic)


class ScenarioRunnerNode(Node):
    def __init__(self) -> None:
        super().__init__("scenario_runner")
        self.config = load_node_config(self)
        self.scenario = self.config.get("_scenario", {})
        self.world = str(cfgmod.get(self.config, "world.name", "maze"))
        self.events = EventEmitter(self, self.config)
        self.tracker = TriggerTracker(parse_obstacles(self.scenario.get("dynamic_obstacles")))
        self.static: List[Obstacle] = parse_obstacles(self.scenario.get("static_obstacles"))
        self.processes: List[subprocess.Popen] = []
        self.create_subscription(String, topic(self.config, "events"), self._on_event, RELIABLE_QOS)
        self.create_timer(0.1, self._tick)
        self.create_timer(2.0, self._spawn_static_once)
        self.static_done = False
        self.get_logger().info(f"scenario '{self.scenario.get('name')}': {len(self.static)} static, "
                               f"{len(self.tracker.pending)} dynamic obstacles")

    def _spawn(self, obstacle: Obstacle) -> None:
        executable = shutil.which("ros2")
        if executable is None:
            self.get_logger().error("ros2 executable not found, obstacle not spawned")
            return
        command = [executable, "run", "ros_gz_sim", "create", "-world", self.world, "-name", obstacle.name,
                   "-string", obstacle.to_sdf(), "-x", str(obstacle.x), "-y", str(obstacle.y), "-z", "0.0"]
        self.processes.append(subprocess.Popen(command, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
        self.events.emit("obstacle_spawned", name=obstacle.name, x=obstacle.x, y=obstacle.y,
                         size=list(obstacle.size))
        self.get_logger().info(f"spawned obstacle {obstacle.name} at ({obstacle.x}, {obstacle.y})")

    def _spawn_static_once(self) -> None:
        if self.static_done:
            return
        self.static_done = True
        for obstacle in self.static:
            self._spawn(obstacle)

    def _on_event(self, msg: String) -> None:
        data = parse_json(msg)
        if data is None:
            return
        event = str(data.get("event", ""))
        self.tracker.on_event(now_seconds(self), event, data)

    def _tick(self) -> None:
        for obstacle in self.tracker.due(now_seconds(self)):
            self._spawn(obstacle)
        self.processes = [p for p in self.processes if p.poll() is None]

    def close(self) -> None:
        for process in self.processes:
            if process.poll() is None:
                process.terminate()


def main(args=None) -> None:
    spin_node(ScenarioRunnerNode, args)


if __name__ == "__main__":
    main()
