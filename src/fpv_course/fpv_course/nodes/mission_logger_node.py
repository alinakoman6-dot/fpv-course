from __future__ import annotations

import os
import time
from typing import Optional

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from fpv_course.core import config as cfgmod
from fpv_course.core.grid_map import GridMap
from fpv_course.core.lidar import min_valid_range
from fpv_course.core.metrics import MetricsAccumulator
from fpv_course.core.recorder import RunRecorder
from fpv_course.nodes.ros_utils import (LATCHED_QOS, MAP_QOS, RELIABLE_QOS, SENSOR_QOS, grid_from_msg,
                                        load_node_config, now_seconds, parse_json, spin_node, topic)


class MissionLoggerNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_logger")
        self.config = load_node_config(self)
        self.declare_parameter("run_dir", "")
        scenario = self.config.get("_scenario", {})
        run_dir = self.get_parameter("run_dir").value
        if not run_dir:
            base = cfgmod.get(self.config, "logging.directory", "logs")
            run_dir = os.path.join(os.path.abspath(base),
                                   time.strftime("%Y%m%d_%H%M%S") + "_" + str(scenario.get("name", "run")))
        self.recorder = RunRecorder(run_dir)
        self.metrics = MetricsAccumulator()
        self.state = {"state": "", "waypoint": 0}
        self.position = None
        self.min_range: Optional[float] = None
        self.follower_state = ""
        self.last_cmd = (0.0, 0.0, 0.0)
        self.last_grid: Optional[GridMap] = None
        self.summary_written = False
        self.min_valid = float(cfgmod.get(self.config, "follower.min_valid_range", 0.2))
        self.create_subscription(String, topic(self.config, "events"), self._on_event, RELIABLE_QOS)
        self.create_subscription(String, topic(self.config, "mission_state"), self._on_state, LATCHED_QOS)
        self.create_subscription(String, topic(self.config, "follower_status"), self._on_follower, RELIABLE_QOS)
        self.create_subscription(Odometry, topic(self.config, "odometry"), self._on_odom, SENSOR_QOS)
        self.create_subscription(LaserScan, topic(self.config, "scan"), self._on_scan, SENSOR_QOS)
        self.create_subscription(TwistStamped, topic(self.config, "cmd_vel"), self._on_cmd, RELIABLE_QOS)
        self.create_subscription(OccupancyGrid, topic(self.config, "map"), self._on_map, MAP_QOS)
        rate = float(cfgmod.get(self.config, "logging.telemetry_rate", 10.0))
        self.create_timer(1.0 / rate, self._tick)
        self.recorder.write_json("config_used.json", {k: v for k, v in self.config.items()
                                                      if not k.startswith("_")})
        self.get_logger().info(f"logging to {run_dir}")

    def _on_event(self, msg: String) -> None:
        data = parse_json(msg)
        if data is None:
            return
        event = str(data.pop("event", ""))
        t = float(data.pop("t", now_seconds(self)))
        source = str(data.pop("source", ""))
        if event == "path_published":
            stats = data.get("stats", {})
            self.metrics.on_plan(stats)
            self.recorder.path(t, data.get("points", []), stats)
            self.recorder.event(t, event, {"stats": stats}, source)
        else:
            if event == "no_path":
                self.metrics.on_no_path()
            self.metrics.on_event(t, event, data)
            self.recorder.event(t, event, data, source)
        if event == "mission_end":
            self.write_summary()

    def _on_state(self, msg: String) -> None:
        data = parse_json(msg)
        if data:
            self.state = data

    def _on_follower(self, msg: String) -> None:
        data = parse_json(msg)
        if data:
            self.follower_state = str(data.get("state", ""))

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.position = (p.x, p.y, p.z)
        self.metrics.on_position(p.x, p.y)

    def _on_scan(self, msg: LaserScan) -> None:
        self.min_range = min_valid_range(msg.ranges, max(msg.range_min, self.min_valid), msg.range_max)
        self.metrics.on_min_range(self.min_range)

    def _on_cmd(self, msg: TwistStamped) -> None:
        self.last_cmd = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z)

    def _on_map(self, msg: OccupancyGrid) -> None:
        try:
            self.last_grid = grid_from_msg(msg)
        except ValueError:
            pass

    def _tick(self) -> None:
        if self.position is None:
            return
        self.recorder.telemetry({
            "t": now_seconds(self), "state": self.state.get("state", ""),
            "waypoint": self.state.get("waypoint", 0), "x": self.position[0], "y": self.position[1],
            "z": self.position[2], "vx_cmd": self.last_cmd[0], "vy_cmd": self.last_cmd[1],
            "vz_cmd": self.last_cmd[2], "min_range": self.min_range, "follower_state": self.follower_state})

    def write_summary(self) -> None:
        summary = self.metrics.summary()
        summary.update({
            "scenario": self.config.get("_scenario", {}).get("name"),
            "algorithm": cfgmod.get(self.config, "planner.algorithm"),
            "smoothing": cfgmod.get(self.config, "planner.smoothing"),
            "safety_margin": cfgmod.get(self.config, "planner.safety_margin"),
            "max_speed": cfgmod.get(self.config, "follower.max_speed"),
            "tolerance": cfgmod.get(self.config, "mission.tolerance"),
            "environment": "Gazebo Sim + ArduPilot SITL + ROS 2",
        })
        self.recorder.write_json("summary.json", summary)
        if self.last_grid is not None:
            self.recorder.save_map(self.last_grid)
        self.recorder.flush()
        self.summary_written = True
        self.get_logger().info(f"summary written to {self.recorder.directory}")

    def close(self) -> None:
        if not self.summary_written:
            self.write_summary()
        self.recorder.close()


def main(args=None) -> None:
    spin_node(MissionLoggerNode, args)


if __name__ == "__main__":
    main()
