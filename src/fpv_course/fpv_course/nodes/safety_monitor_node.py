from __future__ import annotations

from ardupilot_msgs.msg import Status
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from fpv_course.core import config as cfgmod
from fpv_course.core.lidar import min_valid_range
from fpv_course.core.safety import SafetyMonitor
from fpv_course.nodes.ros_utils import (LATCHED_QOS, MAP_QOS, RELIABLE_QOS, SENSOR_QOS, EventEmitter, PoseSource,
                                        load_node_config, now_seconds, publish_json, spin_node, topic)


class SafetyMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__("safety_monitor")
        self.config = load_node_config(self)
        self.monitor = SafetyMonitor(cfgmod.safety_config(self.config))
        self.pose = PoseSource(self, self.config)
        self.events = EventEmitter(self, self.config)
        self.min_valid = float(cfgmod.get(self.config, "follower.min_valid_range", 0.2))
        self.level = None
        self.pub = self.create_publisher(String, topic(self.config, "safety"), RELIABLE_QOS)
        self.create_subscription(Odometry, topic(self.config, "odometry"), self._on_odom, SENSOR_QOS)
        self.create_subscription(LaserScan, topic(self.config, "scan"), self._on_scan, SENSOR_QOS)
        self.create_subscription(OccupancyGrid, topic(self.config, "map"), self._on_map, MAP_QOS)
        self.create_subscription(Status, topic(self.config, "status"), self._on_status, LATCHED_QOS)
        rate = float(cfgmod.get(self.config, "safety.rate", 10.0))
        self.create_timer(1.0 / rate, self._tick)

    def _on_odom(self, msg: Odometry) -> None:
        self.monitor.note("odometry", now_seconds(self))

    def _on_scan(self, msg: LaserScan) -> None:
        value = min_valid_range(msg.ranges, max(msg.range_min, self.min_valid), msg.range_max)
        self.monitor.note_scan(now_seconds(self), value)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.monitor.note("map", now_seconds(self))

    def _on_status(self, msg: Status) -> None:
        self.monitor.note("status", now_seconds(self))

    def _tick(self) -> None:
        now = now_seconds(self)
        if self.pose.pose2d() is not None:
            self.monitor.note("pose", now)
        verdict = self.monitor.evaluate(now)
        payload = verdict.to_dict()
        payload["t"] = round(now, 3)
        publish_json(self.pub, payload)
        if verdict.level != self.level:
            self.events.emit("safety_level", level=verdict.level, reasons=verdict.reasons,
                             min_range=verdict.min_range)
            text = f"safety: {verdict.level} {verdict.reasons}"
            if verdict.level == "OK":
                self.get_logger().info(text)
            else:
                self.get_logger().warning(text)
            self.level = verdict.level


def main(args=None) -> None:
    spin_node(SafetyMonitorNode, args)


if __name__ == "__main__":
    main()
