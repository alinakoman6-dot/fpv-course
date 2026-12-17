from __future__ import annotations

from typing import Optional

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from fpv_course.core import config as cfgmod
from fpv_course.core.follower import BLOCKED, IDLE, PathFollower
from fpv_course.core.lidar import obstacle_ahead
from fpv_course.nodes.ros_utils import (LATCHED_QOS, RELIABLE_QOS, SENSOR_QOS, EventEmitter, PoseSource,
                                        load_node_config, make_twist, now_seconds, publish_json,
                                        spin_node, topic)

NO_POSE = "NO_POSE"
NO_SCAN = "NO_SCAN"


class PathFollowerNode(Node):
    def __init__(self) -> None:
        super().__init__("path_follower")
        self.config = load_node_config(self)
        self.follower = PathFollower(cfgmod.follower_config(self.config))
        self.pose = PoseSource(self, self.config)
        self.events = EventEmitter(self, self.config)
        self.command_frame = str(cfgmod.get(self.config, "frames.command_frame", "map"))
        self.half_width = float(cfgmod.get(self.config, "follower.sector_half_angle_deg", 35.0))
        self.sensor_offset = float(cfgmod.get(self.config, "follower.sensor_yaw_offset", 0.0))
        self.min_valid = float(cfgmod.get(self.config, "follower.min_valid_range", 0.2))
        self.scan_timeout = float(cfgmod.get(self.config, "safety.scan_timeout", 1.0))
        self.scan: Optional[LaserScan] = None
        self.scan_time: Optional[float] = None
        self.state = IDLE
        self.last_status = 0.0
        self.cmd_pub = self.create_publisher(TwistStamped, topic(self.config, "nav_cmd"), RELIABLE_QOS)
        self.status_pub = self.create_publisher(String, topic(self.config, "follower_status"), RELIABLE_QOS)
        self.create_subscription(Path, topic(self.config, "path"), self._on_path, LATCHED_QOS)
        self.create_subscription(LaserScan, topic(self.config, "scan"), self._on_scan, SENSOR_QOS)
        rate = float(cfgmod.get(self.config, "follower.rate", 20.0))
        self.create_timer(1.0 / rate, self._tick)

    def _on_path(self, msg: Path) -> None:
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.follower.set_path(points)
        self.events.emit("path_received", vertices=len(points))

    def _on_scan(self, msg: LaserScan) -> None:
        self.scan = msg
        self.scan_time = now_seconds(self)

    def _ahead(self, pose) -> Optional[float]:
        if self.scan is None:
            return None
        direction = self.follower.intended_direction(pose[:2])
        scan = self.scan
        return obstacle_ahead(scan.ranges, scan.angle_min, scan.angle_increment,
                              max(scan.range_min, self.min_valid), scan.range_max,
                              direction, pose[2], self.half_width, self.sensor_offset)

    def _set_state(self, state: str, **data) -> None:
        if state != self.state:
            self.events.emit("follower_state", state=state, previous=self.state, **data)
            self.get_logger().info(f"follower: {self.state} -> {state}")
            self.state = state

    def _tick(self) -> None:
        now = now_seconds(self)
        pose = self.pose.pose2d()
        vx = vy = 0.0
        payload = {}
        if pose is None:
            self._set_state(NO_POSE)
        elif self.follower.has_path and (self.scan_time is None or now - self.scan_time > self.scan_timeout):
            self._set_state(NO_SCAN)
        else:
            ahead = self._ahead(pose)
            command = self.follower.update(pose[:2], ahead)
            vx, vy = command.vx, command.vy
            self._set_state(command.state)
            payload = {"target_index": command.target_index, "remaining": round(command.remaining, 3),
                       "speed": round(command.speed, 3), "ahead": None if ahead is None else round(ahead, 3)}
        self.cmd_pub.publish(make_twist(self, self.command_frame, vx, vy))
        if self.state == BLOCKED or now - self.last_status >= 0.2:
            self.last_status = now
            publish_json(self.status_pub, {"state": self.state, "t": round(now, 3), **payload})


def main(args=None) -> None:
    spin_node(PathFollowerNode, args)


if __name__ == "__main__":
    main()
