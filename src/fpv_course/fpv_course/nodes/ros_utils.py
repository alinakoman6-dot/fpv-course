from __future__ import annotations

import array
import json
import math
import os
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from fpv_course.core import config as cfgmod
from fpv_course.core.geometry import yaw_from_quaternion
from fpv_course.core.grid_map import GridMap

PACKAGE = "fpv_course"

RELIABLE_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                          reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
MAP_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                     reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
LATCHED_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
SENSOR_QOS = qos_profile_sensor_data


def default_config_path() -> str:
    return os.path.join(get_package_share_directory(PACKAGE), "config", "variant9.yaml")


def load_node_config(node: Node) -> Dict[str, Any]:
    node.declare_parameter("config_file", "")
    node.declare_parameter("scenario_file", "")
    node.declare_parameter("overrides", "")
    path = node.get_parameter("config_file").value or default_config_path()
    scenario_path = node.get_parameter("scenario_file").value or None
    scenario = cfgmod.load_scenario(scenario_path)
    raw = str(node.get_parameter("overrides").value or "")
    extra = [item.strip() for item in raw.split(";") if item.strip()]
    config = cfgmod.load_config(path, list(scenario.get("overrides", [])) + extra)
    config["_scenario"] = scenario
    config["_config_file"] = path
    node.get_logger().info(f"config: {path}; scenario: {scenario.get('name')}; overrides: {extra}")
    return config


def now_seconds(node: Node) -> float:
    return node.get_clock().now().nanoseconds * 1e-9


def topic(config: Dict[str, Any], name: str) -> str:
    value = cfgmod.get(config, f"topics.{name}")
    if not value:
        raise cfgmod.ConfigError(f"topic '{name}' is not configured")
    return str(value)


def publish_json(publisher, payload: Dict[str, Any]) -> None:
    msg = String()
    msg.data = json.dumps(payload, ensure_ascii=False, default=str)
    publisher.publish(msg)


def parse_json(msg: String) -> Optional[Dict[str, Any]]:
    try:
        data = json.loads(msg.data)
    except (ValueError, TypeError):
        return None
    return data if isinstance(data, dict) else None


class EventEmitter:
    def __init__(self, node: Node, config: Dict[str, Any]) -> None:
        self.node = node
        self.publisher = node.create_publisher(String, topic(config, "events"), RELIABLE_QOS)

    def emit(self, event: str, **data: Any) -> None:
        payload = {"t": round(now_seconds(self.node), 4), "source": self.node.get_name(), "event": event}
        payload.update(data)
        publish_json(self.publisher, payload)


def grid_from_msg(msg: OccupancyGrid) -> GridMap:
    info = msg.info
    return GridMap.from_flat(info.width, info.height, info.resolution, info.origin.position.x,
                             info.origin.position.y, msg.data)


def grid_to_msg(grid: GridMap, frame_id: str, stamp) -> OccupancyGrid:
    msg = OccupancyGrid()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.info.resolution = float(grid.resolution)
    msg.info.width = grid.width
    msg.info.height = grid.height
    msg.info.origin.position.x = float(grid.origin_x)
    msg.info.origin.position.y = float(grid.origin_y)
    msg.info.origin.orientation.w = 1.0
    msg.data = array.array("b", grid.data.clip(-1, 100).astype(np.int8).tobytes())
    return msg


def make_twist(node: Node, frame_id: str, vx: float, vy: float, vz: float = 0.0) -> TwistStamped:
    msg = TwistStamped()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame_id
    msg.twist.linear.x = float(vx)
    msg.twist.linear.y = float(vy)
    msg.twist.linear.z = float(vz)
    return msg


class PoseSource:
    def __init__(self, node: Node, config: Dict[str, Any]) -> None:
        self.node = node
        self.mode = str(cfgmod.get(config, "frames.pose_source", "tf"))
        if self.mode not in ("tf", "odom"):
            raise cfgmod.ConfigError("frames.pose_source must be 'tf' or 'odom'")
        self.map_frame = str(cfgmod.get(config, "frames.map", "map"))
        self.base_frame = str(cfgmod.get(config, "frames.base", "base_link"))
        self.odom: Optional[Odometry] = None
        self.odom_time: Optional[float] = None
        self.last_pose_time: Optional[float] = None
        self.tf_buffer: Optional[Buffer] = None
        if self.mode == "tf":
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, node)
        node.create_subscription(Odometry, topic(config, "odometry"), self._on_odom, SENSOR_QOS)

    def _on_odom(self, msg: Odometry) -> None:
        self.odom = msg
        self.odom_time = now_seconds(self.node)

    def altitude(self) -> Optional[float]:
        if self.odom is None:
            return None
        return float(self.odom.pose.pose.position.z)

    def pose2d(self) -> Optional[Tuple[float, float, float]]:
        if self.mode == "odom":
            if self.odom is None:
                return None
            p = self.odom.pose.pose.position
            q = self.odom.pose.pose.orientation
            self.last_pose_time = self.odom_time
            return float(p.x), float(p.y), yaw_from_quaternion(q.x, q.y, q.z, q.w)
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except Exception:
            return None
        t = transform.transform.translation
        q = transform.transform.rotation
        self.last_pose_time = now_seconds(self.node)
        return float(t.x), float(t.y), yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def position3d(self) -> Optional[Tuple[float, float, float]]:
        pose = self.pose2d()
        z = self.altitude()
        if pose is None or z is None:
            return None
        return pose[0], pose[1], z


def spin_node(node_factory, args: Optional[List[str]] = None) -> int:
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = node_factory()
        while rclpy.ok() and not getattr(node, "done", False):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            code = int(getattr(node, "exit_code", 0))
            close = getattr(node, "close", None)
            if callable(close):
                close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


def finite_or_none(value: float) -> Optional[float]:
    return value if value is not None and math.isfinite(value) else None
