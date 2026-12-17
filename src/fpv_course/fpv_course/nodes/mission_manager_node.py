from __future__ import annotations

from typing import List, Optional, Tuple

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from fpv_course.core import config as cfgmod
from fpv_course.core.mission import MissionIO, MissionMachine, NavCommand, PlannerStatus
from fpv_course.core.safety import SafetyVerdict
from fpv_course.nodes.ardupilot_vehicle import ArduPilotVehicle
from fpv_course.nodes.ros_utils import (LATCHED_QOS, MAP_QOS, RELIABLE_QOS, SENSOR_QOS, EventEmitter,
                                        PoseSource, load_node_config, now_seconds, parse_json,
                                        publish_json, spin_node, topic)


class RosMissionIO(MissionIO):
    def __init__(self, node: "MissionManagerNode") -> None:
        self.node = node

    def now(self) -> float:
        return now_seconds(self.node)

    def publish_goal(self, index: int, target: Tuple[float, float]) -> None:
        self.node.goal = (index, target)
        msg = PoseStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = self.node.map_frame
        msg.pose.position.x = float(target[0])
        msg.pose.position.y = float(target[1])
        msg.pose.orientation.w = 1.0
        self.node.goal_pub.publish(msg)
        self.node.publish_state()

    def cancel_goal(self) -> None:
        self.node.goal = None
        self.node.publish_state()

    def nav_command(self) -> Optional[NavCommand]:
        return self.node.nav_command

    def planner_status(self) -> Optional[PlannerStatus]:
        return self.node.planner_status

    def safety(self) -> Optional[SafetyVerdict]:
        return self.node.safety

    def emit(self, event: str, **data) -> None:
        self.node.events.emit(event, **data)

    def system_readiness(self) -> List[str]:
        return self.node.system_missing()

    def log(self, level: str, message: str) -> None:
        logger = self.node.get_logger()
        if level == "error":
            logger.error(message)
        elif level == "warn":
            logger.warning(message)
        else:
            logger.info(message)


class MissionManagerNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_manager")
        self.config = load_node_config(self)
        self.map_frame = str(cfgmod.get(self.config, "frames.map", "map"))
        self.pose = PoseSource(self, self.config)
        self.vehicle = ArduPilotVehicle(self, self.config, self.pose)
        self.events = EventEmitter(self, self.config)
        self.goal: Optional[Tuple[int, Tuple[float, float]]] = None
        self.nav_command: Optional[NavCommand] = None
        self.planner_status: Optional[PlannerStatus] = None
        self.safety: Optional[SafetyVerdict] = None
        self.seen = {"scan": False, "map": False, "planner": False, "follower": False, "safety": False}
        self.done = False
        self.exit_code = 0
        self.finished_at: Optional[float] = None

        self.goal_pub = self.create_publisher(PoseStamped, topic(self.config, "goal"), LATCHED_QOS)
        self.state_pub = self.create_publisher(String, topic(self.config, "mission_state"), LATCHED_QOS)
        self.create_subscription(TwistStamped, topic(self.config, "nav_cmd"), self._on_nav, RELIABLE_QOS)
        self.create_subscription(String, topic(self.config, "planner_status"), self._on_planner, RELIABLE_QOS)
        self.create_subscription(String, topic(self.config, "follower_status"), self._on_follower, RELIABLE_QOS)
        self.create_subscription(String, topic(self.config, "safety"), self._on_safety, RELIABLE_QOS)
        self.create_subscription(LaserScan, topic(self.config, "scan"), self._on_scan, SENSOR_QOS)
        self.create_subscription(OccupancyGrid, topic(self.config, "map"), self._on_map, MAP_QOS)

        route = cfgmod.load_route(self.config)
        self.machine = MissionMachine(self.vehicle, RosMissionIO(self), route,
                                      cfgmod.mission_config(self.config))
        rate = float(cfgmod.get(self.config, "mission.rate", 10.0))
        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(0.5, self.publish_state)
        self.get_logger().info(f"route {route.code}: {list(route.offsets)}")
        self.machine.start()

    def _on_nav(self, msg: TwistStamped) -> None:
        self.nav_command = NavCommand(msg.twist.linear.x, msg.twist.linear.y, now_seconds(self))

    def _on_planner(self, msg: String) -> None:
        data = parse_json(msg)
        if data is None:
            return
        self.seen["planner"] = True
        self.planner_status = PlannerStatus(str(data.get("status", "")), now_seconds(self),
                                            str(data.get("reason", "")), data.get("no_path_for"))

    def _on_follower(self, msg: String) -> None:
        self.seen["follower"] = True

    def _on_safety(self, msg: String) -> None:
        data = parse_json(msg)
        if data is None:
            return
        self.seen["safety"] = True
        self.safety = SafetyVerdict(str(data.get("level", "OK")), list(data.get("reasons", [])),
                                    data.get("min_range"))

    def _on_scan(self, msg: LaserScan) -> None:
        self.seen["scan"] = True

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.seen["map"] = True

    def system_missing(self) -> List[str]:
        missing = [name for name, ok in self.seen.items() if not ok]
        if self.pose.pose2d() is None:
            missing.append(f"pose ({self.pose.mode})")
        return missing

    def publish_state(self) -> None:
        snapshot = self.machine.snapshot() if hasattr(self, "machine") else {}
        snapshot["goal_active"] = self.goal is not None
        if self.goal is not None:
            snapshot["goal_index"] = self.goal[0]
            snapshot["goal"] = [self.goal[1][0], self.goal[1][1]]
        snapshot["t"] = round(now_seconds(self), 3)
        publish_json(self.state_pub, snapshot)

    def _tick(self) -> None:
        if self.machine.finished:
            self.vehicle.enabled = False
            if self.finished_at is None:
                self.finished_at = now_seconds(self)
                self.exit_code = 0 if self.machine.success else 1
                self.publish_state()
            elif now_seconds(self) - self.finished_at > 3.0:
                self.done = True
            return
        self.machine.tick()


def main(args=None) -> None:
    raise SystemExit(spin_node(MissionManagerNode, args))


if __name__ == "__main__":
    main()
