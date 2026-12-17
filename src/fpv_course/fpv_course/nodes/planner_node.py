from __future__ import annotations

from typing import List, Optional, Sequence

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from std_msgs.msg import String

from fpv_course.core import config as cfgmod
from fpv_course.core.grid_map import GridMap
from fpv_course.core.planner_controller import PlannerAction, PlannerController
from fpv_course.core.planners import create_planner
from fpv_course.core.planning import PathPlanningService
from fpv_course.nodes.ros_utils import (LATCHED_QOS, MAP_QOS, RELIABLE_QOS, EventEmitter, PoseSource,
                                        grid_to_msg, grid_from_msg, load_node_config, now_seconds,
                                        parse_json, publish_json, spin_node, topic)


class PlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("path_planner")
        self.config = load_node_config(self)
        self.map_frame = str(cfgmod.get(self.config, "frames.map", "map"))
        planner = create_planner(cfgmod.planner_spec(self.config))
        self.service = PathPlanningService(cfgmod.planning_config(self.config), planner)
        self.controller = PlannerController(self.service, cfgmod.controller_config(self.config))
        self.pose = PoseSource(self, self.config)
        self.events = EventEmitter(self, self.config)
        self.path_pub = self.create_publisher(Path, topic(self.config, "path"), LATCHED_QOS)
        self.status_pub = self.create_publisher(String, topic(self.config, "planner_status"), RELIABLE_QOS)
        self.inflated_pub = self.create_publisher(OccupancyGrid, topic(self.config, "inflated_map"), MAP_QOS)
        self.create_subscription(OccupancyGrid, topic(self.config, "map"), self._on_map, MAP_QOS)
        self.create_subscription(String, topic(self.config, "mission_state"), self._on_mission, LATCHED_QOS)
        self.create_subscription(String, topic(self.config, "follower_status"), self._on_follower, RELIABLE_QOS)
        self.map_frame_from_msg: Optional[str] = None
        self.last_inflated_publish = 0.0
        self.create_timer(0.2, self._tick)
        self.get_logger().info(f"planner: {planner.describe()}, smoothing={self.service.config.smoothing}, "
                               f"safety margin={self.service.config.safety_margin} m")

    def _position(self) -> Optional[Sequence[float]]:
        pose = self.pose.pose2d()
        return None if pose is None else pose[:2]

    def _on_map(self, msg: OccupancyGrid) -> None:
        try:
            grid = grid_from_msg(msg)
        except ValueError as error:
            self.get_logger().warning(f"invalid map: {error}")
            return
        self.map_frame_from_msg = msg.header.frame_id or self.map_frame
        self._handle(self.controller.on_map(grid, self._position(), now_seconds(self)))
        now = now_seconds(self)
        if now - self.last_inflated_publish > 1.0 and self.service.cost_grid is not None:
            self.last_inflated_publish = now
            self._publish_inflated()

    def _publish_inflated(self) -> None:
        cost = self.service.cost_grid
        values = cost.grid.data.copy()
        values[cost.blocked & ~cost.lethal] = 60
        grid = GridMap(cost.grid.resolution, cost.grid.origin_x, cost.grid.origin_y, values)
        self.inflated_pub.publish(grid_to_msg(grid, self.map_frame_from_msg or self.map_frame,
                                              self.get_clock().now().to_msg()))

    def _on_mission(self, msg: String) -> None:
        data = parse_json(msg)
        if data is None:
            return
        if data.get("goal_active") and data.get("goal") is not None:
            goal = data["goal"]
            self._handle(self.controller.set_goal((float(goal[0]), float(goal[1])), int(data.get("goal_index", 0))))
        elif self.controller.goal is not None:
            self._handle(self.controller.cancel("mission_state"))

    def _on_follower(self, msg: String) -> None:
        data = parse_json(msg)
        if data and data.get("state") == "BLOCKED":
            self._handle(self.controller.on_blocked(now_seconds(self)))

    def _handle(self, actions: List[PlannerAction]) -> None:
        for action in actions:
            if action.kind == "path" and action.path is not None:
                self._publish_path(action.path.points)
                stats = dict(action.path.stats)
                self.events.emit("path_published", stats=stats,
                                 points=[[round(p[0], 4), round(p[1], 4)] for p in action.path.points])
                self.get_logger().info(
                    f"path ({stats.get('kind')}) to waypoint {stats.get('goal_index')}: "
                    f"{stats.get('length')} m, {stats.get('expanded')} cells, {stats.get('planning_ms')} ms")
            elif action.kind == "clear":
                self._publish_path([])
            elif action.kind == "no_path":
                self.events.emit("no_path", reason=action.reason)
                self.get_logger().warning(f"no path: {action.reason}")
            elif action.kind == "event":
                self.events.emit(action.reason, **action.data)

    def _publish_path(self, points: Sequence[Sequence[float]]) -> None:
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame_from_msg or self.map_frame
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def _tick(self) -> None:
        now = now_seconds(self)
        self._handle(self.controller.step(now, self._position()))
        publish_json(self.status_pub, self.controller.status_report(now))


def main(args=None) -> None:
    spin_node(PlannerNode, args)


if __name__ == "__main__":
    main()
