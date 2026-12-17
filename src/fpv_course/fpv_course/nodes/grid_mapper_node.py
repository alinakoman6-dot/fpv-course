from __future__ import annotations

from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from fpv_course.core import config as cfgmod
from fpv_course.core.mapping import OccupancyMapper
from fpv_course.nodes.ros_utils import (LATCHED_QOS, SENSOR_QOS, PoseSource, grid_to_msg,
                                        load_node_config, spin_node, topic)


class GridMapperNode(Node):
    def __init__(self) -> None:
        super().__init__("grid_mapper")
        self.config = load_node_config(self)
        self.pose = PoseSource(self, self.config)
        bounds = [float(v) for v in cfgmod.get(self.config, "mapping.bounds", [-12.0, 3.0, -5.0, 5.0])]
        self.mapper = OccupancyMapper(float(cfgmod.get(self.config, "mapping.resolution", 0.05)), *bounds)
        self.frame = str(cfgmod.get(self.config, "frames.map", "map"))
        self.pub = self.create_publisher(OccupancyGrid, topic(self.config, "map"), LATCHED_QOS)
        self.create_subscription(LaserScan, topic(self.config, "scan"), self._on_scan, SENSOR_QOS)
        rate = float(cfgmod.get(self.config, "mapping.publish_rate", 2.0))
        self.create_timer(1.0 / rate, self._publish)
        self.scans = 0

    def _on_scan(self, msg: LaserScan) -> None:
        pose = self.pose.pose2d()
        if pose is None:
            return
        self.mapper.integrate_scan(pose[0], pose[1], pose[2], msg.ranges, msg.angle_min, msg.angle_increment,
                                   msg.range_min, msg.range_max)
        self.scans += 1

    def _publish(self) -> None:
        if self.scans == 0:
            return
        self.pub.publish(grid_to_msg(self.mapper.to_grid_map(), self.frame, self.get_clock().now().to_msg()))


def main(args=None) -> None:
    spin_node(GridMapperNode, args)


if __name__ == "__main__":
    main()
