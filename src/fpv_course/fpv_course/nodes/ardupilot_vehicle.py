from __future__ import annotations

from typing import Any, Callable, Dict, List, Optional, Tuple

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_srvs.srv import Trigger

from fpv_course.core import config as cfgmod
from fpv_course.core.mission.interfaces import ResultCallback, VehicleInterface
from fpv_course.nodes.ros_utils import LATCHED_QOS, RELIABLE_QOS, PoseSource, make_twist, now_seconds, topic


class ArduPilotVehicle(VehicleInterface):
    def __init__(self, node: Node, config: Dict[str, Any], pose: PoseSource) -> None:
        self.node = node
        self.pose = pose
        self.status: Optional[Status] = None
        self.status_time: Optional[float] = None
        self.command_frame = str(cfgmod.get(config, "frames.command_frame", "map"))
        self.cmd_topic = topic(config, "cmd_vel")
        node.create_subscription(Status, topic(config, "status"), self._on_status, LATCHED_QOS)
        self.cmd_pub = node.create_publisher(TwistStamped, self.cmd_topic, RELIABLE_QOS)
        services = cfgmod.get(config, "services", {})
        self.prearm_client = node.create_client(Trigger, services.get("prearm", "/ap/v1/prearm_check"))
        self.mode_client = node.create_client(ModeSwitch, services.get("mode", "/ap/v1/mode_switch"))
        self.arm_client = node.create_client(ArmMotors, services.get("arm", "/ap/v1/arm_motors"))
        self.takeoff_client = node.create_client(Takeoff, services.get("takeoff", "/ap/v1/experimental/takeoff"))
        self.last_command: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.enabled = True

    def _on_status(self, msg: Status) -> None:
        self.status = msg
        self.status_time = now_seconds(self.node)

    def readiness(self) -> Tuple[bool, List[str]]:
        missing = []
        if self.status is None:
            missing.append("/ap/v1/status")
        if self.pose.odom is None:
            missing.append("odometry")
        for name, client in (("prearm", self.prearm_client), ("mode_switch", self.mode_client),
                             ("arm_motors", self.arm_client), ("takeoff", self.takeoff_client)):
            if not client.service_is_ready():
                missing.append(f"service {name}")
        if self.cmd_pub.get_subscription_count() == 0:
            missing.append(f"subscriber of {self.cmd_topic}")
        return (not missing, missing)

    def _call(self, client, request, done: ResultCallback, interpret: Callable[[Any], Tuple[bool, str]]) -> None:
        if not client.service_is_ready():
            done(False, "service not available")
            return
        future = client.call_async(request)

        def finished(fut) -> None:
            try:
                ok, message = interpret(fut.result())
            except Exception as error:
                ok, message = False, repr(error)
            done(ok, message)

        future.add_done_callback(finished)

    def prearm_check(self, done: ResultCallback) -> None:
        self._call(self.prearm_client, Trigger.Request(), done, lambda r: (bool(r.success), str(r.message)))

    def set_mode(self, mode: int, done: ResultCallback) -> None:
        request = ModeSwitch.Request()
        request.mode = int(mode)
        self._call(self.mode_client, request, done,
                   lambda r: (bool(r.status) and int(r.curr_mode) == int(mode), f"current mode {r.curr_mode}"))

    def arm(self, done: ResultCallback) -> None:
        request = ArmMotors.Request()
        request.arm = True
        self._call(self.arm_client, request, done, lambda r: (bool(r.result), ""))

    def takeoff(self, altitude: float, done: ResultCallback) -> None:
        request = Takeoff.Request()
        request.alt = float(altitude)
        self._call(self.takeoff_client, request, done, lambda r: (bool(r.status), ""))

    def send_velocity(self, vx: float, vy: float, vz: float) -> None:
        if not self.enabled or not self.armed:
            return
        self.last_command = (float(vx), float(vy), float(vz))
        self.cmd_pub.publish(make_twist(self.node, self.command_frame, vx, vy, vz))

    def position(self) -> Optional[Tuple[float, float, float]]:
        return self.pose.position3d()

    @property
    def armed(self) -> bool:
        return bool(self.status is not None and self.status.armed)

    @property
    def flying(self) -> bool:
        return bool(self.status is not None and self.status.flying)
