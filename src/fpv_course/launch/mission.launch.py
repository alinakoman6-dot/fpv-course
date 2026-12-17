import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve_scenario(value, pkg):
    if not value:
        return ""
    if os.path.isfile(value):
        return os.path.abspath(value)
    name = value if value.endswith(".yaml") else value + ".yaml"
    path = os.path.join(pkg, "config", "scenarios", name)
    if not os.path.isfile(path):
        raise RuntimeError(f"scenario '{value}' not found in {os.path.dirname(path)}")
    return path


def _nodes(context, *args, **kwargs):
    pkg = get_package_share_directory("fpv_course")
    config_file = LaunchConfiguration("config_file").perform(context)
    scenario_file = _resolve_scenario(LaunchConfiguration("scenario").perform(context), pkg)
    overrides = LaunchConfiguration("overrides").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    common = {"use_sim_time": use_sim_time, "config_file": config_file,
              "scenario_file": scenario_file, "overrides": overrides}

    def node(executable, extra=None):
        params = dict(common)
        params.update(extra or {})
        return Node(package="fpv_course", executable=executable, name=executable, output="screen",
                    parameters=[params])

    mission = node("mission_manager")
    actions = [
        LogInfo(msg=f"[fpv_course] scenario: {scenario_file or 'none'}, overrides: '{overrides}'"),
        node("mission_logger", {"run_dir": LaunchConfiguration("run_dir").perform(context)}),
        node("safety_monitor"),
        node("path_planner"),
        node("path_follower"),
        mission,
        RegisterEventHandler(OnProcessExit(target_action=mission,
                                           on_exit=[LogInfo(msg="[fpv_course] mission finished"),
                                                    EmitEvent(event=Shutdown(reason="mission finished"))])),
    ]
    if LaunchConfiguration("scenario_runner").perform(context).lower() == "true" and scenario_file:
        actions.insert(1, node("scenario_runner"))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory("fpv_course")
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=os.path.join(pkg, "config", "variant9.yaml")),
        DeclareLaunchArgument("scenario", default_value="T2_nominal"),
        DeclareLaunchArgument("overrides", default_value=""),
        DeclareLaunchArgument("run_dir", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="True", choices=["True", "False"]),
        DeclareLaunchArgument("scenario_runner", default_value="true"),
        OpaqueFunction(function=_nodes),
    ])
