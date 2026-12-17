import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_cartographer_launch():
    for package in ("ardupilot_cartographer", "ardupilot_ros"):
        try:
            share = get_package_share_directory(package)
        except PackageNotFoundError:
            continue
        path = os.path.join(share, "launch", "cartographer.launch.py")
        if os.path.isfile(path):
            return path
    return None


def _simulation(context, *args, **kwargs):
    pkg = get_package_share_directory("fpv_course")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")
    bringup = get_package_share_directory("ardupilot_gz_bringup")
    world = LaunchConfiguration("world").perform(context) or os.path.join(pkg, "worlds", "fpv_arena.sdf")
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    slam = LaunchConfiguration("slam").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"

    actions = [
        LogInfo(msg=f"[fpv_course] world: {world}, slam: {slam}"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": f"-v4 -s -r {world}"}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "robots", "iris_lidar.launch.py")),
            launch_arguments={
                "world_name": LaunchConfiguration("world_name").perform(context),
                "lidar_dim": "2",
                "x": LaunchConfiguration("x").perform(context),
                "y": LaunchConfiguration("y").perform(context),
                "z": LaunchConfiguration("z").perform(context),
            }.items(),
        ),
    ]
    if gui:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": "-v4 -g"}.items(),
        ))

    if slam == "cartographer":
        path = _find_cartographer_launch()
        if path is None:
            raise RuntimeError("cartographer launch not found: install ardupilot_ros "
                               "or start with slam:=builtin")
        actions.append(GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={"rviz": "false", "use_sim_time": "True" if use_sim_time else "False"}.items(),
        )]))
    elif slam == "builtin":
        actions.append(Node(package="tf2_ros", executable="static_transform_publisher",
                            name="map_to_odom",
                            arguments=["--frame-id", "map", "--child-frame-id", "odom"],
                            parameters=[{"use_sim_time": use_sim_time}]))
        actions.append(Node(package="fpv_course", executable="grid_mapper", name="grid_mapper",
                            output="screen",
                            parameters=[{"use_sim_time": use_sim_time,
                                         "config_file": LaunchConfiguration("config_file").perform(context)}]))
    elif slam != "none":
        raise RuntimeError(f"unknown slam option '{slam}' (cartographer | builtin | none)")
    if rviz:
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2",
                            arguments=["-d", os.path.join(pkg, "rviz", "fpv_course.rviz")],
                            parameters=[{"use_sim_time": use_sim_time}]))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory("fpv_course")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(pkg, "worlds", "fpv_arena.sdf")),
        DeclareLaunchArgument("world_name", default_value="maze"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("slam", default_value="cartographer"),
        DeclareLaunchArgument("use_sim_time", default_value="True", choices=["True", "False"]),
        DeclareLaunchArgument("config_file", default_value=os.path.join(pkg, "config", "variant9.yaml")),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.2"),
        OpaqueFunction(function=_simulation),
    ])
