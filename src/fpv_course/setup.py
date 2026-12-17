import os
from glob import glob

from setuptools import find_packages, setup

package_name = "fpv_course"


def share(*parts):
    return os.path.join("share", package_name, *parts)


setup(
    name=package_name,
    version="1.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (share(), ["package.xml"]),
        (share("launch"), glob("launch/*.launch.py")),
        (share("config"), glob("config/*.yaml")),
        (share("config", "routes"), glob("config/routes/*.yaml")),
        (share("config", "scenarios"), glob("config/scenarios/*.yaml")),
        (share("worlds"), glob("worlds/*.sdf")),
        (share("models", "obstacle_box"), glob("models/obstacle_box/*")),
        (share("rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Koman Alina",
    maintainer_email="student@example.com",
    description="Course project: autonomous UAV mission, variant 9",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mission_manager = fpv_course.nodes.mission_manager_node:main",
            "path_planner = fpv_course.nodes.planner_node:main",
            "path_follower = fpv_course.nodes.path_follower_node:main",
            "safety_monitor = fpv_course.nodes.safety_monitor_node:main",
            "mission_logger = fpv_course.nodes.mission_logger_node:main",
            "grid_mapper = fpv_course.nodes.grid_mapper_node:main",
            "scenario_runner = fpv_course.nodes.scenario_runner_node:main",
            "offline_sim = fpv_course.sim.cli:main",
        ],
    },
)
