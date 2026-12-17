#!/usr/bin/env bash
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
source_ros
echo "[install_cartographer] ArduPilot workspace: $ARDU_WS"
sudo apt-get update
sudo apt-get install -y "ros-$ROS_DISTRO-cartographer-ros" "ros-$ROS_DISTRO-cartographer"
if [ ! -d "$ARDU_WS/src/ardupilot_ros" ]; then
  git clone --depth 1 https://github.com/ArduPilot/ardupilot_ros.git "$ARDU_WS/src/ardupilot_ros"
fi
cd "$ARDU_WS"
colcon build --packages-select ardupilot_cartographer
echo "[install_cartographer] done, start the simulation with ./scripts/start_sim.sh"
