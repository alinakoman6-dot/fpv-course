#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
source_ros
if [ $# -lt 2 ]; then
  echo "usage: $0 X Y [NAME] [SIZE_X] [SIZE_Y]   (coordinates in the Gazebo world, metres)"; exit 2
fi
X="$1"; Y="$2"; NAME="${3:-obstacle_$(date +%H%M%S)}"; SX="${4:-0.4}"; SY="${5:-0.4}"; SZ=3.0
SDF="<?xml version=\"1.0\" ?><sdf version=\"1.9\"><model name=\"$NAME\"><static>true</static><link name=\"link\"><pose>0 0 1.5 0 0 0</pose><collision name=\"collision\"><geometry><box><size>$SX $SY $SZ</size></box></geometry></collision><visual name=\"visual\"><geometry><box><size>$SX $SY $SZ</size></box></geometry><material><diffuse>0.9 0.2 0.1 1</diffuse><ambient>0.9 0.2 0.1 1</ambient></material></visual></link></model></sdf>"
ros2 run ros_gz_sim create -world "$WORLD_NAME" -name "$NAME" -string "$SDF" -x "$X" -y "$Y" -z 0.0 \
  && echo "[spawn_obstacle] $NAME at ($X, $Y), size ${SX}x${SY} m"
