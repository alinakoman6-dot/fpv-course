#!/usr/bin/env bash
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export REPO_DIR
export ROS_DISTRO="${ROS_DISTRO:-humble}"
find_ardu_ws() {
  local candidate
  for candidate in "${ARDU_WS:-}" /opt/ardu_ws "/home/$(id -un)/ardu_ws" "$HOME/ardu_ws" "$HOME/../ardu_ws"; do
    if [ -n "$candidate" ] && [ -f "$candidate/install/setup.bash" ]; then
      (cd "$candidate" && pwd)
      return 0
    fi
  done
  echo "${ARDU_WS:-/opt/ardu_ws}"
}
export ARDU_WS="$(find_ardu_ws)"
export LOG_DIR="${LOG_DIR:-$REPO_DIR/logs}"
export WORLD_NAME="${WORLD_NAME:-maze}"
mkdir -p "$LOG_DIR"

source_ros() {
  set +u
  local ros_setup="${ROS_SETUP:-/opt/ros/$ROS_DISTRO/setup.bash}"
  [ -f "$ros_setup" ] && source "$ros_setup"
  [ -f "$ARDU_WS/install/setup.bash" ] && source "$ARDU_WS/install/setup.bash"
  [ -f "$REPO_DIR/install/setup.bash" ] && source "$REPO_DIR/install/setup.bash"
  return 0
}

if [ "${FPV_HW_GL:-0}" != "1" ]; then
  export LIBGL_ALWAYS_SOFTWARE=1
fi
export GZ_SIM_RESOURCE_PATH="$REPO_DIR/src/fpv_course/models:$ARDU_WS/install/ardupilot_gazebo/share:$ARDU_WS/install/ardupilot_gz_description/share/ardupilot_gz_description/models:${GZ_SIM_RESOURCE_PATH:-}"
