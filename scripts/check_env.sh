#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
source_ros
REPORT="$LOG_DIR/T1_check_$(date +%Y%m%d_%H%M%S).txt"
fail=0
ok()  { echo "  [OK]   $*"; }
bad() { echo "  [FAIL] $*"; fail=1; }

{
echo "== T1: environment check $(date) =="
lsb_release -ds 2>/dev/null; uname -m
echo "ROS_DISTRO=$ROS_DISTRO"; gz sim --versions 2>/dev/null | head -1; python3 --version

echo "== Processes =="
pgrep -f "gz sim|ign gazebo" >/dev/null && ok "Gazebo" || bad "Gazebo is not running"
pgrep -f "arducopter" >/dev/null && ok "ArduPilot SITL" || bad "arducopter is not running"
pgrep -f "cartographer_node|lib/fpv_course/grid_mapper" >/dev/null && ok "SLAM / mapper" || bad "no SLAM node"

echo "== ROS 2 services =="
NEED_S="/ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors /ap/v1/experimental/takeoff"
for i in 1 2 3 4 5 6; do
  SERVICES="$(ros2 service list --no-daemon 2>/dev/null)"
  missing=0; for s in $NEED_S; do echo "$SERVICES" | grep -qx "$s" || missing=1; done
  [ $missing -eq 0 ] && break; sleep 2
done
for s in /ap/v1/prearm_check /ap/v1/mode_switch /ap/v1/arm_motors /ap/v1/experimental/takeoff; do
  echo "$SERVICES" | grep -qx "$s" && ok "$s" || bad "$s"
done

echo "== ROS 2 topics =="
NEED_T="/ap/v1/status /ap/v1/cmd_vel /odometry /scan /map /tf"
for i in 1 2 3 4 5 6; do
  TOPICS="$(ros2 topic list --no-daemon 2>/dev/null)"
  missing=0; for t in $NEED_T; do echo "$TOPICS" | grep -qx "$t" || missing=1; done
  [ $missing -eq 0 ] && break; sleep 2
done
for t in /ap/v1/status /ap/v1/cmd_vel /odometry /scan /map /tf; do
  echo "$TOPICS" | grep -qx "$t" && ok "$t" || bad "$t"
done
timeout 10 ros2 topic echo --once /odometry 2>/dev/null | grep -q "position" && ok "odometry is published" || bad "no odometry messages"
timeout 10 ros2 topic echo --once /scan --field range_max 2>/dev/null | grep -q "[0-9]" && ok "LiDAR scan is published" || bad "no /scan messages"
timeout 15 ros2 topic echo --once /map --field info.resolution 2>/dev/null | grep -q "[0-9]" && ok "map is published" || bad "no /map messages"

echo "== TF =="
timeout 8 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -q "Translation" && ok "TF map -> base_link" || bad "TF map -> base_link not available"

echo "== Package =="
ros2 pkg executables fpv_course 2>/dev/null | grep -q mission_manager && ok "fpv_course is built" || bad "fpv_course is not built (./scripts/build.sh)"

[ $fail -eq 0 ] && echo "RESULT: READY FOR MISSION" || echo "RESULT: PROBLEMS FOUND (see FAIL above)"
} 2>&1 | tee "$REPORT"
echo "report: $REPORT"
grep -q "READY FOR MISSION" "$REPORT"
