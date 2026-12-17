#!/usr/bin/env bash
QUIET="${1:-}"
say() { [ "$QUIET" = "quiet" ] || echo "[stop_all] $*"; }
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"

if [ -f "$LOG_DIR/sim.pid" ]; then
  kill -INT "$(cat "$LOG_DIR/sim.pid")" 2>/dev/null
  sleep 2
  rm -f "$LOG_DIR/sim.pid"
fi

for p in "lib/fpv_course/" "gz sim" "ign gazebo" "ruby.*gz" "arducopter" "micro_ros_agent" "MicroXRCEAgent" \
         "mavproxy" "sim_vehicle.py" "ardupilot_gz" "cartographer_node" "cartographer_occupancy_grid_node" \
         "rviz2" "parameter_bridge" "robot_state_publisher" "topic_tools" "static_transform_publisher"; do
  pkill -f "$p" 2>/dev/null && say "stopped: $p"
done
sleep 3
for p in "gz sim" "ign gazebo" "ruby.*gz" "arducopter" "micro_ros_agent" "rviz2" "parameter_bridge" "lib/fpv_course/"; do
  pkill -9 -f "$p" 2>/dev/null && say "killed: $p"
done
sleep 1
pgrep -af "gz sim|arducopter|rviz2" >/dev/null && say "WARNING: some processes are still running: $(pgrep -af 'gz sim|arducopter|rviz2' | head -3)"
say "done"
exit 0
