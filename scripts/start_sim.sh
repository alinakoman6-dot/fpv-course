#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
source_ros

GUI=true
SLAM=cartographer
RVIZ=true
for arg in "$@"; do
  case "$arg" in
    headless) GUI=false; RVIZ=false ;;
    norviz) RVIZ=false ;;
    builtin) SLAM=builtin ;;
    cartographer) SLAM=cartographer ;;
    *) echo "usage: $0 [headless] [norviz] [cartographer|builtin]"; exit 2 ;;
  esac
done

if [ "$SLAM" = "cartographer" ] && ! ros2 pkg prefix ardupilot_cartographer >/dev/null 2>&1 \
   && ! ros2 pkg prefix ardupilot_ros >/dev/null 2>&1; then
  echo "[start_sim] Cartographer (ardupilot_ros) not found, using the built-in mapper"
  SLAM=builtin
fi
echo "[start_sim] ArduPilot workspace: $ARDU_WS"

launch_sim() {
  "$DIR/stop_all.sh" quiet
  "$DIR/wait_ports.sh" || exit 1
  echo "[start_sim] gui=$GUI rviz=$RVIZ slam=$SLAM"
  nohup ros2 launch fpv_course sim.launch.py gui:=$GUI rviz:=$RVIZ slam:=$SLAM \
    > "$LOG_DIR/sim.log" 2>&1 &
  echo $! > "$LOG_DIR/sim.pid"
  echo "[start_sim] PID $(cat "$LOG_DIR/sim.pid"), log: $LOG_DIR/sim.log"
}

wait_ready() {
  for i in $(seq 1 150); do
    if grep -q "bind failed" "$LOG_DIR/sim.log" 2>/dev/null; then
      return 2
    fi
    if ros2 service list --no-daemon 2>/dev/null | grep -q "/ap/v1/arm_motors" && \
       ros2 topic list --no-daemon 2>/dev/null | grep -qx "/map"; then
      return 0
    fi
    sleep 2
  done
  return 1
}

for attempt in 1 2; do
  launch_sim
  echo "[start_sim] waiting for ArduPilot services and /map (up to 300 s)..."
  wait_ready
  result=$?
  if [ $result -eq 0 ]; then
    echo "[start_sim] READY"
    exit 0
  fi
  if [ $result -eq 2 ]; then
    echo "[start_sim] SITL port was still busy, restarting"
    sleep 5
    continue
  fi
  break
done
echo "[start_sim] ERROR: services did not appear, see $LOG_DIR/sim.log"
exit 1
