#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$DIR/.." && pwd)"
mkdir -p "$REPO/logs"
LOG="$REPO/logs/first_check.log"
exec > >(tee "$LOG") 2>&1
chmod +x "$DIR"/*.sh
step() { echo; echo "######## $* ($(date +%H:%M:%S))"; }
finish() { step "RESULT: $1"; exit "${2:-0}"; }

step "0. environment"
source "$DIR/env.sh"
source_ros
echo "user=$(id -un) host=$(hostname) ROS_DISTRO=$ROS_DISTRO"
echo "REPO=$REPO"
echo "ARDU_WS=$ARDU_WS"
echo "DISPLAY=${DISPLAY:-} WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-} LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-}"
for c in ros2 colcon gz python3 arducopter; do
  printf '%-12s %s\n' "$c" "$(command -v "$c" || echo MISSING)"
done
gz sim --versions 2>/dev/null | head -1
python3 --version
python3 -c "import pytest" 2>/dev/null && echo "pytest: ok" || echo "pytest: MISSING"
python3 -c "import numpy, yaml" 2>/dev/null && echo "numpy, yaml: ok" || echo "numpy or yaml: MISSING"
for p in ardupilot_sitl ardupilot_gz_bringup ardupilot_gz_description ros_gz_bridge ros_gz_sim micro_ros_agent ardupilot_msgs ardupilot_cartographer; do
  printf '%-26s %s\n' "$p" "$(ros2 pkg prefix "$p" 2>/dev/null || echo MISSING)"
done
command -v glxinfo >/dev/null && glxinfo -B 2>/dev/null | grep -E "renderer|version string" | head -3

step "1. build"
"$DIR/build.sh" || finish "BUILD FAILED" 1

step "2. unit tests"
"$DIR/run_tests.sh" -p no:cacheprovider || echo "TESTS FAILED (continuing)"

step "3. start simulation"
"$DIR/start_sim.sh" "$@" || { tail -n 120 "$REPO/logs/sim.log"; finish "SIMULATION FAILED" 1; }
sleep 15

step "4. T1 environment check"
"$DIR/check_env.sh" || echo "CHECK FAILED (continuing)"

step "5. mission T4_dynamic"
"$DIR/run_mission.sh" T4_dynamic

step "6. runs"
ls -1 "$REPO/logs/runs"
LAST="$(ls -1d "$REPO"/logs/runs/*_T4_dynamic 2>/dev/null | tail -n 1)"
if [ -n "$LAST" ] && grep -q '"success": true' "$LAST/summary.json" 2>/dev/null; then
  finish "ALL OK, simulation is still running; stop it with ./scripts/stop_all.sh"
fi
finish "MISSION DID NOT COMPLETE, see $LAST/console.log" 1
