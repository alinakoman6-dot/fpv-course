#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
source_ros
SCENARIO="${1:-T2_nominal}"
shift || true
OVERRIDES="$(IFS=';'; echo "$*")"
STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="$LOG_DIR/runs/${STAMP}_${SCENARIO}"
mkdir -p "$RUN_DIR"
echo "[run_mission] scenario=$SCENARIO overrides='$OVERRIDES' -> $RUN_DIR"
ARGS=(scenario:="$SCENARIO" run_dir:="$RUN_DIR")
[ -n "$OVERRIDES" ] && ARGS+=(overrides:="$OVERRIDES")
ros2 launch fpv_course mission.launch.py "${ARGS[@]}" 2>&1 | tee "$RUN_DIR/console.log"
if [ -f "$RUN_DIR/summary.json" ]; then
  python3 -c "import json,sys; s=json.load(open(sys.argv[1])); s.pop('waypoints',None); print(json.dumps(s,indent=2,ensure_ascii=False))" "$RUN_DIR/summary.json"
fi
