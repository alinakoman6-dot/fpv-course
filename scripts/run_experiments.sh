#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
SCENARIOS=("$@")
if [ ${#SCENARIOS[@]} -eq 0 ]; then
  SCENARIOS=(T2_nominal T3_static T4_dynamic T5_smoothing_none T5_smoothing_one_iteration T5_smoothing_until_converged)
fi
for sc in "${SCENARIOS[@]}"; do
  echo "================ $sc ================"
  if ! "$DIR/start_sim.sh" headless; then
    echo "simulation did not start, retrying $sc"
    "$DIR/stop_all.sh" quiet
    "$DIR/start_sim.sh" headless || { echo "simulation did not start, skipping $sc"; continue; }
  fi
  sleep 10
  "$DIR/run_mission.sh" "$sc"
  "$DIR/stop_all.sh" quiet
  sleep 5
done
"$DIR/analyze.sh" "$LOG_DIR/runs" "$REPO_DIR/docs/results/gazebo"
