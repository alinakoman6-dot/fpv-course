#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$DIR/.." && pwd)"
OUT_RUNS="$REPO_DIR/logs/offline"
REPEATS="${REPEATS:-3}"
rm -rf "$OUT_RUNS"; mkdir -p "$OUT_RUNS"
export PYTHONPATH="$REPO_DIR/src/fpv_course:${PYTHONPATH:-}"
CONFIG="$REPO_DIR/src/fpv_course/config/variant9.yaml"
SCEN_DIR="$REPO_DIR/src/fpv_course/config/scenarios"
run() {
  python3 -m fpv_course.sim.cli --config "$CONFIG" --scenario "$SCEN_DIR/$1.yaml" --seed "$2" \
    --out "$OUT_RUNS/$3" > "$OUT_RUNS/$3.json"
  echo "$3: exit code $?"
}
for sc in T2_nominal T3_static T4_dynamic; do run "$sc" 0 "$sc"; done
for sc in T5_smoothing_none T5_smoothing_one_iteration T5_smoothing_until_converged; do
  for seed in $(seq 0 $((REPEATS - 1))); do run "$sc" "$seed" "${sc}_s${seed}"; done
done
python3 "$REPO_DIR/tools/analyze_runs.py" --runs "$OUT_RUNS" --out "$REPO_DIR/docs/results/offline"
