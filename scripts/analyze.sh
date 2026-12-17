#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
RUNS="${1:-$LOG_DIR/runs}"
OUT="${2:-$REPO_DIR/docs/results/gazebo}"
PYTHONPATH="$REPO_DIR/src/fpv_course:${PYTHONPATH:-}" python3 "$REPO_DIR/tools/analyze_runs.py" --runs "$RUNS" --out "$OUT"
