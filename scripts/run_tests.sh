#!/usr/bin/env bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$DIR/.." && pwd)"
cd "$REPO_DIR/src/fpv_course"
if python3 -c "import pytest_cov" 2>/dev/null; then
  python3 -m pytest test -q --cov=fpv_course.core --cov=fpv_course.sim --cov-report=term-missing \
    --cov-report=xml:"$REPO_DIR/docs/results/coverage.xml" "$@"
else
  echo "pytest-cov is not installed (pip install pytest-cov), running without coverage"
  python3 -m pytest test -q "$@"
fi
