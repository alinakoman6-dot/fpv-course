#!/usr/bin/env bash
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$DIR/env.sh"
source_ros
cd "$REPO_DIR"
colcon build --packages-select fpv_course
source "$REPO_DIR/install/setup.bash"
echo "--- executables:"
ros2 pkg executables fpv_course
