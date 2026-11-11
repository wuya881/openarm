#!/usr/bin/env bash
set -e
source "$(dirname "${BASH_SOURCE[0]}")/ros_environment.sh"
if [[ "${1:-}" == --real ]]; then
  openarm_source_ros real
  export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
  task_prefix="$(ros2 pkg prefix openarm_hardware)"
  if [[ "$task_prefix" != "$HOME/openarm-official-compare/install/openarm_hardware" ]]; then
    echo "Wrong hardware overlay: $task_prefix" >&2
    exit 1
  fi
else
  openarm_source_ros mock
fi
cd "$(dirname "$0")"
exec python3 launch-servo.py "$@"
