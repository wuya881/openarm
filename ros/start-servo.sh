#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
if [[ "${1:-}" == --real ]]; then
  source "$HOME/openarm-official-compare/install/local_setup.bash"
  export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
  task_prefix="$(ros2 pkg prefix openarm_hardware)"
  if [[ "$task_prefix" != "$HOME/openarm-official-compare/install/openarm_hardware" ]]; then
    echo "Wrong hardware overlay: $task_prefix" >&2
    exit 1
  fi
fi
cd "$(dirname "$0")"
exec python3 launch-servo.py "$@"
