#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "$HOME/openarm-official-compare/install/local_setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
task_prefix="$(ros2 pkg prefix openarm_hardware)"
if [[ "$task_prefix" != "$HOME/openarm-official-compare/install/openarm_hardware" ]]; then
  echo "Wrong hardware overlay: $task_prefix; expected openarm-official-compare" >&2
  exit 1
fi
cd "$(dirname "$0")"
echo 'Official-driver Web adapter: LEFT or RIGHT trajectory planning/execution, one arm at a time.'
echo 'Does not start, enable, home, disable, or patch hardware. Keep the working official demo running.'
exec python3 -u real_coordinator.py
