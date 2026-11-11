#!/usr/bin/env bash
set -eo pipefail
export OPENARM_VR_BACKEND=servo
if [[ "$#" == 1 && "$1" == --official-ik ]]; then
  export OPENARM_VR_BACKEND=official-position
  export OPENARM_OFFICIAL_IK_PYTHON="${OPENARM_OFFICIAL_IK_PYTHON:-$HOME/dora-openarm-data-collection/.venv/bin/python}"
  if [[ ! -x "$OPENARM_OFFICIAL_IK_PYTHON" ]]; then
    echo "Official IK interpreter missing: $OPENARM_OFFICIAL_IK_PYTHON" >&2
    exit 1
  fi
elif [[ "$#" != 0 ]]; then
  echo 'Usage: start-real.sh [--official-ik]' >&2
  exit 1
fi
source "$(dirname "${BASH_SOURCE[0]}")/ros_environment.sh"
openarm_source_ros real
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
task_prefix="$(ros2 pkg prefix openarm_hardware)"
if [[ "$task_prefix" != "$HOME/openarm-official-compare/install/openarm_hardware" ]]; then
  echo "Wrong hardware overlay: $task_prefix; expected openarm-official-compare" >&2
  exit 1
fi
printf 'Hardware overlay: %s\n' "$task_prefix"
cd "$(dirname "$0")"
echo 'Official-driver Web adapter: LEFT or RIGHT trajectory planning/execution, one arm at a time.'
echo 'Does not start, enable, home, disable, or patch hardware. Keep the working official demo running.'
printf 'VR backend: %s\n' "$OPENARM_VR_BACKEND"
exec python3 -u real_coordinator.py
