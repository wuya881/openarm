#!/usr/bin/env bash
set -eo pipefail
task_scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$task_scripts/ros_environment.sh"
openarm_source_ros real
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
case "${1:-}" in
  "") python3 "$task_scripts/gravity_prepare.py" ;;
  --build-only) [[ -s "$task_scripts/.gravity/model.json" && -s "$task_scripts/.gravity/controller.yaml" ]] || { echo 'Existing prepared gravity model is required.' >&2; exit 1; } ;;
  *) echo 'Usage: build-gravity.sh [--build-only]' >&2; exit 2 ;;
esac
for task_pid in $(pgrep -f 'controller_manager/ros2_control_node' || true); do
  if [[ ! -r "/proc/$task_pid/maps" ]] || grep -qF 'libopenarm_web_gravity.so' "/proc/$task_pid/maps"; then
    echo 'Prepared model retained. Stop the demo before replacing its loaded gravity library, then run --build-only.' >&2
    exit 1
  fi
done
if pgrep -f 'controller_manager/ros2_control_node' >/dev/null && [[ "${1:-}" == --build-only ]]; then
  echo 'Stop the real demo before replacing its loaded gravity library.' >&2
  exit 1
fi
command -v colcon >/dev/null || { echo 'colcon is required.' >&2; exit 1; }
colcon --log-base "$task_scripts/.gravity-log" build --base-paths "$task_scripts/gravity_runtime" --build-base "$task_scripts/.gravity-build" --install-base "$task_scripts/.gravity-install" --merge-install --packages-select openarm_web_gravity --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
ctest --test-dir "$task_scripts/.gravity-build/openarm_web_gravity" --output-on-failure
echo 'GRAVITY_BUILD_OK. Model exported and plugin installed inside this project.'
