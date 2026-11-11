#!/usr/bin/env bash
set -eo pipefail
task_scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$task_scripts/ros_environment.sh"
openarm_source_ros real
task_prefix="$(ros2 pkg prefix openarm_hardware)"
[[ "$task_prefix" == "$HOME/openarm-official-compare/install/openarm_hardware" ]] || {
  echo "Wrong hardware overlay: $task_prefix" >&2; exit 1;
}
command -v cmake >/dev/null || { echo 'cmake is missing; no build or node was started.' >&2; exit 1; }
cmake -S "$task_scripts/servo_runtime" -B "$task_scripts/.servo-runtime-build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$task_scripts/.servo-runtime-build" --target openarm_web_servo_node --parallel 1
python3 - "$task_scripts" <<'PY'
import importlib.util
from pathlib import Path
import sys
root=Path(sys.argv[1])
sys.path.insert(0,str(root))
spec=importlib.util.spec_from_file_location('private_servo_launcher',str(root/'launch-servo.py'))
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
(root/'.servo-runtime-build/source.sha256').write_text(module.runtime_signature(root)+'\n',encoding='ascii')
PY
echo 'PRIVATE_SERVO_BUILD_OK. Build only: no ROS node, motion, power or torque command was started.'
