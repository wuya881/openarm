#!/usr/bin/env bash
set -eo pipefail
export OPENARM_XR_SIM=0
task_port=8443
case "${1:---preview}" in
  --sim) task_port=8446; export OPENARM_XR_SIM=1 OPENARM_XR_REAL=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 ;;
  --preview) export OPENARM_XR_REAL=0 ;;
  --real) export OPENARM_XR_REAL=1 ;;
  *) echo 'Usage: bash start-official-webxr.sh --sim|--preview|--real' >&2; exit 2 ;;
esac
task_scripts="$(cd "$(dirname "$0")" && pwd)"
task_repo="${OPENARM_DORA_DIR:-$HOME/dora-openarm-data-collection}"
cd "$task_repo"
source .venv/bin/activate
python -c 'from websockets import connect; import dora_openarm_webxr.main'
python - "$task_scripts" <<'PY'
import sys
from pathlib import Path
sys.path.insert(0,sys.argv[1])
import dora_openarm_webxr.main as official
from official_webxr_assets import build_assets
build_assets(Path(official.__file__).parent/'static')
print('Official asset contract verified; original package unchanged')
PY
task_example="$task_repo/nodes/dora-openarm-webxr/example"
task_cert="$task_example/server.crt"
task_key="$task_example/server.key"
if [[ ! -s "$task_cert" || ! -s "$task_key" ]]; then
  python - "$task_scripts" <<'PY'
import sys
sys.path.insert(0, sys.argv[1])
from linux_workbench import certificate
certificate('127.0.0.1')
PY
  task_cert="$task_scripts/.workbench-tls/127.0.0.1.crt"
  task_key="$task_scripts/.workbench-tls/127.0.0.1.key"
fi
if ss -lnt | grep -q ":$task_port ";then echo "Port $task_port is in use." >&2;exit 1;fi
mkdir -p .official-xr
cat > ".official-xr/adapter-view-$task_port.yaml" <<'YAML'
view: none
session:
  mode: immersive-ar
panel:
  lock: room
  distance: 1.3
  width: 1.5
YAML
cat > ".official-xr/adapter-dataflow-$task_port.yaml" <<YAML
nodes:
  - id: webxr
    path: "$task_repo/.venv/bin/python"
    args: "$task_scripts/official_webxr_server.py"
    env:
      HOST: "${OPENARM_XR_HOST:-0.0.0.0}"
      PORT: "$task_port"
      ICE_SERVERS: "[]"
      OPENARM_XR_REAL: "$OPENARM_XR_REAL"
      OPENARM_XR_SIM: "$OPENARM_XR_SIM"
      OPENARM_DORA_CONFIG: "${OPENARM_DORA_CONFIG:-openarm_pedestal}"
      OPENARM_ROSBRIDGE: "${OPENARM_ROSBRIDGE:-ws://192.168.0.54:9090}"
      POSE_TIMEOUT: "0.25"
      TLS_CERTIFICATE_FILE: "$task_cert"
      TLS_KEY_FILE: "$task_key"
      VIEW_CONFIGURATION_FILE: "$task_repo/.official-xr/adapter-view-$task_port.yaml"
    inputs:
      tick: dora/timer/millis/20
    outputs: [pose_right, pose_left, trigger_right, trigger_left, grip_right, grip_left, joystick_x_right, joystick_y_right, joystick_x_left, joystick_y_left, button_a, button_b, button_x, button_y, status, vr_receive_times, pose_reference, command]
YAML
printf '%s\n' "WebXR backend HTTPS: $task_port. Open the workbench URL printed by your frontend service."
exec dora run ".official-xr/adapter-dataflow-$task_port.yaml"
