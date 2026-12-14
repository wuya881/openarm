#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage:
  bash start-linux.sh check
  bash start-linux.sh check-real
  bash start-linux.sh start --listen LAN_IP [--clients CIDR] [--can-feedback --swap-can]
  bash start-linux.sh real

start runs the workbench and simulation. real explicitly starts official Dora hardware control.
check-real checks the installed WebXR node, 1.0 IK, stationary handover and derived graph offline.
OPENARM_DORA_DIR selects the installed Dora checkout (default: ~/dora-openarm-data-collection).
OPENARM_DORA_CONFIG selects the startup preset read by the workbench and simulation.
OPENARM_OFFICIAL_PORT selects the real backend port (real mode currently requires 8443).
start loads camera exports from ~/.config/openarm/cameras.env when present.
Pass --cert FILE --key FILE to start to use a certificate trusted by the headset.
EOF
}

fail() { printf '%s\n' "$*" >&2; exit 1; }

mode=${1:---help}
case "$mode" in
  --help|-h) usage; exit 0 ;;
  check|check-real|start|real) shift ;;
  *) usage >&2; exit 2 ;;
esac
if [[ "$mode" == start ]]; then
  listen_ip=
  next_is_listen=false
  for arg in "$@"; do
    if "$next_is_listen"; then
      listen_ip=$arg
      next_is_listen=false
    else
      case "$arg" in
        --listen) next_is_listen=true ;;
        --listen=*) listen_ip=${arg#--listen=} ;;
      esac
    fi
  done
  if "$next_is_listen" || [[ -z "$listen_ip" || "$listen_ip" == -* ]]; then
    fail 'Use start --listen LAN_IP. Run ip -br -4 addr to find the platform LAN address.'
  fi
  command -v ip >/dev/null || fail 'Install iproute2 (ip is required).'
  interfaces=$(ip -o -4 addr show) || fail 'Could not read local IPv4 addresses.'
  local_addresses=$(awk '$3 == "inet" {split($4, cidr, "/"); print cidr[1]}' <<< "$interfaces")
  if ! grep -Fxq -- "$listen_ip" <<< "$local_addresses"; then
    printf 'Local IPv4 addresses:\n' >&2
    ip -br -4 addr >&2
    fail "$listen_ip is not assigned to this machine. Use its LAN IPv4 with --listen."
  fi
else
  [[ $# == 0 ]] || fail "$mode does not take arguments. See --help."
fi

base=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=${OPENARM_DORA_DIR:-$HOME/dora-openarm-data-collection}
repo=$(cd -- "$repo" && pwd) || fail 'Set OPENARM_DORA_DIR to the installed official Dora checkout.'
export OPENARM_DORA_DIR="$repo"
python="$repo/.venv/bin/python"
[[ -x "$python" && -r "$repo/.venv/bin/activate" ]] || fail "Run uv sync --locked in $repo first."
port=${OPENARM_OFFICIAL_PORT:-8443}
case "$port" in 8443|8444) ;; *) fail 'OPENARM_OFFICIAL_PORT must be 8443 or 8444.' ;; esac

require_free_port() {
  local listeners
  listeners=$(ss -H -ltn "sport = :$1") || fail "Could not check TCP port $1."
  [[ -z "$listeners" ]] || fail "Port $1 is already in use."
}

case "$mode" in
  check)
    "$python" - "$base" <<'PY'
from pathlib import Path
import sys
sys.path.insert(0, sys.argv[1])
from dora_openarm_dataset_recorder.main import DatasetWriter, EpisodeWriter
from websockets import connect
from dora_openarm_webxr import main as webxr
from dora_start_pose import load_start_pose
from official_webxr_assets import build_assets, official_real_camera_panel, official_real_module, official_real_connection

root = Path(sys.argv[1])
required = ('workbench/index.html', 'workbench/wrist-xr-camera.mjs', 'workbench/fruit-capture.mjs',
            'workbench/voice-commands.mjs', 'voice_commands.py', 'openarm_capture_dataset.py',
            'capture_export.py', 'training/tasks.py', 'training/convert.py', 'training/train_act.py',
            'training/evaluate.py', 'training/bundle.py', 'workbench/models.mjs')
if not all((root / name).is_file() for name in required):
    raise SystemExit('Extract the complete OpenArm deployment ZIP.')
static = Path(webxr.__file__).parent / 'static'
build_assets(static)
official_real_module((static / 'ar.js').read_text(encoding='utf-8'))
official_real_connection((static / 'connection.js').read_text(encoding='utf-8'))
official_real_camera_panel((static / 'panel.js').read_text(encoding='utf-8'))
load_start_pose()
print('OPENARM_LINUX_CHECK_OK')
PY
    ;;
  check-real)
    export PATH="$HOME/.local/bin:$PATH"
    cd -- "$repo"
    [[ -x scripts/dora-envsubst && -r dataflow.yaml ]] || fail 'Official Dora dataflow is missing.'
    source .venv/bin/activate
    command -v dora >/dev/null || fail "Dora CLI is missing from the startup environment: $repo"
    command -v uv >/dev/null || fail 'uv is missing from the startup environment.'
    printf 'Dora project: %s\n' "$repo"
    printf 'uv project environment: %s\n' "${UV_PROJECT_ENVIRONMENT:-$repo/.venv}"
    if ! ik=$(uv run --no-sync which dora-openarm-ik) || [[ ! -x "$ik" ]]; then
      fail 'Cannot locate dora-openarm-ik in the existing uv environment. Compare with the previously working startup environment. No hardware was started.'
    fi
    printf 'IK executable: %s\n' "$ik"
    "$python" "$base/dora_v1_real.py" check
    printf 'OPENARM_REAL_CHECK_OK\n'
    ;;
  start)
    camera_config="$HOME/.config/openarm/cameras.env"
    if [[ -f "$camera_config" ]]; then
      source "$camera_config"
    fi
    command -v ss >/dev/null || fail 'Install iproute2 (ss is required).'
    require_free_port 8446
    require_free_port 8447
    sim_pid= workbench_pid=
    cleanup() {
      if [[ -n "$sim_pid" ]]; then kill -TERM "$sim_pid" 2>/dev/null || :; fi
      if [[ -n "$workbench_pid" ]]; then kill -TERM "$workbench_pid" 2>/dev/null || :; fi
      if [[ -n "$sim_pid" ]]; then wait "$sim_pid" 2>/dev/null || :; fi
      if [[ -n "$workbench_pid" ]]; then wait "$workbench_pid" 2>/dev/null || :; fi
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    OPENARM_XR_HOST=127.0.0.1 bash "$base/start-official-webxr.sh" --sim &
    sim_pid=$!
    "$python" "$base/linux_workbench.py" --official-dora-entry --official-port "$port" "$@" &
    workbench_pid=$!
    wait -n "$sim_pid" "$workbench_pid"
    ;;
  real)
    [[ "$port" == 8443 ]] || fail 'Official real mode currently requires port 8443; the UI uses port 8000.'
    for command in ip ss flock uv; do
      command -v "$command" >/dev/null || fail "Required command missing: $command"
    done
    cd -- "$repo"
    [[ -x scripts/dora-envsubst && -r dataflow.yaml ]] || fail 'Official Dora dataflow is missing.'
    cert_dir=nodes/dora-openarm-webxr/example
    [[ -s "$cert_dir/server.crt" && -s "$cert_dir/server.key" ]] ||
      fail 'Set up the official Dora WebXR certificate first with nodes/dora-openarm-webxr/example/prepare_tls.sh.'
    for iface in can0 can1; do
      ip -o link show dev "$iface" | grep -E '^[^<]*<([^>]*,)?UP(,[^>]*)?>' >/dev/null ||
        fail "$iface must be UP. Confirm the physical CAN connections and bitrate first."
    done
    exec 9>"$repo/.openarm-real.lock"
    flock -n 9 || fail 'The official Dora real launcher is already running.'
    require_free_port "$port"
    require_free_port 8000
    # Official Dora starts the motors and moves to its configured startup pose.
    source .venv/bin/activate
    "$python" "$base/dora_v1_real.py" prepare
    exec env -u PORT LEADER=webxr ROBOT=pedestal HOST=127.0.0.1 ICE_SERVERS='[]' \
      scripts/dora-envsubst run .workbench-v1.yaml --uv
    ;;
esac
