#!/usr/bin/env bash
set -euo pipefail
task_scripts="$(cd "$(dirname "$0")" && pwd)"
task_repo="$(realpath "${OPENARM_DORA_DIR:-$HOME/dora-openarm-data-collection}")"
task_python="$task_repo/.venv/bin/python"
[[ -x "$task_python" ]] || { echo "Missing official environment: $task_python" >&2; exit 1; }
case "${1:---check}" in
  --check) task_action=check ;;
  --can-listen) task_action=can-listen ;;
  --probe|--ready)
    if ss -lnt | grep -E ':8445[[:space:]]' >/dev/null; then
      echo 'Port 8445 is already in use; do not start a second probe.' >&2; exit 1
    fi
    task_action="${1#--}" ;;
  *) echo 'Usage: bash start-dora-workbench.sh --check|--ready|--probe|--can-listen' >&2; exit 2 ;;
esac
exec "$task_python" "$task_scripts/dora_workbench.py" "$task_action" "$task_repo"
