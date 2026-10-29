#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
cd "$(dirname "$0")"
# Small QPs run in one BLAS thread to avoid oversubscribing VM CPUs.
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
if [ -x .ik-venv/bin/python ]; then
  exec .ik-venv/bin/python coordinator.py
fi
echo 'Official IK environment missing; jogging stays unavailable. Run bash install-ik.sh.' >&2
exec python3 coordinator.py
