#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
if ! python3 -m venv --system-site-packages .ik-venv; then
  echo 'Install venv first: sudo apt install python3-venv' >&2
  exit 1
fi
# Bootstrap inside the venv; Ubuntu's older global build tools remain visible
# through system-site-packages. Keep pkg_resources for Humble entry points.
.ik-venv/bin/python -m pip install --upgrade 'pip>=23.2,<26' 'setuptools>=68,<81' 'wheel>=0.42' 'packaging>=24'
.ik-venv/bin/python -m pip install -r requirements-ik.txt
.ik-venv/bin/python -c 'import rclpy, numpy, scipy, mujoco; from openarm_control import Kinematics, IKParams, ArmSetup; print("Official IK imports OK; NumPy", numpy.__version__)'
echo 'IK installed. This command did not start a robot or send motion.'
