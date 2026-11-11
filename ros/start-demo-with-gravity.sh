#!/usr/bin/env bash
set -eo pipefail
task_scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[[ -f "$task_scripts/.gravity-install/local_setup.bash" ]] || { echo 'Build gravity first.' >&2; exit 1; }
source "$task_scripts/ros_environment.sh"
openarm_source_ros real
source "$task_scripts/.gravity-install/local_setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
[[ "$(ros2 pkg prefix openarm_hardware)" == "$HOME/openarm-official-compare/install/openarm_hardware" ]] || { echo 'Wrong hardware overlay' >&2; exit 1; }
if pgrep -f 'controller_manager/ros2_control_node' >/dev/null; then
  echo 'Existing hardware driver is running. Close VR and stop the old demo before this explicit restart.' >&2
  exit 1
fi
echo 'Starting original real demo. Driver activation enables motors and returns them to zero.'
exec ros2 launch openarm_bimanual_moveit_config demo.launch.py arm_type:=openarm_v1.0 use_fake_hardware:=false left_can_interface:=can0 right_can_interface:=can1 can_fd:=true robot_controller:=joint_trajectory_controller
