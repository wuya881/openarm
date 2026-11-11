#!/usr/bin/env bash
set -eo pipefail
task_scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$task_scripts/ros_environment.sh"
openarm_source_ros real
source "$task_scripts/.gravity-install/local_setup.bash"
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
ros2 run controller_manager spawner openarm_gravity --controller-type openarm_web_gravity/GravityController --param-file "$task_scripts/.gravity/controller.yaml" --load-only --controller-manager-timeout 8
exec python3 "$task_scripts/gravity_session.py" "$@"
