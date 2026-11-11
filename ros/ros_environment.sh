#!/usr/bin/env bash
# Source only into a new adapter process. Existing driver processes are untouched.
openarm_clear_ros_paths() {
  local task_var task_item task_root task_keep task_remove
  local -a task_parts
  for task_var in AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH LD_LIBRARY_PATH PYTHONPATH PKG_CONFIG_PATH PATH; do
    [[ -v "$task_var" ]] || continue
    IFS=: read -r -a task_parts <<< "${!task_var}"
    task_keep=''
    for task_item in "${task_parts[@]}"; do
      [[ -n "$task_item" ]] || continue
      task_remove=0
      for task_root in "$@"; do
        if [[ "$task_item" == "$task_root" || "$task_item" == "$task_root/"* ]]; then task_remove=1; break; fi
      done
      if [[ "$task_remove" == 0 ]]; then task_keep+="${task_keep:+:}$task_item"; fi
    done
    printf -v "$task_var" '%s' "$task_keep"
    export "$task_var"
  done
  unset AMENT_CURRENT_PREFIX COLCON_CURRENT_PREFIX
}

openarm_source_ros() {
  local task_mode="${1:-mock}"
  [[ "$task_mode" == mock || "$task_mode" == real ]] || { echo 'Unknown ROS mode' >&2; return 1; }
  openarm_clear_ros_paths /opt/ros/humble "$HOME/ros2_ws/install" "$HOME/openarm-official-compare/install"
  source /opt/ros/humble/setup.bash || return 1
  source "$HOME/ros2_ws/install/setup.bash" || return 1
  if [[ "$task_mode" == real ]]; then
    # An underlay setup can itself include this overlay in its recorded chain.
    # Remove just these entries again before sourcing it at the final priority.
    openarm_clear_ros_paths "$HOME/openarm-official-compare/install"
    source "$HOME/openarm-official-compare/install/local_setup.bash" || return 1
  fi
}
