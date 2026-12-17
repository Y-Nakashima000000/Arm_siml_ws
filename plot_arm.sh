#!/usr/bin/env bash
set -e

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
layout="$workspace_dir/src/new_arm_moveit_config/config/plotjuggler_joints.xml"

source /opt/ros/humble/setup.bash
if [[ -f "$workspace_dir/install/local_setup.bash" ]]; then
  source "$workspace_dir/install/local_setup.bash"
fi

if ! ros2 pkg prefix plotjuggler_ros >/dev/null 2>&1; then
  printf '%s\n' 'PlotJuggler の ROS 2 プラグインが見つかりません。sudo apt install ros-humble-plotjuggler-ros でインストールしてください。' >&2
  exit 1
fi

exec ros2 run plotjuggler plotjuggler --nosplash --layout "$layout" "$@"
