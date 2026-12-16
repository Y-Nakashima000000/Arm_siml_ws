#!/usr/bin/env bash
set -e

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

exec colcon build --symlink-install \
  --packages-up-to new_arm_moveit_config moveit_servo \
  --packages-skip-regex '^moveit_resources($|_)' '^pilz_industrial_motion_planner_testutils$' \
  --cmake-args -DBUILD_TESTING=OFF \
  "$@"
