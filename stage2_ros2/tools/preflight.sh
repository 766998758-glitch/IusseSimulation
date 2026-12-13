#!/usr/bin/env bash
set -u
echo '=== OS ==='
cat /etc/os-release
echo '=== ROS ==='
printf 'ROS_DISTRO=%s\n' "${ROS_DISTRO:-unset}"
if [ "${ROS_DISTRO:-}" != humble ]; then
  echo 'STOP: source /opt/ros/humble/setup.bash and confirm ROS 2 Humble.'
  exit 1
fi
command -v ros2 || exit 1
echo '=== Gazebo Fortress ==='
ign gazebo --versions || exit 1
echo '=== Graphics (requires desktop DISPLAY) ==='
printf 'DISPLAY=%s\n' "${DISPLAY:-unset}"
if command -v glxinfo >/dev/null; then glxinfo -B; else echo 'Install mesa-utils for glxinfo.'; fi
echo '=== Required packages ==='
ros2 pkg prefix ros_gz_bridge || exit 1
echo 'Preflight inventory finished; rendering still requires the hover + check_streams test.'
