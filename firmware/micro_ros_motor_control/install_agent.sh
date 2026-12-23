#!/bin/bash
# Installs the micro-ROS agent in ~/microros_ws (ROS 2 Humble on Ubuntu 22.04, Jazzy on 24.04).
# Run as your normal user, without sudo. Safe to run again if it stops halfway.
[ "$(id -u)" = 0 ] && { echo "Run this without sudo."; exit 1; }
HERE="$(cd "$(dirname "$0")" && pwd)"; exec > >(tee "$HERE/install_log.txt") 2>&1
FOUND=$(find "$HOME" -maxdepth 6 -type d -path '*/install/micro_ros_agent' 2>/dev/null | head -1)
[ -n "$FOUND" ] && { echo "Agent already installed: $FOUND"; echo "INSTALL OK"; exit 0; }
D=${ROS_DISTRO:-$(ls /opt/ros 2>/dev/null | head -1)}
[ -n "$D" ] && [ -f "/opt/ros/$D/setup.bash" ] || { echo "ROS 2 is not installed in /opt/ros. Install it first."; echo "INSTALL FAILED"; exit 1; }
echo "ROS 2 distro: $D"
set -eo pipefail
trap 'echo "INSTALL FAILED at line $LINENO"' ERR
source "/opt/ros/$D/setup.bash"
sudo apt-get update || echo "WARNING: apt update reported errors, continuing"
sudo apt-get install -y git build-essential cmake flex bison python3-pip python3-rosdep python3-colcon-common-extensions
mkdir -p "$HOME/microros_ws/src"; cd "$HOME/microros_ws"
[ -d src/micro_ros_setup ] || git clone -b "$D" https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update --rosdistro "$D"
rosdep install --from-paths src --ignore-src -y --rosdistro "$D"
colcon build --packages-select micro_ros_setup
source install/local_setup.bash
[ -d src/uros/micro-ROS-Agent ] || ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
ros2 pkg prefix micro_ros_agent
echo "INSTALL OK"
