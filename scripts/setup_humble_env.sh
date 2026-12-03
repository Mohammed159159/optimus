#!/usr/bin/env bash
set -euo pipefail
sudo apt update
sudo apt install -y \
  ros-humble-ros-gz \
  ros-humble-robot-localization \
  ros-humble-depthimage-to-laserscan \
  ros-humble-twist-mux \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-rosbag2-storage-mcap \
  ros-humble-xacro \
  ros-humble-cv-bridge \
  ros-humble-plotjuggler-ros \
  python3-pytest
rosdep update
rosdep install --from-paths src --ignore-src -r -y
