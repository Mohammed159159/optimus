#!/usr/bin/env bash
# Skeleton between-run operator script (< 30 s turnaround for PDF §7.3's 3-run rule).
# Orchestrates resets EXTERNALLY in strict order so ROS 2 service callbacks never deadlock
# (see docs/design/v2/mission_and_fsm.md §3 and interfaces.md §3).
set -euo pipefail

TASK="${1:-1}"
PROFILE="${2:-safe}"

echo "[next_run] Preparing Task ${TASK} with profile '${PROFILE}'..."

# 1. Stop any active motion cleanly before resetting state
ros2 service call /mission/stop std_srvs/srv/Trigger "{}" || true

# 2. Reset EKF pose to (0, 0, 0), then World Model, then Evaluator, then Mission FSM
# TODO(bringup): Load config/profiles/${PROFILE}.yaml params before /mission/reset
# and start MCAP rosbag2 recording into bags/task${TASK}_${PROFILE}_$(date +%Y%m%d_%H%M%S).
ros2 service call /set_pose robot_localization/srv/SetPose \
  "{pose: {header: {frame_id: 'odom'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}}" || true
ros2 service call /world_model/reset std_srvs/srv/Trigger "{}" || true
ros2 service call /eval/reset std_srvs/srv/Trigger "{}" || true
ros2 service call /mission/reset std_srvs/srv/Trigger "{}"

read -r -p "[next_run] Robot armed? Press [Enter] to call /mission/start..."
ros2 service call /mission/start std_srvs/srv/Trigger "{}"
