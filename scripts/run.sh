#!/usr/bin/env bash
# Interactive mission & simulation operator console for Optimus AMR.
# Orchestrates resets EXTERNALLY in strict order so ROS 2 service callbacks never
# deadlock (docs/design/v2/mission_and_fsm.md §3 and interfaces.md §3).
set -euo pipefail

TASK="${1:-1}"
PROFILE="${2:-safe}"

call_trigger() {
  local srv="$1"
  ros2 service call "${srv}" std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true
}

teleport_gazebo_if_running() {
  local world_name="task${TASK}_world"
  local pose_req='name: "optimus", position: {x: 0.0, y: 0.0, z: 0.01}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}'
  if command -v ign >/dev/null 2>&1; then
    ign service -s "/world/${world_name}/set_pose" \
      --reqtype ignition.msgs.Pose \
      --reptype ignition.msgs.Boolean \
      --timeout 1500 \
      --req "${pose_req}" >/dev/null 2>&1 || true
  elif command -v gz >/dev/null 2>&1; then
    gz service -s "/world/${world_name}/set_pose" \
      --reqtype gz.msgs.Pose \
      --reptype gz.msgs.Boolean \
      --timeout 1500 \
      --req "${pose_req}" >/dev/null 2>&1 || true
  fi
}

do_start() {
  echo "[run.sh] Starting mission (/mission/start)..."
  ros2 service call /mission/start std_srvs/srv/Trigger "{}" || true
}

do_stop() {
  echo "[run.sh] Stopping robot immediately (/mission/stop)..."
  ros2 service call /mission/stop std_srvs/srv/Trigger "{}" || true
}

do_reset() {
  echo "[run.sh] Resetting Task ${TASK} (${PROFILE})..."
  call_trigger /mission/stop
  teleport_gazebo_if_running
  ros2 service call /set_pose robot_localization/srv/SetPose \
    "{pose: {header: {frame_id: 'odom'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}}" \
    >/dev/null 2>&1 || true
  call_trigger /world_model/reset
  call_trigger /eval/reset
  # TODO(bringup): Load config/profiles/${PROFILE}.yaml params and optionally start
  # MCAP rosbag2 recording into bags/task${TASK}_${PROFILE}_$(date +%Y%m%d_%H%M%S).
  ros2 service call /mission/reset std_srvs/srv/Trigger "{}" || true
  echo "[run.sh] Reset complete. Press [s] to start when READY."
}

do_quit() {
  echo "[run.sh] Stopping robot and tearing down Gazebo + ROS 2 stack..."
  call_trigger /mission/stop
  pkill -INT -f "ros2 launch (optimus_bringup|optimus_simulation)" >/dev/null 2>&1 || true
  pkill -INT -f "ign gazebo|gz sim" >/dev/null 2>&1 || true
  echo "[run.sh] Teardown signal sent. Goodbye."
  exit 0
}

print_menu() {
  echo ""
  echo "=============================================="
  echo " Optimus Mission Console | Task: ${TASK} | Profile: ${PROFILE}"
  echo "=============================================="
  echo "  [s] Start (/mission/start)"
  echo "  [x] Stop  (/mission/stop — zero vel, stack stays up)"
  echo "  [r] Reset / Next Run (stop -> teleport -> reset all)"
  echo "  [q] Quit  (stop robot + tear down Gazebo & nodes)"
  echo "----------------------------------------------"
}

trap 'do_quit' INT TERM
print_menu

while true; do
  read -rsn1 key
  case "${key}" in
    s|S) do_start ;;
    x|X) do_stop ;;
    r|R) do_reset ;;
    q|Q) do_quit ;;
    *) ;;
  esac
done
