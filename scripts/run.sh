#!/usr/bin/env bash
# Interactive mission & simulation operator console for Optimus AMR.
# Orchestrates resets EXTERNALLY in strict order so ROS 2 service callbacks never
# deadlock (docs/design/v2/mission_and_fsm.md §3 and interfaces.md §3).
set -euo pipefail

TASK="${1:-1}"
PROFILE="${2:-safe}"

has_service() {
  local srv="$1"
  local services="$2"
  printf '%s\n' "${services}" | grep -qx "${srv}"
}

call_trigger() {
  local srv="$1"
  timeout 3 ros2 service call "${srv}" std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true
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

print_controller_status() {
  python3 - <<'PY'
import sys
import rclpy
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters

NAMES = [
    'controller_type',
    'control_rate_hz',
    'pid_ky',
    'pid_kpsi',
    'pid_ki',
    'pid_integral_limit',
    'pid_use_feedforward',
    'pp_lookahead_min',
    'pp_lookahead_max',
    'pp_lookahead_gain',
    'v_max',
    'omega_max',
    'a_max',
    'alpha_max',
    'v_deadband',
    'v_stop_eps',
    'watchdog_timeout_s',
]

def fmt_val(pv):
    t = pv.type
    if t == ParameterType.PARAMETER_BOOL:
        return str(pv.bool_value).lower()
    if t == ParameterType.PARAMETER_INTEGER:
        return str(pv.integer_value)
    if t == ParameterType.PARAMETER_DOUBLE:
        return f'{pv.double_value:g}'
    if t == ParameterType.PARAMETER_STRING:
        return pv.string_value
    return '<unset>'

rclpy.init()
node = rclpy.create_node('optimus_console_param_probe')
client = node.create_client(GetParameters, '/motion_controller_node/get_parameters')
try:
    if not client.wait_for_service(timeout_sec=2.5):
        print('[run.sh] Controller status: /motion_controller_node not detected.')
        sys.exit(0)
    req = GetParameters.Request(names=NAMES)
    fut = client.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=2.5)
    res = fut.result()
    if res is None or len(res.values) != len(NAMES):
        print('[run.sh] Controller status: /motion_controller_node timed out.')
        sys.exit(0)
    print('--- Active Controller & Live Parameters ---')
    print('  status: RUNNING')
    for name, pv in zip(NAMES, res.values):
        print(f'  {name}: {fmt_val(pv)}')
    print('-------------------------------------------')
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
PY
}

do_start() {
  echo "[run.sh] Starting mission (/mission/start)..."
  timeout 3 ros2 service call /mission/start std_srvs/srv/Trigger "{}" || true
  print_controller_status
}

do_stop() {
  echo "[run.sh] Stopping robot immediately (/mission/stop)..."
  timeout 3 ros2 service call /mission/stop std_srvs/srv/Trigger "{}" || true
}

do_reset() {
  echo "[run.sh] Resetting Task ${TASK} (${PROFILE})..."
  local services
  services="$(timeout 2 ros2 service list 2>/dev/null || true)"

  if has_service /mission/stop "${services}"; then
    call_trigger /mission/stop
  fi
  teleport_gazebo_if_running
  if has_service /set_pose "${services}"; then
    timeout 3 ros2 service call /set_pose robot_localization/srv/SetPose \
      "{pose: {header: {frame_id: 'odom'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}}" \
      >/dev/null 2>&1 || true
  fi
  if has_service /world_model/reset "${services}"; then
    call_trigger /world_model/reset
  fi
  if has_service /eval/reset "${services}"; then
    call_trigger /eval/reset
  fi
  # TODO(bringup): Load config/profiles/${PROFILE}.yaml params and optionally start
  # MCAP rosbag2 recording into bags/task${TASK}_${PROFILE}_$(date +%Y%m%d_%H%M%S).
  if has_service /mission/reset "${services}"; then
    timeout 3 ros2 service call /mission/reset std_srvs/srv/Trigger "{}" || true
  fi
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
  echo "  [p] Params (show active controller & live parameters)"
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
    p|P) print_controller_status ;;
    q|Q) do_quit ;;
    *) ;;
  esac
done
