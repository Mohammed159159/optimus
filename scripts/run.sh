#!/usr/bin/env bash
# Interactive mission, profile, and RViz operator console for Optimus AMR.
# Works identically across Gazebo simulation and physical hardware by auto-detecting
# the active mode (supervisor_node sim_mode, then /clock / processes) and task (/mission/status), delegating resets
# to /optimus/reset_run (supervisor_node), and switching speed profiles live.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PROFILE_DIR="${WS_DIR}/src/optimus_bringup/config/profiles"

set +u
ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
[[ -f "${ROS_SETUP}" ]] || ROS_SETUP="$(ls /opt/ros/*/setup.bash 2>/dev/null | head -1)"
source "${ROS_SETUP}"
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi
set -u

TASK="${1:-}"
PROFILE="${2:-safe}"
MODE="unknown"

detect_mode() {
  # supervisor_node knows for certain, and also answers from another machine.
  case "$(timeout 4 ros2 param get /supervisor_node sim_mode 2>/dev/null || true)" in
    *True*) MODE="sim"; return ;;
    *False*) MODE="hardware"; return ;;
  esac
  if pgrep -f "gz sim|mujoco_sim_node" >/dev/null 2>&1; then
    MODE="sim"
    return
  fi
  local clock_info
  clock_info="$(timeout 2 ros2 topic info /clock 2>/dev/null || true)"
  if grep -qE "Publisher count: [1-9]" <<< "${clock_info}"; then
    MODE="sim"
    return
  fi
  if pgrep -f "hw_bringup.launch.py" >/dev/null 2>&1; then
    MODE="hardware"
    return
  fi
  local status_info
  status_info="$(timeout 2 ros2 topic info /mission/status 2>/dev/null || true)"
  if grep -qE "Publisher count: [1-9]" <<< "${status_info}"; then
    MODE="hardware"
  else
    MODE="offline"
  fi
}

detect_task() {
  local status_out detected
  status_out="$(timeout 2 ros2 topic echo --once /mission/status \
    --qos-reliability reliable --qos-durability transient_local 2>/dev/null || true)"
  detected="$(awk '/^task_mode:/ {print $2; exit}' <<< "${status_out}")"
  if [[ "${detected}" == "1" || "${detected}" == "2" ]]; then
    TASK="${detected}"
  elif [[ -z "${TASK}" ]]; then
    TASK="1"
  fi
}

detect_profile() {
  local speed name
  speed="$(timeout 4 ros2 param get /behavior_planner_node target_speed 2>/dev/null \
    | awk '/value is:/ {print $NF}' || true)"
  [[ -n "${speed}" ]] || return 0
  for name in safe fast turbo; do
    if awk -v s="${speed}" '$1 == "target_speed:" && $2 + 0 == s + 0 {found = 1}
        END {exit !found}' "${PROFILE_DIR}/${name}.yaml"; then
      PROFILE="${name}"
      return 0
    fi
  done
  PROFILE="custom (${speed} m/s)"
}

refresh_state() {
  detect_mode
  detect_task
  detect_profile
}

# Print "OK" or "LOST" depending on whether a message arrives within 4 s.
probe() {
  if timeout 4 ros2 topic echo --once "$1" "$2" --qos-reliability best_effort \
      >/dev/null 2>&1; then
    echo "OK"
  else
    echo "LOST"
  fi
}

do_info() {
  echo "[run.sh] Checking robot (about 4 s)..."
  local tmp state
  tmp="$(mktemp -d)"
  timeout 4 ros2 topic echo --once /mission/status optimus_interfaces/msg/MissionStatus \
    --qos-reliability reliable --qos-durability transient_local \
    >"${tmp}/mission" 2>/dev/null &
  timeout 4 ros2 topic echo --once /safety/estop_active std_msgs/msg/Bool \
    >"${tmp}/estop" 2>/dev/null &
  probe /odometry/filtered nav_msgs/msg/Odometry >"${tmp}/odom" &
  probe /camera/camera_info sensor_msgs/msg/CameraInfo >"${tmp}/camera" &
  if [[ "${MODE}" == "hardware" ]]; then
    probe /wheel_states sensor_msgs/msg/JointState >"${tmp}/mcu" &
  fi
  wait || true
  local names=(IDLE READY STOPPED ERROR FOLLOW_RIGHT SWITCH_LEFT FOLLOW_LEFT SWITCH_RIGHT FINISH)
  state="$(awk '/^state:/ {print $2}' "${tmp}/mission")"
  if [[ -n "${state}" ]]; then
    echo "  Mission : ${names[${state}]:-${state}} - $(sed -n 's/^status_message: //p' "${tmp}/mission")"
  else
    echo "  Mission : OFFLINE (planner not running; Start and Stop have no effect)"
  fi
  case "$(cat "${tmp}/estop")" in
    *true*) echo "  E-stop  : LOCKED" ;;
    *false*) echo "  E-stop  : CLEAR" ;;
    *) echo "  E-stop  : NO SIGNAL (twist_mux treats this as locked)" ;;
  esac
  if [[ -f "${tmp}/mcu" ]]; then echo "  ESP32   : $(cat "${tmp}/mcu")"; fi
  echo "  Odometry: $(cat "${tmp}/odom")"
  echo "  Camera  : $(cat "${tmp}/camera")"
  rm -rf "${tmp}"
}

place_robot_hint() {
  if [[ "${MODE}" == "hardware" ]]; then
    echo "[run.sh] Put the robot back at the start line BEFORE pressing [r]."
  fi
}

call_trigger() {
  local srv="$1"
  ros2 service call "${srv}" std_srvs/srv/Trigger "{}" >/dev/null 2>&1 || true
}

do_start() {
  echo "[run.sh] Starting mission (/mission/start)..."
  ros2 service call /mission/start std_srvs/srv/Trigger "{}" || true
}

do_stop() {
  echo "[run.sh] Stopping robot immediately (/mission/stop)..."
  ros2 service call /mission/stop std_srvs/srv/Trigger "{}" || true
  place_robot_hint
}

do_reset() {
  echo "[run.sh] Resetting Task ${TASK} (${MODE}, ${PROFILE}) via /optimus/reset_run..."
  if timeout 2 ros2 service list 2>/dev/null | grep -qx "/optimus/reset_run"; then
    ros2 service call /optimus/reset_run std_srvs/srv/Trigger "{}" || true
  else
    echo "[run.sh] /optimus/reset_run not found; running local fallback sequence..."
    call_trigger /mission/stop
    if [[ "${MODE}" == "sim" ]]; then
      if timeout 1 ros2 service list 2>/dev/null | grep -qx "/sim/reset_pose"; then
        call_trigger /sim/reset_pose
      else
        local world_name="task${TASK}_world"
        local pose_req='name: "optimus", position: {x: 0.0, y: 0.0, z: 0.01}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}'
        if command -v gz >/dev/null 2>&1; then
          gz service -s "/world/${world_name}/set_pose" \
            --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
            --timeout 1500 --req "${pose_req}" >/dev/null 2>&1 || true
        fi
      fi
    fi
    ros2 service call /set_pose robot_localization/srv/SetPose \
      "{pose: {header: {frame_id: 'odom'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}}" \
      >/dev/null 2>&1 || true
    call_trigger /world_model/reset
    call_trigger /eval/reset
    ros2 service call /mission/reset std_srvs/srv/Trigger "{}" || true
  fi
  echo "[run.sh] Reset complete. Press [s] to start when READY."
}

apply_profile() {
  local chosen="$1"
  local yaml_path="${PROFILE_DIR}/${chosen}.yaml"
  if [[ ! -f "${yaml_path}" ]]; then
    echo "[run.sh] ERROR: Profile YAML not found: ${yaml_path}"
    return 1
  fi
  echo "[run.sh] Loading speed profile '${chosen}'..."
  ros2 param load /behavior_planner_node "${yaml_path}" || true
  ros2 param load /motion_controller_node "${yaml_path}" || true
  PROFILE="${chosen}"
  echo "[run.sh] Active profile -> ${PROFILE}"
}

do_profile() {
  echo ""
  echo "Select speed profile: [1] safe  [2] fast  [3] turbo  (current: ${PROFILE})"
  read -rsn1 pkey
  case "${pkey}" in
    1|s|S) apply_profile "safe" ;;
    2|f|F) apply_profile "fast" ;;
    3|t|T) apply_profile "turbo" ;;
    *) echo "[run.sh] Profile unchanged (${PROFILE})." ;;
  esac
}

do_rviz() {
  echo ""
  mapfile -t layouts < <("${SCRIPT_DIR}/rviz.sh" --list)
  if [[ ${#layouts[@]} -eq 0 ]]; then
    echo "[run.sh] No RViz layouts found."
    return
  fi
  echo "Open RViz2 layout:"
  for i in "${!layouts[@]}"; do
    printf "  [%d] %s\n" "$((i + 1))" "${layouts[$i]}"
  done
  printf "Select [1-%d] (Enter to cancel): " "${#layouts[@]}"
  read -r choice
  if [[ -z "${choice}" ]]; then
    return
  fi
  if ! [[ "${choice}" =~ ^[0-9]+$ ]] || (( choice < 1 || choice > ${#layouts[@]} )); then
    echo "[run.sh] Invalid selection '${choice}'."
    return
  fi
  local layout="${layouts[$((choice - 1))]}"
  mkdir -p "${WS_DIR}/log"
  local rviz_log="${WS_DIR}/log/rviz_${layout%.rviz}.log"
  setsid "${SCRIPT_DIR}/rviz.sh" "${layout}" >"${rviz_log}" 2>&1 &
  echo "[run.sh] Launched RViz2 (${layout}) | log: ${rviz_log}"
}

do_quit() {
  echo ""
  echo "[run.sh] Exiting operator console (bringup left running)."
  exit 0
}

print_menu() {
  echo ""
  echo "================================================================"
  echo " Optimus Operator Console | Mode: ${MODE} | Task: ${TASK} | Profile: ${PROFILE}"
  echo "================================================================"
  echo "  [s] Start (/mission/start)"
  echo "  [x] Stop  (/mission/stop — zero vel, engages software E-stop)"
  echo "  [r] Reset / Next Run (/optimus/reset_run)"
  echo "  [p] Switch Profile (safe / fast / turbo — live param load)"
  echo "  [v] Open RViz2 layout (from optimus_eval/rviz/)"
  echo "  [i] Robot status (mission, E-stop, ESP32, odometry, camera)"
  echo "  [d] Re-detect mode, task & profile"
  echo "  [q] Quit console (keeps bringup running)"
  echo "----------------------------------------------------------------"
}

trap 'do_quit' INT TERM
refresh_state
print_menu

while true; do
  read -rsn1 key
  case "${key}" in
    s|S) do_start ;;
    x|X) do_stop ;;
    r|R) do_reset ;;
    p|P) do_profile; print_menu ;;
    v|V) do_rviz; print_menu ;;
    i|I) do_info ;;
    d|D) refresh_state; print_menu ;;
    q|Q) do_quit ;;
    *) ;;
  esac
done
