#!/usr/bin/env bash
# Interactive mission, profile, task, and RViz operator console for Optimus AMR.
# Works identically across Gazebo simulation and physical hardware by auto-detecting
# the active mode (/clock / Gazebo) and task (/mission/status), delegating resets
# to /optimus/reset_run (supervisor_node), and switching speed profiles live.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
PROFILE_DIR="${WS_DIR}/src/optimus_bringup/config/profiles"

set +u
source /opt/ros/humble/setup.bash
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi
set -u

TASK="${1:-}"
PROFILE="${2:-safe}"
MODE="unknown"

detect_mode() {
  if pgrep -f "ign gazebo|gz sim" >/dev/null 2>&1; then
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

refresh_state() {
  detect_mode
  detect_task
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
}

do_reset() {
  echo "[run.sh] Resetting Task ${TASK} (${MODE}, ${PROFILE}) via /optimus/reset_run..."
  if timeout 2 ros2 service list 2>/dev/null | grep -qx "/optimus/reset_run"; then
    ros2 service call /optimus/reset_run std_srvs/srv/Trigger "{}" || true
  else
    echo "[run.sh] /optimus/reset_run not found; running local fallback sequence..."
    call_trigger /mission/stop
    if [[ "${MODE}" == "sim" ]]; then
      local world_name="task${TASK}_world"
      local pose_req='name: "optimus", position: {x: 0.0, y: 0.0, z: 0.01}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}'
      if command -v ign >/dev/null 2>&1; then
        ign service -s "/world/${world_name}/set_pose" \
          --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean \
          --timeout 1500 --req "${pose_req}" >/dev/null 2>&1 || true
      elif command -v gz >/dev/null 2>&1; then
        gz service -s "/world/${world_name}/set_pose" \
          --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
          --timeout 1500 --req "${pose_req}" >/dev/null 2>&1 || true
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

teardown_stack() {
  call_trigger /mission/stop
  local pids=()
  mapfile -t pids < <(pgrep -f '[r]os2 launch optimus_bringup|[i]gn gazebo|[g]z sim' || true)
  if ((${#pids[@]})); then
    kill -INT "${pids[@]}" 2>/dev/null || true
    for _ in 1 2 3 4 5; do
      local alive=0 p
      for p in "${pids[@]}"; do
        if kill -0 "${p}" 2>/dev/null; then
          alive=1
        fi
      done
      (( alive == 0 )) && break
      sleep 1
    done
    kill -KILL "${pids[@]}" 2>/dev/null || true
  fi
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}

do_switch_task() {
  refresh_state
  local new_task="2"
  if [[ "${TASK}" == "2" ]]; then
    new_task="1"
  fi
  echo ""
  echo "[run.sh] Switching Task ${TASK} -> Task ${new_task} (${MODE}, profile=${PROFILE}) via clean bringup restart..."

  local launch_file="sim_bringup.launch.py"
  if [[ "${MODE}" == "hardware" ]]; then
    launch_file="hw_bringup.launch.py"
  fi

  # Preserve extra launch arguments (e.g., rviz:=true, headless:=true, dev_mode:=...) if running
  local prev_cmdline extra_args=()
  prev_cmdline="$({ pgrep -af '[r]os2 launch optimus_bringup' || true; } | head -n 1)"
  if [[ -n "${prev_cmdline}" ]]; then
    if grep -q "hw_bringup.launch.py" <<< "${prev_cmdline}"; then
      launch_file="hw_bringup.launch.py"
    fi
    for tok in ${prev_cmdline}; do
      if [[ "${tok}" == *":="* && "${tok}" != task:=* && "${tok}" != profile:=* ]]; then
        extra_args+=("${tok}")
      fi
    done
  fi

  if [[ "${launch_file}" == "hw_bringup.launch.py" ]] && \
     [[ ! -f "${WS_DIR}/src/optimus_bringup/launch/hw_bringup.launch.py" ]]; then
    echo "[run.sh] ERROR: hw_bringup.launch.py is not implemented yet; cannot restart hardware stack."
    return 1
  fi

  teardown_stack

  mkdir -p "${WS_DIR}/log"
  local log_file="${WS_DIR}/log/bringup_task${new_task}_$(date +%Y%m%d_%H%M%S).log"
  local cmd=(ros2 launch optimus_bringup "${launch_file}" "task:=${new_task}" "profile:=${PROFILE}")
  if ((${#extra_args[@]})); then
    cmd+=("${extra_args[@]}")
  fi

  setsid "${cmd[@]}" >"${log_file}" 2>&1 </dev/null &
  local new_pid=$!
  sleep 1
  if ! kill -0 "${new_pid}" 2>/dev/null; then
    echo "[run.sh] ERROR: Failed to launch ${launch_file}; check ${log_file}"
    return 1
  fi
  TASK="${new_task}"
  echo "[run.sh] Relaunched ${launch_file} (task:=${TASK}, profile:=${PROFILE}, pid=${new_pid})."
  echo "[run.sh] Logs: ${log_file}"
  echo "[run.sh] Waiting for /mission/status..."
  for _ in $(seq 1 20); do
    if timeout 1 ros2 service list 2>/dev/null | grep -qx "/mission/start"; then
      refresh_state
      echo "[run.sh] Task ${TASK} stack ready (${MODE})."
      return 0
    fi
    sleep 1
  done
  echo "[run.sh] Still starting up — check ${log_file} if needed."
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
  echo "[run.sh] Exiting operator console (bringup & Gazebo left running)."
  exit 0
}

print_menu() {
  echo ""
  echo "================================================================"
  echo " Optimus Operator Console | Mode: ${MODE} | Task: ${TASK} | Profile: ${PROFILE}"
  echo "================================================================"
  echo "  [s] Start (/mission/start)"
  echo "  [x] Stop  (/mission/stop — zero vel, engages E-stop in sim)"
  echo "  [r] Reset / Next Run (/optimus/reset_run)"
  echo "  [p] Switch Profile (safe / fast / turbo — live param load)"
  echo "  [t] Switch Task (1 <-> 2 — clean bringup restart)"
  echo "  [v] Open RViz2 layout (from optimus_eval/rviz/)"
  echo "  [d] Re-detect mode & task"
  echo "  [q] Quit console (keeps bringup & Gazebo running)"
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
    t|T) do_switch_task; print_menu ;;
    v|V) do_rviz; print_menu ;;
    d|D) refresh_state; print_menu ;;
    q|Q) do_quit ;;
    *) ;;
  esac
done
