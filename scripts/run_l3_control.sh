#!/usr/bin/env bash
# One-command Control L3 bench in Gazebo (dev_mode:=control_only).
#
# Real subsystem under test: optimus_control (motion_controller_node).
# Dev mocks: mock_trajectory_node (planning), gt_odom_shim_node (estimation).
# Ensures clean startup (clears stale Gazebo/ROS processes and FastRTPS SHM)
# and full process-group teardown on Ctrl-C or Gazebo window close.
#
# Usage:
#   ./scripts/run_l3_control.sh                              # task 2, pure_pursuit
#   ./scripts/run_l3_control.sh --task 1                     # task 1
#   ./scripts/run_l3_control.sh --controller pid             # pid | stanley | pure_pursuit | mpc
#   ./scripts/run_l3_control.sh --odom ekf                   # ground_truth | ekf
#   ./scripts/run_l3_control.sh --headless --no-hud          # headless without HUD
#
# In a second terminal:
#   ./scripts/run.sh 2                                       # [s] Start, [x] Stop, [r] Reset, [q] Quit
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

TASK=2
CONTROLLER=pure_pursuit
ODOM=ground_truth
HEADLESS=false
HUD=true
EXTRA=()

while (($#)); do
  case "$1" in
    --task) TASK="${2:?--task needs a value (1 or 2)}"; shift 2 ;;
    --task=*) TASK="${1#*=}"; shift ;;
    --controller) CONTROLLER="${2:?--controller needs a value}"; shift 2 ;;
    --controller=*) CONTROLLER="${1#*=}"; shift ;;
    --odom) ODOM="${2:?--odom needs a value (ground_truth or ekf)}"; shift 2 ;;
    --odom=*) ODOM="${1#*=}"; shift ;;
    --headless) HEADLESS=true; shift ;;
    --no-hud) HUD=false; shift ;;
    -h|--help)
      sed -n '2,18p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *) EXTRA+=("$1"); shift ;;
  esac
done

if [[ "${TASK}" != "1" && "${TASK}" != "2" ]]; then
  echo "ERROR: --task must be 1 or 2 (got '${TASK}')" >&2
  exit 2
fi

case "${CONTROLLER}" in
  pid|stanley|pure_pursuit|mpc) ;;
  *)
    echo "ERROR: --controller must be pid|stanley|pure_pursuit|mpc (got '${CONTROLLER}')" >&2
    exit 2
    ;;
esac

case "${ODOM}" in
  ground_truth|ekf) ;;
  *)
    echo "ERROR: --odom must be ground_truth|ekf (got '${ODOM}')" >&2
    exit 2
    ;;
esac

clear_stale_processes() {
  local pattern="[i]gn gazebo|[r]uby .*ign|[r]os2 launch optimus_|[o]ptimus_simulation|[o]ptimus_control|[o]ptimus_eval|[t]wist_mux|[r]os2-daemon"
  if pgrep -f "${pattern}" >/dev/null 2>&1; then
    echo "[run_l3_control] Cleaning up leftover Gazebo/ROS processes..."
    pkill -TERM -f "${pattern}" >/dev/null 2>&1 || true
    sleep 1
    pkill -KILL -f "${pattern}" >/dev/null 2>&1 || true
  fi
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
}

clear_stale_processes

set +u
source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

echo "=================================================================="
echo " Control L3 bench | task=${TASK} | controller=${CONTROLLER} | odom=${ODOM}"
echo " Real: optimus_control   Mocks: mock_trajectory_node, odom=${ODOM}"
echo "------------------------------------------------------------------"
echo " Mission console (2nd terminal): ./scripts/run.sh ${TASK}"
echo " Teleop (2nd terminal): ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop"
echo " Ctrl-C or closing Gazebo tears down all processes cleanly."
echo "=================================================================="

LAUNCH=(ros2 launch optimus_bringup sim_bringup.launch.py
  "task:=${TASK}"
  dev_mode:=control_only
  "controller:=${CONTROLLER}"
  "odom_source:=${ODOM}"
  "headless:=${HEADLESS}"
  "enable_hud:=${HUD}")
if ((${#EXTRA[@]})); then
  LAUNCH+=("${EXTRA[@]}")
fi

LAUNCH_PID=""
cleanup() {
  trap - EXIT INT TERM
  echo ""
  echo "[run_l3_control] Shutting down Gazebo and all ROS 2 nodes..."
  if [[ -n "${LAUNCH_PID}" ]]; then
    kill -INT -"${LAUNCH_PID}" >/dev/null 2>&1 || true
    for _ in 1 2 3 4; do
      kill -0 "${LAUNCH_PID}" >/dev/null 2>&1 || break
      sleep 1
    done
    kill -KILL -"${LAUNCH_PID}" >/dev/null 2>&1 || true
    wait "${LAUNCH_PID}" >/dev/null 2>&1 || true
  fi
  pkill -KILL -f "[i]gn gazebo|[r]uby .*ign|[r]os2-daemon" >/dev/null 2>&1 || true
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true
  echo "[run_l3_control] Clean exit complete."
}
trap cleanup EXIT INT TERM

setsid "${LAUNCH[@]}" &
LAUNCH_PID=$!
wait "${LAUNCH_PID}" || true
