#!/usr/bin/env bash
# One-command Estimation L3 bench in Gazebo.
#
# Real subsystem under test: optimus_estimation (ekf_rl or wheel_only).
# Dev mocks: mock_trajectory_node, mock_controller_node (GT-driven S-curve).
# Observer: l3_estimation_verifier_node compares /odometry/filtered vs
#           /ground_truth/odom, checks TF + covariances + /set_pose reset.
#
# Usage:
#   ./scripts/run_l3_estimation.sh                     # task 2, ekf_rl, headed
#   ./scripts/run_l3_estimation.sh --task 1
#   ./scripts/run_l3_estimation.sh --estimator wheel_only
#   ./scripts/run_l3_estimation.sh --headless
#   ./scripts/run_l3_estimation.sh --hud               # also launch the arcade HUD
#   ./scripts/run_l3_estimation.sh --verify            # CI: exit 0 (PASS) / 1
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

TASK=2
ESTIMATOR="ekf_rl"
HEADLESS=false
HUD=false
VERIFY=false
EXTRA=()

while (($#)); do
  case "$1" in
    --task) TASK="${2:?--task needs a value (1 or 2)}"; shift 2 ;;
    --task=*) TASK="${1#*=}"; shift ;;
    --estimator) ESTIMATOR="${2:?--estimator needs a value (ekf_rl or wheel_only)}"; shift 2 ;;
    --estimator=*) ESTIMATOR="${1#*=}"; shift ;;
    --headless) HEADLESS=true; shift ;;
    --hud) HUD=true; shift ;;
    --verify) VERIFY=true; shift ;;
    -h|--help)
      sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *) EXTRA+=("$1"); shift ;;
  esac
done

if [[ "${TASK}" != "1" && "${TASK}" != "2" ]]; then
  echo "ERROR: --task must be 1 or 2 (got '${TASK}')" >&2
  exit 2
fi

if [[ "${ESTIMATOR}" != "ekf_rl" && "${ESTIMATOR}" != "wheel_only" ]]; then
  echo "ERROR: --estimator must be ekf_rl or wheel_only (got '${ESTIMATOR}'; custom_ekf is deferred/not implemented)" >&2
  exit 2
fi

set +u  # ROS setup scripts are not `set -u` safe
source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

echo "=================================================================="
echo " Estimation L3 bench | task=${TASK} | estimator=${ESTIMATOR} | headless=${HEADLESS}"
echo " Real: optimus_estimation   Mocks: mock_trajectory_node, mock_controller_node"
echo " Ctrl-C to stop; run the same command to re-run."
echo "=================================================================="

LAUNCH=(ros2 launch optimus_bringup sim_bringup.launch.py
  "task:=${TASK}" dev_mode:=estimation_only "estimator:=${ESTIMATOR}"
  "headless:=${HEADLESS}" "enable_hud:=${HUD}" auto_start:=true trace:=true)
if ((${#EXTRA[@]})); then
  LAUNCH+=("${EXTRA[@]}")
fi

if [[ "${VERIFY}" == "false" ]]; then
  exec "${LAUNCH[@]}"
fi

# Isolate L3 verification from Domain 0 background processes/MCP servers.
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-47}"

LOG="$(mktemp -t l3_estimation_verify.XXXXXX.log)"
setsid "${LAUNCH[@]}" >"${LOG}" 2>&1 &
PID=$!
trap 'kill -INT -"${PID}" 2>/dev/null || true' EXIT

DEADLINE=$((SECONDS + 150))
while ((SECONDS < DEADLINE)) && kill -0 "${PID}" 2>/dev/null; do
  grep -q 'L3 ESTIMATION VERDICT:' "${LOG}" 2>/dev/null && break
  sleep 1
done

kill -INT -"${PID}" 2>/dev/null || true
for _ in 1 2 3 4 5; do
  kill -0 "${PID}" 2>/dev/null || break
  sleep 1
done
kill -KILL -"${PID}" 2>/dev/null || true
wait "${PID}" 2>/dev/null || true

echo "------------------------------------------------------------------"
grep -E 'L3 ESTIMATION VERDICT:|SCORECARD|Conditioned' "${LOG}" || true
echo "------------------------------------------------------------------"
echo "log: ${LOG}"

if grep -q 'L3 ESTIMATION VERDICT: PASS' "${LOG}"; then
  exit 0
fi
echo "L3 ESTIMATION VERDICT: FAIL (no PASS verdict)"
exit 1
