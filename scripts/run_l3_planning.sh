#!/usr/bin/env bash
# One-command Planning L3 bench in Gazebo.
#
# Real subsystem under test: optimus_planning (behavior FSM + planner).
# Dev mocks: mock_environment_node (perception), gt_odom_shim_node (estimation),
#            mock_controller_node (control), auto-start of /mission/start.
#
# Usage:
#   ./scripts/run_l3_planning.sh                     # task 2, headed
#   ./scripts/run_l3_planning.sh --task 1            # task 1
#   ./scripts/run_l3_planning.sh --headless
#   ./scripts/run_l3_planning.sh --hud               # also launch the arcade HUD
#   ./scripts/run_l3_planning.sh --verify            # CI: exit 0 (PASS) / 1
#
# Expected FSM trace (task 2):
#   READY -> FOLLOW_RIGHT -> SWITCH_LEFT -> FOLLOW_LEFT ->
#   SWITCH_RIGHT -> FOLLOW_RIGHT -> FINISH
#
# Re-run: Ctrl-C stops Gazebo and every node, then run the same command again.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

TASK=2
HEADLESS=false
HUD=false
VERIFY=false
EXTRA=()

while (($#)); do
  case "$1" in
    --task) TASK="${2:?--task needs a value (1 or 2)}"; shift 2 ;;
    --task=*) TASK="${1#*=}"; shift ;;
    --headless) HEADLESS=true; shift ;;
    --hud) HUD=true; shift ;;
    --verify) VERIFY=true; shift ;;
    -h|--help)
      sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *) EXTRA+=("$1"); shift ;;  # e.g. use_sim_time:=true
  esac
done

if [[ "${TASK}" != "1" && "${TASK}" != "2" ]]; then
  echo "ERROR: --task must be 1 or 2 (got '${TASK}')" >&2
  exit 2
fi

set +u  # ROS setup scripts are not `set -u` safe
source /opt/ros/humble/setup.bash
source "${WS_DIR}/install/setup.bash"
set -u

echo "=================================================================="
echo " Planning L3 bench | task=${TASK} | headless=${HEADLESS}"
echo " Real: planning   Mocks: perception, estimation (GT odom), control"
if [[ "${TASK}" == "1" ]]; then
  echo " Expect: READY -> FOLLOW_RIGHT -> FINISH"
else
  echo " Expect: READY -> FOLLOW_RIGHT -> SWITCH_LEFT -> FOLLOW_LEFT ->"
  echo "         SWITCH_RIGHT -> FOLLOW_RIGHT -> FINISH"
fi
echo " Ctrl-C to stop; run the same command to re-run."
echo "=================================================================="

LAUNCH=(ros2 launch optimus_bringup sim_bringup.launch.py
  "task:=${TASK}" dev_mode:=planning_only "headless:=${HEADLESS}"
  "enable_hud:=${HUD}" odom_source:=ground_truth auto_start:=true
  mock_controller:=true)
if ((${#EXTRA[@]})); then
  LAUNCH+=("${EXTRA[@]}")
fi

if [[ "${VERIFY}" == "false" ]]; then
  exec "${LAUNCH[@]}"
fi

# Stale FastRTPS segments left by a hard kill can starve DDS. One line is enough.
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

LOG="$(mktemp -t l3_verify.XXXXXX.log)"
# Own process group, so one signal reaches Gazebo and every node.
setsid "${LAUNCH[@]}" >"${LOG}" 2>&1 &
PID=$!
trap 'kill -INT -"${PID}" 2>/dev/null || true' EXIT

DEADLINE=$((SECONDS + 150))
while ((SECONDS < DEADLINE)) && kill -0 "${PID}" 2>/dev/null; do
  grep -q 'L3 VERDICT:' "${LOG}" 2>/dev/null && break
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
grep -E 'MISSION STATE ->|PLAN MODE ->|L3 VERDICT:|SCORECARD' "${LOG}" || true
echo "------------------------------------------------------------------"
echo "log: ${LOG}"

if grep -q 'L3 VERDICT: PASS' "${LOG}"; then
  exit 0
fi
echo "L3 VERDICT: FAIL (no PASS verdict)"
exit 1
