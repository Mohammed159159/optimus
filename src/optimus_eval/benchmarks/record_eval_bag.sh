#!/usr/bin/env bash
# Copyright 2026 Optimus Team
#
# Record an MCAP rosbag2 containing the topics required by optimus_eval
# offline benchmarks (Planning, Control, Perception) and PlotJuggler/RViz replay.

set -euo pipefail

usage() {
  cat <<'EOF'
Usage: record_eval_bag.sh [--mode all|planning|control|perception|estimation] [--task 1|2] [--out DIR]

Options:
  --mode   Topic preset to record (default: all)
             all        - Planning + Control + Perception + Estimation + /eval/* + TF
             planning   - /mission/status, /planning/trajectory, /planning/path_viz, /ground_truth/odom
             control    - /ground_truth/odom, /planning/trajectory, /cmd_vel_nav, /cmd_vel, /eval/*
             perception - /ground_truth/odom, /perception/lane_state, /perception/obstacles, /environment/state
             estimation - /odometry/filtered, /ground_truth/odom, /wheel/odom, /imu/data, /estimation/*
  --task   Task number used in the default bag folder name (default: 2)
  --out    Output bag directory (default: <repo>/bags/eval_<mode>_task<task>_<timestamp>)
  -h,--help Show this help message
EOF
}

MODE="all"
TASK="2"
OUT_DIR=""

while (($#)); do
  case "$1" in
    --mode) MODE="${2:?--mode requires a value}"; shift 2 ;;
    --mode=*) MODE="${1#*=}"; shift ;;
    --task) TASK="${2:?--task requires a value}"; shift 2 ;;
    --task=*) TASK="${1#*=}"; shift ;;
    --out) OUT_DIR="${2:?--out requires a path}"; shift 2 ;;
    --out=*) OUT_DIR="${1#*=}"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[record_eval_bag] Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
STAMP="$(date +%Y%m%d_%H%M%S)"
if [[ -z "${OUT_DIR}" ]]; then
  OUT_DIR="${REPO_ROOT}/bags/eval_${MODE}_task${TASK}_${STAMP}"
fi

if [[ -e "${OUT_DIR}" ]]; then
  echo "[record_eval_bag] Output path already exists: ${OUT_DIR}" >&2
  exit 1
fi

TOPICS_PLANNING=(
  /mission/status
  /planning/trajectory
  /planning/path_viz
  /ground_truth/odom
)

TOPICS_CONTROL=(
  /ground_truth/odom
  /odometry/filtered
  /planning/trajectory
  /cmd_vel_nav
  /cmd_vel
  /eval/tracking_error_y
  /eval/tracking_error_psi
  /eval/min_tape_clearance
  /eval/tape_touches
  /eval/obstacle_collisions
)

TOPICS_PERCEPTION=(
  /ground_truth/odom
  /perception/lane_state
  /perception/obstacles
  /environment/state
  /eval/perception_lane_err_y
  /eval/perception_lane_err_psi
)

TOPICS_ESTIMATION=(
  /ground_truth/odom
  /odometry/filtered
  /wheel/odom
  /imu/data
  /estimation/wheel/odom
  /estimation/imu/data
  /eval/estimation_err_xy
  /eval/estimation_err_yaw
  /tf
  /tf_static
)

case "${MODE}" in
  planning) TOPICS=("${TOPICS_PLANNING[@]}") ;;
  control) TOPICS=("${TOPICS_CONTROL[@]}") ;;
  perception) TOPICS=("${TOPICS_PERCEPTION[@]}") ;;
  estimation) TOPICS=("${TOPICS_ESTIMATION[@]}") ;;
  all)
    TOPICS=(
      "${TOPICS_PLANNING[@]}"
      "${TOPICS_CONTROL[@]}"
      "${TOPICS_PERCEPTION[@]}"
      "${TOPICS_ESTIMATION[@]}"
      /eval/planning_peak_curvature
      /eval/planning_min_corridor_margin
      /eval/elapsed_time
      /eval/finished
    )
    ;;
  *)
    echo "[record_eval_bag] Invalid --mode: ${MODE} (expected: all|planning|control|perception|estimation)" >&2
    exit 2
    ;;
esac

# Deduplicate topic list while preserving order.
declare -A SEEN=()
UNIQUE_TOPICS=()
for t in "${TOPICS[@]}"; do
  if [[ -z "${SEEN[${t}]+x}" ]]; then
    SEEN["${t}"]=1
    UNIQUE_TOPICS+=("${t}")
  fi
done

mkdir -p "$(dirname "${OUT_DIR}")"
echo "[record_eval_bag] Recording MCAP bag (mode=${MODE}, task=${TASK}) to: ${OUT_DIR}"
echo "[record_eval_bag] Press Ctrl+C when the run finishes."

exec ros2 bag record -s mcap -o "${OUT_DIR}" --topics "${UNIQUE_TOPICS[@]}"
