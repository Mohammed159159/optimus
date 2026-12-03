#!/usr/bin/env bash
# Copyright 2026 Optimus Team
#
# Replay a recorded MCAP rosbag2 with --clock for offline Perception tuning
# (pair with: ros2 launch optimus_bringup sim_bringup.launch.py dev_mode:=perception_bag).

set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 <bag_dir> [--rate <r>] [--loop]" >&2
  exit 1
fi

BAG_DIR="$1"
shift

if [[ ! -d "${BAG_DIR}" ]]; then
  echo "[replay_bag] Bag directory not found: ${BAG_DIR}" >&2
  exit 1
fi

EXTRA_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --rate)
      EXTRA_ARGS+=("--rate" "$2")
      shift 2
      ;;
    --loop)
      EXTRA_ARGS+=("--loop")
      shift
      ;;
    *)
      echo "[replay_bag] Unknown option: $1" >&2
      exit 1
      ;;
  esac
done

echo "[replay_bag] Playing ${BAG_DIR} with --clock ${EXTRA_ARGS[*]:-}"
exec ros2 bag play "${BAG_DIR}" --clock "${EXTRA_ARGS[@]}"
