#!/usr/bin/env bash
# Launch an RViz2 layout from optimus_eval/rviz/ with automatic sim-time detection.
#
# Usage:
#   ./scripts/rviz.sh                      # interactive layout picker
#   ./scripts/rviz.sh e2e_debug            # launch e2e_debug.rviz directly
#   ./scripts/rviz.sh perception_debug.rviz
#   ./scripts/rviz.sh /path/to/custom.rviz
#   ./scripts/rviz.sh --list               # list available layouts
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
SRC_RVIZ_DIR="${WS_DIR}/src/optimus_eval/rviz"

set +u
ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
[[ -f "${ROS_SETUP}" ]] || ROS_SETUP="$(ls /opt/ros/*/setup.bash 2>/dev/null | head -1)"
source "${ROS_SETUP}"
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
  source "${WS_DIR}/install/setup.bash"
fi
set -u

RVIZ_DIR="${SRC_RVIZ_DIR}"
if [[ ! -d "${RVIZ_DIR}" ]]; then
  PKG_PREFIX="$(ros2 pkg prefix optimus_eval 2>/dev/null || true)"
  if [[ -n "${PKG_PREFIX}" && -d "${PKG_PREFIX}/share/optimus_eval/rviz" ]]; then
    RVIZ_DIR="${PKG_PREFIX}/share/optimus_eval/rviz"
  fi
fi

list_configs() {
  find "${RVIZ_DIR}" -maxdepth 1 -type f -name '*.rviz' | sort
}

detect_sim_mode() {
  if pgrep -f "gz sim" >/dev/null 2>&1; then
    return 0
  fi
  local clock_info
  clock_info="$(timeout 2 ros2 topic info /clock 2>/dev/null || true)"
  if grep -qE "Publisher count: [1-9]" <<< "${clock_info}"; then
    return 0
  fi
  return 1
}

resolve_config() {
  local arg="$1"
  if [[ -f "${arg}" ]]; then
    printf '%s\n' "${arg}"
    return 0
  fi
  local stem="${arg%.rviz}"
  local candidate="${RVIZ_DIR}/${stem}.rviz"
  if [[ -f "${candidate}" ]]; then
    printf '%s\n' "${candidate}"
    return 0
  fi
  return 1
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  sed -n '2,9p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit 0
fi

if [[ "${1:-}" == "--list" ]]; then
  mapfile -t configs < <(list_configs)
  for cfg in "${configs[@]}"; do
    basename "${cfg}"
  done
  exit 0
fi

SELECTED=""
if [[ $# -ge 1 ]]; then
  if ! SELECTED="$(resolve_config "$1")"; then
    echo "ERROR: RViz config '$1' not found in ${RVIZ_DIR}." >&2
    exit 1
  fi
else
  mapfile -t configs < <(list_configs)
  if [[ ${#configs[@]} -eq 0 ]]; then
    echo "ERROR: No .rviz files found in ${RVIZ_DIR}." >&2
    exit 1
  fi
  echo "Available RViz2 layouts (${RVIZ_DIR}):"
  for i in "${!configs[@]}"; do
    printf "  [%d] %s\n" "$((i + 1))" "$(basename "${configs[$i]}")"
  done
  printf "Select layout [1-%d] (default 1): " "${#configs[@]}"
  read -r choice
  choice="${choice:-1}"
  if ! [[ "${choice}" =~ ^[0-9]+$ ]] || (( choice < 1 || choice > ${#configs[@]} )); then
    echo "ERROR: Invalid selection '${choice}'." >&2
    exit 1
  fi
  SELECTED="${configs[$((choice - 1))]}"
fi

USE_SIM_TIME="false"
MODE_LABEL="hardware (wall time)"
if detect_sim_mode; then
  USE_SIM_TIME="true"
  MODE_LABEL="simulation (/clock)"
fi

STEM="$(basename "${SELECTED}" .rviz | sed 's/[^[:alnum:]]/_/g; s/__*/_/g; s/^_//; s/_$//')"
NODE_NAME="rviz_${STEM}_$$"

echo "[rviz.sh] Launching $(basename "${SELECTED}") | mode=${MODE_LABEL} | use_sim_time=${USE_SIM_TIME}"
exec rviz2 -d "${SELECTED}" --ros-args -p "use_sim_time:=${USE_SIM_TIME}" -r "__node:=${NODE_NAME}"
