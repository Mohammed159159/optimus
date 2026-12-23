#!/usr/bin/env bash
# Set up an operator PC to watch and control the robot: arcade HUD and RViz.
#
# Builds only optimus_operator and the packages it needs (optimus_interfaces,
# optimus_eval, optimus_description), so it works with ROS 2 Humble or Jazzy.
# ROS 2 itself must already be installed.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: setup_operator_env.sh [--domain-id N] [--dry-run]

  --domain-id N  Also set ROS_DOMAIN_ID=N in new terminals; use the robot's value
  --dry-run      Print the commands without running them
  -h, --help     Show this help message

Uses the ROS 2 in ROS_DISTRO if set, otherwise the one in /opt/ros (Jazzy first).
~/.bashrc is then set up to load ROS 2 and the workspace.
EOF
}

DRY_RUN=false
DOMAIN_ID=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=true ;;
    --domain-id)
      [[ $# -ge 2 ]] || { echo "--domain-id needs a value" >&2; exit 2; }
      DOMAIN_ID="$2"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done

log() { echo "[setup_operator_env] $*"; }
die() { echo "[setup_operator_env] ERROR: $*" >&2; exit 1; }

run() {
  if [[ "${DRY_RUN}" == "true" ]]; then
    printf '+'; printf ' %q' "$@"; printf '\n'
  else
    "$@"
  fi
}

SUDO=(sudo)
if [[ "${EUID}" -eq 0 ]]; then
  SUDO=()
fi
as_root() { run ${SUDO[@]+"${SUDO[@]}"} "$@"; }

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ -n "${DOMAIN_ID}" ]] && ! [[ "${DOMAIN_ID}" =~ ^[0-9]+$ && "${DOMAIN_ID}" -le 232 ]]; then
  die "--domain-id must be a number from 0 to 232, got '${DOMAIN_ID}'."
fi

# --- ROS 2 distribution ------------------------------------------------------
DISTRO="${ROS_DISTRO:-}"
if [[ -z "${DISTRO}" ]]; then
  for candidate in jazzy humble; do
    if [[ -f "/opt/ros/${candidate}/setup.bash" ]]; then
      DISTRO="${candidate}"
      break
    fi
  done
fi
[[ -n "${DISTRO}" && -f "/opt/ros/${DISTRO}/setup.bash" ]] \
  || die "No ROS 2 Humble or Jazzy found in /opt/ros. Install ROS 2 first."
log "Using ROS 2 ${DISTRO}"
if [[ "${DISTRO}" != "jazzy" ]]; then
  log "NOTE: the robot runs Jazzy. Topics usually work across distributions; test the HUD buttons (services) early."
fi

# --- Packages ----------------------------------------------------------------
PACKAGES=(
  python3-colcon-common-extensions
  python3-pyqt5
  python3-yaml
  "ros-${DISTRO}-rviz2"
  "ros-${DISTRO}-xacro"
)
as_root apt-get update
as_root apt-get install -y "${PACKAGES[@]}"

# --- Build -------------------------------------------------------------------
build_operator() {
  cd "${REPO_ROOT}"
  set +u
  source "/opt/ros/${DISTRO}/setup.bash"
  set -u
  colcon build --symlink-install --packages-up-to optimus_operator \
    --cmake-args -DBUILD_TESTING=OFF
}
if [[ "${DRY_RUN}" == "true" ]]; then
  echo "+ colcon build --symlink-install --packages-up-to optimus_operator in ${REPO_ROOT}"
else
  log "Building optimus_operator and its dependencies..."
  (build_operator)
fi

# --- Load everything in new terminals ----------------------------------------
# One marked block at the end of ~/.bashrc, replaced on every run (the same
# marker setup_jetson_env.sh uses). Files that do not exist yet are skipped.
if [[ "${EUID}" -eq 0 ]]; then
  log "WARNING: running as root, so ~/.bashrc was not set up. Rerun as your normal user."
elif [[ "${DRY_RUN}" == "true" ]]; then
  echo "+ add a block to ~/.bashrc that loads /opt/ros/${DISTRO} and ${REPO_ROOT}/install${DOMAIN_ID:+ and sets ROS_DOMAIN_ID=${DOMAIN_ID}}"
else
  BASHRC="${HOME}/.bashrc"
  BEGIN="# >>> optimus autosource >>>"
  END="# <<< optimus autosource <<<"
  touch "${BASHRC}"
  if grep -qxF "${BEGIN}" "${BASHRC}" && ! grep -qxF "${END}" "${BASHRC}"; then
    die "The Optimus block in ${BASHRC} has no end line; delete it by hand and rerun."
  fi
  cp "${BASHRC}" "${BASHRC}.optimus.bak"
  {
    awk -v b="${BEGIN}" -v e="${END}" '$0==b{skip=1} !skip{print} $0==e{skip=0}' "${BASHRC}.optimus.bak"
    echo "${BEGIN}"
    for setup in "/opt/ros/${DISTRO}/setup.bash" "${REPO_ROOT}/install/local_setup.bash"; do
      printf '[ -f %q ] && source %q\n' "${setup}" "${setup}"
    done
    if [[ -n "${DOMAIN_ID}" ]]; then
      echo "export ROS_DOMAIN_ID=${DOMAIN_ID}"
    fi
    echo "${END}"
  } > "${BASHRC}"
  log "New terminals now load ROS 2 ${DISTRO} and Optimus (${BASHRC})."
fi

if [[ "${DRY_RUN}" == "true" ]]; then
  log "Dry run complete; nothing was changed."
  exit 0
fi

cat <<EOF
[setup_operator_env] Done. Use the same ROS_DOMAIN_ID and RMW_IMPLEMENTATION as the robot.
Then, in a new terminal (no sourcing needed):
  ros2 launch optimus_operator operator.launch.py task:=1 profile:=safe
EOF
