#!/usr/bin/env bash
# Make every new terminal load ROS 2, the micro-ROS agent, librealsense and
# Optimus, by keeping one marked block at the end of ~/.bashrc.
set -euo pipefail

usage() {
  cat <<'USAGE'
Usage: setup_autosource.sh [--dry-run | --remove] [WORKSPACE...]

Run once on the robot. Finds the workspaces in /opt/optimus_deps and your home folder that contain
micro_ros_agent, librealsense2 or realsense2_camera. List workspaces yourself
(e.g. ~/microros_ws ~/realsense_ws) to skip the search; later ones win.

  --dry-run    Print the block without changing ~/.bashrc
  --remove     Remove the block from ~/.bashrc
  -h, --help   Show this help message
USAGE
}

log() { echo "[setup_autosource] $*"; }
die() { echo "[setup_autosource] ERROR: $*" >&2; exit 1; }

MODE=install
WORKSPACES=()
for arg in "$@"; do
  case "${arg}" in
    --dry-run) MODE=dry-run ;;
    --remove) MODE=remove ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "Unknown argument: ${arg}" >&2; usage >&2; exit 2 ;;
    *) WORKSPACES+=("$(realpath -m "${arg}")") ;;
  esac
done
[[ "${EUID}" -ne 0 ]] || die "Run this without sudo; it edits your own ~/.bashrc."

BASHRC="${HOME}/.bashrc"
BEGIN="# >>> optimus autosource >>>"
END="# <<< optimus autosource <<<"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# Print ~/.bashrc without our block.
without_block() {
  [[ -f "${BASHRC}" ]] || return 0
  if grep -qxF "${BEGIN}" "${BASHRC}" && ! grep -qxF "${END}" "${BASHRC}"; then
    die "The block in ${BASHRC} has no end line; fix it by hand."
  fi
  awk -v b="${BEGIN}" -v e="${END}" '$0==b{skip=1} !skip{print} $0==e{skip=0}' "${BASHRC}"
}

# Replace ~/.bashrc with stdin, keeping a backup of the version without our block. Writes through symlinks.
save_bashrc() {
  local new
  new="$(mktemp)"
  cat > "${new}"
  bash -n "${new}" || { rm -f "${new}"; die "The result would not be valid bash; ${BASHRC} is unchanged."; }
  if [[ -f "${BASHRC}" ]] && ! grep -qxF "${BEGIN}" "${BASHRC}"; then
    cp "${BASHRC}" "${BASHRC}.optimus.bak"
  fi
  cat "${new}" > "${BASHRC}"
  rm -f "${new}"
}

if [[ "${MODE}" == "remove" ]]; then
  CONTENT="$(without_block)"
  printf '%s\n' "${CONTENT}" | save_bashrc
  log "Removed from ${BASHRC}. Open a new terminal."
  exit 0
fi

DISTRO="${ROS_DISTRO:-}"
if [[ -z "${DISTRO}" ]]; then
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    DISTRO=jazzy
  else
    DISTRO="$(ls /opt/ros 2>/dev/null | head -1)"
  fi
fi
[[ -f "/opt/ros/${DISTRO}/setup.bash" ]] || die "ROS 2 not found in /opt/ros."

# Print the workspace holding a package, preferring the one setup_jetson_env.sh builds.
find_workspace() {
  local pkg="$1" hit found=() deps="${OPTIMUS_DEPS_WS:-/opt/optimus_deps}"
  while IFS= read -r hit; do
    hit="${hit%%/install/*}"
    if [[ "${hit}" == "${deps}" ]]; then
      echo "${hit}"
      return
    fi
    found+=("${hit}")
  done < <({ find "${deps}" "${HOME}" -maxdepth 8 -type f \
    -path "*/install/*/colcon-core/packages/${pkg}" 2>/dev/null || true; } | sort -u)
  if [[ "${#found[@]}" -gt 1 ]]; then
    log "WARNING: ${pkg} is in several workspaces: ${found[*]}. Using the first; list workspaces to choose." >&2
  fi
  echo "${found[0]:-}"
}

if [[ "${#WORKSPACES[@]}" -eq 0 ]]; then
  for pkg in micro_ros_agent librealsense2 realsense2_camera; do
    ws="$(find_workspace "${pkg}")"
    [[ -n "${ws}" ]] || continue
    log "Found ${pkg} in ${ws}"
    [[ " ${WORKSPACES[*]:-} " == *" ${ws} "* ]] || WORKSPACES+=("${ws}")
  done
fi
for ws in ${WORKSPACES[@]+"${WORKSPACES[@]}"}; do
  [[ -f "${ws}/install/local_setup.bash" ]] || die "${ws} is not a built workspace (no install/local_setup.bash)."
done

FILES=("/opt/ros/${DISTRO}/setup.bash")
for ws in ${WORKSPACES[@]+"${WORKSPACES[@]}"}; do
  FILES+=("${ws}/install/local_setup.bash")
done
FILES+=("${REPO_ROOT}/install/local_setup.bash")   # last, so Optimus wins

BLOCK="${BEGIN}
# Written by scripts/setup_autosource.sh; run it again instead of editing.
for _optimus_setup in \\
$(printf '  %q \\\n' "${FILES[@]}")
; do
  [ -f \"\$_optimus_setup\" ] && source \"\$_optimus_setup\"
done
unset _optimus_setup
${END}"

if [[ "${MODE}" == "dry-run" ]]; then
  echo "${BLOCK}"
  exit 0
fi

CONTENT="$(without_block)"
printf '%s\n%s\n' "${CONTENT}" "${BLOCK}" | save_bashrc
log "Updated ${BASHRC} (original kept in ${BASHRC}.optimus.bak)."
if OLD="$(grep -nE '^[[:space:]]*(source|\.)[[:space:]].*setup\.(ba)?sh' <<< "${CONTENT}")"; then
  log "These older lines still run first and can probably be deleted:"
  echo "${OLD}"
fi

# --- Verify in a clean shell, as a new terminal would see it -------------------
PACKAGES="micro_ros_agent realsense2_camera"
if [[ -f "${REPO_ROOT}/install/local_setup.bash" ]]; then
  PACKAGES+=" optimus_bringup"
else
  log "NOTE: Optimus is not built yet; new terminals load it once you build it."
fi
env -i HOME="${HOME}" PATH=/usr/local/bin:/usr/bin:/bin BLOCK="${BLOCK}" PACKAGES="${PACKAGES}" bash --noprofile --norc -c '
  eval "$BLOCK"
  missing=0
  for pkg in $PACKAGES; do
    if path="$(ros2 pkg prefix "$pkg" 2>/dev/null)"; then echo "  OK       $pkg ($path)"
    else echo "  MISSING  $pkg"; missing=1; fi
  done
  driver="$(ros2 pkg prefix realsense2_camera 2>/dev/null)/lib/librealsense2_camera.so"
  if [ -f "$driver" ]; then echo "  camera uses $(ldd "$driver" | awk "/librealsense2\.so/{print \$3}")"; fi
  exit "$missing"' \
  || die "Something is missing. If it is installed elsewhere, list its workspace: setup_autosource.sh ~/microros_ws ~/other_ws"
log "Done. Open a new terminal; no sourcing needed."
