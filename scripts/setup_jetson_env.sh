#!/usr/bin/env bash
# Install Optimus dependencies on an NVIDIA Jetson driving an ESP32 (micro-ROS)
# and a RealSense D435i.
#
# Requires JetPack 7.x (Ubuntu 24.04, arm64): ROS 2 Jazzy has no apt packages
# for the Ubuntu 22.04 used by JetPack 6. Gazebo, MuJoCo, RViz and PlotJuggler
# are left out; run those on a workstation set up with setup_jazzy_env.sh.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: setup_jetson_env.sh [--dry-run]

  --dry-run    Check the platform and print the commands without running them
  -h, --help   Show this help message

The micro-ROS agent and librealsense are built in /opt/optimus_deps; set
OPTIMUS_DEPS_WS to use another folder. ~/.bashrc is then set up to load them.
EOF
}

DRY_RUN=false
for arg in "$@"; do
  case "${arg}" in
    --dry-run) DRY_RUN=true ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: ${arg}" >&2; usage >&2; exit 2 ;;
  esac
done

log() { echo "[setup_jetson_env] $*"; }
die() { echo "[setup_jetson_env] ERROR: $*" >&2; exit 1; }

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

# --no-remove: stop instead of uninstalling JetPack packages (e.g. NVIDIA's
# OpenCV build) if they conflict with the Ubuntu packages ROS needs.
apt_install() {
  as_root apt-get install -y --no-remove "$@" \
    || die "apt could not install the packages above. If it wanted to remove JetPack packages, resolve that conflict by hand and rerun."
}

DEPS_WS="${OPTIMUS_DEPS_WS:-/opt/optimus_deps}"
MICRO_ROS_AGENT_COMMIT=81c801d913ee5a763f200cf26a39b860a2c491e5  # jazzy branch
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# --- Platform checks ---------------------------------------------------------
ARCH="$(dpkg --print-architecture)"
[[ "${ARCH}" == "arm64" ]] || die "Expected an arm64 Jetson, found ${ARCH}. Use setup_jazzy_env.sh on a workstation."

OS_ID="$(. /etc/os-release && echo "${ID}:${VERSION_ID}")"
[[ "${OS_ID}" == "ubuntu:24.04" ]] || die "ROS 2 Jazzy needs Ubuntu 24.04, found ${OS_ID}. Flash JetPack 7.2 or newer on Orin boards; older Jetsons need a Jazzy container."

MODEL="$(tr -d '\0' 2>/dev/null </proc/device-tree/model || true)"
if [[ ! -f /etc/nv_tegra_release && "${MODEL}" != *[Jj]etson* ]]; then
  log "WARNING: no Jetson detected (model: ${MODEL:-unknown}); continuing on arm64 Ubuntu 24.04."
else
  log "Detected ${MODEL:-Jetson}"
fi

# --- ROS 2 apt repository ----------------------------------------------------
as_root apt-get update
if [[ -z "$(apt-cache madison ros-jazzy-ros-base 2>/dev/null)" ]]; then
  log "Adding the ROS 2 apt repository..."
  apt_install software-properties-common curl ca-certificates
  as_root add-apt-repository -y universe
  RELEASES=https://github.com/ros-infrastructure/ros-apt-source/releases
  if [[ "${DRY_RUN}" == "true" ]]; then
    echo "+ download and install the latest ros2-apt-source package from ${RELEASES}"
  else
    VERSION="$(curl -fsSL -o /dev/null -w '%{url_effective}' "${RELEASES}/latest" | awk -F/ '{print $NF}')"
    TMP_DIR="$(mktemp -d)"
    trap 'rm -rf "${TMP_DIR}"' EXIT
    curl -fsSL -o "${TMP_DIR}/ros2-apt-source.deb" \
      "${RELEASES}/download/${VERSION}/ros2-apt-source_${VERSION}.noble_all.deb"
    as_root dpkg -i "${TMP_DIR}/ros2-apt-source.deb"
  fi
  as_root apt-get update
fi

# --- Packages ----------------------------------------------------------------
PACKAGES=(
  build-essential
  cmake
  git
  libssl-dev
  libudev-dev
  libusb-1.0-0-dev
  pkg-config
  python3-colcon-common-extensions
  python3-numpy
  python3-opencv
  python3-pyqt5
  python3-rosdep
  python3-yaml
  ros-jazzy-ament-cmake-gtest
  ros-jazzy-ament-lint-auto
  ros-jazzy-cv-bridge
  ros-jazzy-image-transport-plugins
  ros-jazzy-micro-ros-msgs
  ros-jazzy-realsense2-camera
  ros-jazzy-rmw-cyclonedds-cpp
  ros-jazzy-robot-localization
  ros-jazzy-robot-state-publisher
  ros-jazzy-ros-base
  ros-jazzy-rosbag2-storage-mcap
  ros-jazzy-teleop-twist-keyboard
  ros-jazzy-twist-mux
  ros-jazzy-visualization-msgs
  ros-jazzy-xacro
)
apt_install "${PACKAGES[@]}"

# Pick up any dependency later added to a package.xml, minus desktop/simulation.
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  as_root rosdep init
fi
run rosdep update --rosdistro jazzy
run rosdep install --from-paths "${REPO_ROOT}/src" --ignore-src -y --rosdistro jazzy \
  --dependency-types build --dependency-types buildtool \
  --dependency-types build_export --dependency-types buildtool_export \
  --dependency-types exec \
  --skip-keys "ros_gz_bridge ros_gz_image ros_gz_sim rviz2"

# --- Source builds -----------------------------------------------------------
# Owned by you, so building there needs no sudo.
if [[ ! -w "${DEPS_WS}" ]]; then
  as_root install -d -o "$(id -un)" -g "$(id -gn)" "${DEPS_WS}"
fi

# Fetch one tag or commit into the dependency workspace.
fetch_source() {
  local name="$1" url="$2" ref="$3" dir="${DEPS_WS}/src/$1"
  log "Fetching ${name} (${ref})..."
  run git init -q "${dir}"
  run git -C "${dir}" fetch -q --depth 1 "${url}" "${ref}"
  run git -C "${dir}" checkout -q --detach FETCH_HEAD
}

# micro_ros_agent has no Jazzy apt package.
fetch_source micro-ROS-Agent https://github.com/micro-ROS/micro-ROS-Agent.git "${MICRO_ROS_AGENT_COMMIT}"

# Jetson kernels lack the HID sensor drivers through which the apt librealsense
# reads the D435i IMU. Its USB backend (RSUSB) needs no kernel drivers. Build the
# version the apt realsense2_camera is linked against, so it can stand in for it.
if [[ "${DRY_RUN}" == "true" ]]; then
  RS_VERSION="<installed version>"
else
  RS_VERSION="$(dpkg-query -W -f '${Version}' ros-jazzy-librealsense2)"
  RS_VERSION="${RS_VERSION%%-*}"
fi
fetch_source librealsense https://github.com/IntelRealSense/librealsense.git "refs/tags/v${RS_VERSION}"
as_root install -m 644 "${DEPS_WS}/src/librealsense/config/99-realsense-libusb.rules" /etc/udev/rules.d/
as_root udevadm control --reload-rules
as_root udevadm trigger

# One package at a time with few jobs: 8 GB boards run out of memory otherwise.
build_deps() {
  cd "${DEPS_WS}"
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
  export MAKEFLAGS="${MAKEFLAGS:--j3}"
  colcon build --executor sequential --packages-select librealsense2 --cmake-args \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_LIBDIR=lib -DFORCE_RSUSB_BACKEND=ON \
    -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_GLSL_EXTENSIONS=OFF
  colcon build --executor sequential --packages-select micro_ros_agent --cmake-args \
    -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
}
if [[ "${DRY_RUN}" == "true" ]]; then
  echo "+ colcon build librealsense2 (RSUSB backend) and micro_ros_agent in ${DEPS_WS}"
else
  log "Building librealsense and the micro-ROS agent (this takes a while)..."
  (build_deps)
fi

# --- Device access (serial MCU/IMU, USB camera) -------------------------------
TARGET_USER="${SUDO_USER:-$(id -un)}"
if [[ "${TARGET_USER}" != "root" ]]; then
  as_root usermod -aG dialout,video "${TARGET_USER}"
fi

# --- Verify ------------------------------------------------------------------
if [[ "${DRY_RUN}" == "true" ]]; then
  log "Dry run complete; nothing was changed."
  exit 0
fi
set +u
source /opt/ros/jazzy/setup.bash
source "${DEPS_WS}/install/setup.bash"
set -u
ros2 pkg prefix micro_ros_agent >/dev/null || die "micro_ros_agent was not built."
RS_DRIVER="$(ros2 pkg prefix realsense2_camera)/lib/librealsense2_camera.so"
ldd "${RS_DRIVER}" | grep -q "librealsense2.*${DEPS_WS}" \
  || die "realsense2_camera is not using the librealsense built in ${DEPS_WS}; the IMU may not work."
python3 - <<'PY' || die "Python dependency check failed. A pip-installed numpy or opencv may be shadowing the apt version."
import cv2
import numpy as np
from cv_bridge import CvBridge
import rclpy  # noqa: F401

bridge = CvBridge()
img = np.zeros((4, 4, 3), dtype=np.uint8)
assert bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(img, 'bgr8'), 'bgr8').shape == img.shape
print(f'[setup_jetson_env] OK: OpenCV {cv2.__version__}, numpy {np.__version__}, cv_bridge')
PY

# --- Load everything in new terminals ----------------------------------------
# One marked block at the end of ~/.bashrc, replaced on every run. Optimus is
# loaded last so its packages win; files that do not exist yet are skipped.
if [[ "${EUID}" -eq 0 ]]; then
  log "WARNING: running as root, so ~/.bashrc was not set up. Rerun as your normal user."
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
    for setup in /opt/ros/jazzy/setup.bash "${DEPS_WS}/install/local_setup.bash" \
        "${REPO_ROOT}/install/local_setup.bash"; do
      printf '[ -f %q ] && source %q\n' "${setup}" "${setup}"
    done
    echo "${END}"
  } > "${BASHRC}"
  log "New terminals now load ROS 2, ${DEPS_WS} and Optimus (${BASHRC})."
fi

cat <<EOF
[setup_jetson_env] Done. Log out and back in for serial/camera group access, then build:
  cd ${REPO_ROOT}
  source ${DEPS_WS}/install/setup.bash
  colcon build --symlink-install --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
Then, in a new terminal (no sourcing needed):
  ros2 launch optimus_bringup hw_bringup.launch.py autonomy:=false
EOF
