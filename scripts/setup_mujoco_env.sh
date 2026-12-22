#!/usr/bin/env bash
set -euo pipefail

# Optional MuJoCo setup for ROS 2 Jazzy (Ubuntu 24.04 / Python 3.12).
# Installs headless/windowed OpenGL dependencies if missing and installs
# mujoco into user-site Python 3.12 so `ros2 launch` resolves it natively.

MISSING_PKGS=()
for pkg in libegl1 libgl1 libglfw3 python3-pip; do
  if ! dpkg -s "${pkg}" >/dev/null 2>&1; then
    MISSING_PKGS+=("${pkg}")
  fi
done

# Optional OSMesa fallback for software-only environments
if ! dpkg -s libosmesa6 >/dev/null 2>&1 && [[ "${OPTIMUS_MUJOCO_APT:-0}" == "1" ]]; then
  MISSING_PKGS+=(libosmesa6)
fi

if [[ ${#MISSING_PKGS[@]} -gt 0 ]]; then
  echo "[setup_mujoco_env] Installing missing packages: ${MISSING_PKGS[*]}"
  sudo apt update
  sudo apt install -y "${MISSING_PKGS[@]}"
else
  echo "[setup_mujoco_env] Required packages (libegl1, libgl1, libglfw3, python3-pip) already installed."
fi

echo "[setup_mujoco_env] Installing mujoco>=3.2,<4.0 into user-site Python 3..."
# Ubuntu 24.04 marks system Python as externally managed (PEP 668). --user keeps
# the install out of apt-owned site-packages.
python3 -m pip install --user --break-system-packages --upgrade "mujoco>=3.2,<4.0"

echo "[setup_mujoco_env] Verifying MuJoCo import, MjSpec, and headless offscreen Renderer..."
check_renderer() {
  local backend="$1"
  MUJOCO_GL="${backend}" python3 - <<'PY'
import os
import mujoco

spec = mujoco.MjSpec()
body = spec.worldbody.add_body(name="box_body", pos=[0.0, 0.0, 0.5])
body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.1, 0.1, 0.1], rgba=[0.2, 0.5, 0.8, 1.0])
spec.worldbody.add_camera(name="cam", pos=[0.5, 0.0, 0.5], xyaxes=[0, 1, 0, 0, 0, 1])
model = spec.compile()
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
with mujoco.Renderer(model, height=64, width=64) as renderer:
    renderer.update_scene(data, camera="cam")
    img = renderer.render()
    assert img.shape == (64, 64, 3), f"Unexpected RGB shape: {img.shape}"
print(f"[setup_mujoco_env] OK: mujoco {mujoco.__version__} verified with MUJOCO_GL={os.environ.get('MUJOCO_GL')}")
PY
}

if ! check_renderer "egl" 2>/dev/null; then
  echo "[setup_mujoco_env] EGL renderer unavailable; trying osmesa fallback..."
  if ! check_renderer "osmesa"; then
    echo "[setup_mujoco_env] ERROR: Neither EGL nor OSMesa offscreen rendering succeeded." >&2
    exit 1
  fi
fi
