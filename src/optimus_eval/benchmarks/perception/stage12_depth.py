import glob, math, os
import cv2
import numpy as np

# ---------------- camera model (same as the lane detector) ----------------
W, H = 640, 480
FX = FY = (W / 2) / math.tan(1.2217 / 2)     # ~457 px
CX, CY = W / 2, H / 2
CAM_X, CAM_Z, PITCH = 0.13, 0.18, math.radians(15.0)

# ---------------- Stage 1 settings ----------------
MIN_RANGE, MAX_RANGE = 0.25, 4.0              # metres (obstacle_detector_node params)


def stage1_valid(depth):
    """Stage 1: True where the depth pixel is a real, usable measurement."""
    return np.isfinite(depth) & (depth >= MIN_RANGE) & (depth <= MAX_RANGE)


def stage2_points(depth, valid):
    """Stage 2: every valid depth pixel -> 3D point (x fwd, y left, z up) in base_footprint.
    Returns three H x W arrays; invalid pixels are NaN."""
    v, u = np.indices(depth.shape)                    # row and column number of every pixel
    d = np.where(valid, depth, np.nan)                # throw away invalid pixels
    # 1) pixel + depth -> point in the camera frame (x right, y down, z out of the lens)
    xc = (u - CX) / FX * d
    yc = (v - CY) / FY * d
    zc = d
    # 2) tilt by the 15 deg pitch -> robot axes, 3) shift by the camera mount
    forward = zc * math.cos(PITCH) - yc * math.sin(PITCH)
    down = zc * math.sin(PITCH) + yc * math.cos(PITCH)
    x = CAM_X + forward
    y = -xc
    z = CAM_Z - down
    return x, y, z


def height_picture(z, valid):
    """Colour every pixel by its HEIGHT above the floor: floor ~ dark, obstacles bright."""
    scaled = np.zeros(z.shape, np.uint8)
    zz = np.nan_to_num(z, nan=0.0)
    scaled[valid] = (255 * np.clip(zz[valid] / 0.30, 0, 1)).astype(np.uint8)   # 0..30 cm
    vis = cv2.applyColorMap(scaled, cv2.COLORMAP_INFERNO)
    vis[~valid] = (80, 80, 80)                         # invalid pixels: grey
    return vis


def top_view(x, y, z, valid, size=400, scale=100):
    """Top-down plot of all valid points: robot at bottom centre, 1 m = 100 px, grid 0.5 m.
    Colour = height (dark floor, bright obstacles)."""
    img = np.full((size, size, 3), 255, np.uint8)
    for k in range(0, 9):
        cv2.line(img, (0, size - int(k * 0.5 * scale)), (size, size - int(k * 0.5 * scale)), (230, 230, 230), 1)
    for k in range(-4, 5):
        cv2.line(img, (size // 2 - int(k * 0.5 * scale), 0), (size // 2 - int(k * 0.5 * scale), size), (230, 230, 230), 1)
    px = (size / 2 - y[valid] * scale).astype(int)
    py = (size - x[valid] * scale).astype(int)
    hz = np.clip(z[valid] / 0.30, 0, 1)
    keep = (px >= 0) & (px < size) & (py >= 0) & (py < size)
    order = np.argsort(hz[keep])                        # draw tall points last (on top)
    cols = cv2.applyColorMap((255 * hz[keep][order]).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_INFERNO)
    img[py[keep][order], px[keep][order]] = cols.reshape(-1, 3)
    cv2.circle(img, (size // 2, size), 6, (0, 0, 0), -1)   # robot
    return img


if __name__ == '__main__':
    os.makedirs('s12_out', exist_ok=True)
    for path in sorted(glob.glob('depth_*.npy')):
        name = os.path.basename(path)[len('depth_'):-len('.npy')]
        depth = np.load(path).astype(np.float32)
        valid = stage1_valid(depth)
        x, y, z = stage2_points(depth, valid)

        floor = valid & (np.abs(z) < 0.03)
        above = valid & (z >= 0.03)
        print(f'{name:18s} valid {valid.mean() * 100:4.1f}%  '
              f'floor z mean {np.nanmean(z[floor]) * 100:+5.2f} cm  '
              f'points above floor {above.sum():6d}  '
              f'nearest above-floor x {np.nanmin(x[above]) if above.any() else float("nan"):.2f} m  '
              f'max height {np.nanmax(z[above]) if above.any() else float("nan"):.2f} m')

        cv2.imwrite(f's12_out/valid_{name}.png', (valid * 255).astype(np.uint8))
        cv2.imwrite(f's12_out/height_{name}.png', height_picture(z, valid))
        cv2.imwrite(f's12_out/top_{name}.png', top_view(x, y, z, valid))