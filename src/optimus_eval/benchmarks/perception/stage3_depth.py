import glob, os
import cv2
import numpy as np

from stage12_depth import stage1_valid, stage2_points   # Stages 1 + 2 from the previous script

# ---------------- Stage 3 settings ----------------
Z_MIN, Z_MAX = 0.03, 0.60      # keep points 3 cm .. 60 cm above the floor
X_MIN, X_MAX = 0.20, 4.00      # keep points 0.2 .. 4 m ahead of base_footprint
Y_HALF = 0.65                  # keep points within +-0.65 m sideways (both lanes, either lane)


def stage3_obstacle_mask(x, y, z, valid):
    """Stage 3: True for pixels that belong to something standing up inside the track corridor."""
    with np.errstate(invalid='ignore'):            # NaN comparisons are simply False
        height_ok = (z > Z_MIN) & (z < Z_MAX)
        ahead_ok = (x > X_MIN) & (x < X_MAX)
        side_ok = np.abs(y) < Y_HALF
    return valid & height_ok & ahead_ok & side_ok


def overlay(rgb, mask, x, max_m=4.0):
    """Camera image, with ONLY the obstacle pixels coloured by distance (red near, blue far)."""
    out = (rgb * 0.6).astype(np.uint8)              # dim the background a little
    if mask.any():
        dist = np.clip(x[mask] / max_m, 0, 1)
        cols = cv2.applyColorMap((255 * (1 - dist)).astype(np.uint8).reshape(-1, 1),
                                 cv2.COLORMAP_JET).reshape(-1, 3)
        out[mask] = cols
    return out


def top_view_obstacles(x, y, mask, size=400, scale=100):
    """Top-down: only obstacle points (red), corridor limits (blue), robot (black). Grid 0.5 m."""
    img = np.full((size, size, 3), 255, np.uint8)
    for k in range(0, 9):
        r = size - int(k * 0.5 * scale)
        cv2.line(img, (0, r), (size, r), (230, 230, 230), 1)
    for k in range(-4, 5):
        c = size // 2 - int(k * 0.5 * scale)
        cv2.line(img, (c, 0), (c, size), (230, 230, 230), 1)
    for side in (-Y_HALF, Y_HALF):                  # corridor edges
        c = int(size / 2 - side * scale)
        cv2.line(img, (c, 0), (c, size), (255, 0, 0), 1)
    px = (size / 2 - y[mask] * scale).astype(int)
    py = (size - x[mask] * scale).astype(int)
    keep = (px >= 0) & (px < size) & (py >= 0) & (py < size)
    img[py[keep], px[keep]] = (0, 0, 255)
    cv2.circle(img, (size // 2, size), 6, (0, 0, 0), -1)
    return img


if __name__ == '__main__':
    os.makedirs('s3_out', exist_ok=True)
    for path in sorted(glob.glob('depth_*.npy')):
        name = os.path.basename(path)[len('depth_'):-len('.npy')]
        depth = np.load(path).astype(np.float32)
        valid = stage1_valid(depth)
        x, y, z = stage2_points(depth, valid)
        mask = stage3_obstacle_mask(x, y, z, valid)

        if mask.any():
            print(f'{name:18s} obstacle pixels {mask.sum():6d}  '
                  f'x {np.min(x[mask]):.2f}..{np.max(x[mask]):.2f} m  '
                  f'y {np.min(y[mask]):+.2f}..{np.max(y[mask]):+.2f} m  '
                  f'z max {np.max(z[mask]):.2f} m')
        else:
            print(f'{name:18s} no obstacle pixels')

        cv2.imwrite(f's3_out/mask_{name}.png', (mask * 255).astype(np.uint8))
        rgb_path = f'rgb_{name}.png'
        rgb = cv2.imread(rgb_path) if os.path.exists(rgb_path) else np.zeros((*depth.shape, 3), np.uint8)
        cv2.imwrite(f's3_out/overlay_{name}.png', overlay(rgb, mask, x))
        cv2.imwrite(f's3_out/top_{name}.png', top_view_obstacles(x, y, mask))