import glob, os
import cv2
import numpy as np

from stage12_depth import stage1_valid, stage2_points
from stage3_depth import stage3_obstacle_mask, X_MIN, X_MAX, Y_HALF

# ---------------- Stage 4 settings ----------------
GRID = 0.02              # top-down grid square size [m]
MIN_PTS_PER_CELL = 3     # a square is "occupied" if at least this many points fall in it
MIN_CELLS = 4            # an object must cover at least this many squares (else: noise)
CONF_CELLS = 10          # an object covering this many squares (or more) gets confidence 1.0
DEFAULT_LENGTH = 0.30    # assumed front-to-back length when the back is hidden [m]
P_LO, P_HI = 1, 99       # percentiles used for the box edges


def stage4_cluster(x, y, z, mask):
    """Stage 4: group obstacle points into objects and measure each one.
    Returns (list of obstacle dicts, H x W array of object labels for drawing; 0 = none)."""
    pix_labels = np.zeros(mask.shape, np.int32)
    if not mask.any():
        return [], pix_labels

    xs, ys, zs = x[mask], y[mask], z[mask]
    mask_pixels = np.flatnonzero(mask)                   # image position of every obstacle point

    # 4.1  drop every point into a top-down grid square, count points per square
    nx = int(np.ceil((X_MAX - X_MIN) / GRID))
    ny = int(np.ceil(2 * Y_HALF / GRID))
    ix = np.clip(((xs - X_MIN) / GRID).astype(int), 0, nx - 1)
    iy = np.clip(((ys + Y_HALF) / GRID).astype(int), 0, ny - 1)
    counts = np.zeros((nx, ny), np.int32)
    np.add.at(counts, (ix, iy), 1)
    occupied = (counts >= MIN_PTS_PER_CELL).astype(np.uint8)

    # 4.2  grow by one square, then number the groups of touching squares
    grown = cv2.dilate(occupied, np.ones((3, 3), np.uint8))
    n_labels, cell_labels = cv2.connectedComponents(grown, connectivity=8)
    point_labels = cell_labels[ix, iy]                   # object number of every point

    obstacles = []
    for lab in range(1, n_labels):                       # label 0 = empty floor
        n_cells = int(np.sum(occupied[cell_labels == lab]))
        sel = point_labels == lab
        if n_cells < MIN_CELLS or not sel.any():         # 4.4 too small -> noise
            continue
        ox, oy, oz = xs[sel], ys[sel], zs[sel]

        # 4.3  measure: percentiles make the box robust to a few bad points
        x_front = float(np.percentile(ox, P_LO))
        x_back = float(np.percentile(ox, P_HI))
        y_right = float(np.percentile(oy, P_LO))
        y_left = float(np.percentile(oy, P_HI))
        obstacles.append(dict(
            x_front=x_front,
            y_center=(y_left + y_right) / 2.0,
            width=y_left - y_right,
            height=float(np.percentile(oz, P_HI)),
            length=max(DEFAULT_LENGTH, x_back - x_front),
            min_distance=float(np.percentile(np.hypot(ox, oy), P_LO)),
            confidence=min(1.0, n_cells / CONF_CELLS),
            n_points=int(sel.sum()),
            sel=sel,
        ))

    obstacles.sort(key=lambda o: o['x_front'])           # nearest first = #1
    for i, o in enumerate(obstacles):
        pix_labels.flat[mask_pixels[o.pop('sel')]] = i + 1   # which image pixels belong to #i+1
    return obstacles, pix_labels


# ---------------- debug pictures ----------------
COLORS = [(0, 0, 255), (255, 0, 0), (0, 180, 0), (0, 165, 255), (255, 0, 255)]


def draw_camera(rgb, obstacles, pix_labels):
    out = (rgb * 0.6).astype(np.uint8)
    for i in range(1, pix_labels.max() + 1):
        pts = np.column_stack(np.nonzero(pix_labels == i))[:, ::-1]   # (u, v)
        if len(pts) == 0:
            continue
        c = COLORS[(i - 1) % len(COLORS)]
        out[pix_labels == i] = (0.5 * out[pix_labels == i] + 0.5 * np.array(c)).astype(np.uint8)
        u, v, w, h = cv2.boundingRect(pts.astype(np.int32))
        cv2.rectangle(out, (u, v), (u + w, v + h), c, 2)
    for i, o in enumerate(obstacles):
        c = COLORS[i % len(COLORS)]
        txt = f"#{i + 1} x={o['x_front']:.2f} y={o['y_center']:+.2f} w={o['width']:.2f} h={o['height']:.2f}"
        cv2.putText(out, txt, (10, 25 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, c, 2)
    if not obstacles:
        cv2.putText(out, 'no obstacles', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
    return out


def draw_top(obstacles, size=400, scale=100):
    """Top view: robot at bottom centre, grid 0.5 m, each obstacle as its bounding box in metres.
    Solid edge = measured front face; the rest of the box uses the assumed length."""
    img = np.full((size, size, 3), 255, np.uint8)
    for k in range(0, 9):
        r = size - int(k * 0.5 * scale)
        cv2.line(img, (0, r), (size, r), (230, 230, 230), 1)
    for k in range(-4, 5):
        c = size // 2 - int(k * 0.5 * scale)
        cv2.line(img, (c, 0), (c, size), (230, 230, 230), 1)

    def P(xm, ym):
        return int(size / 2 - ym * scale), int(size - xm * scale)
    for i, o in enumerate(obstacles):
        c = COLORS[i % len(COLORS)]
        yl, yr = o['y_center'] + o['width'] / 2, o['y_center'] - o['width'] / 2
        cv2.rectangle(img, P(o['x_front'] + o['length'], yl), P(o['x_front'], yr), c, 1)
        cv2.line(img, P(o['x_front'], yl), P(o['x_front'], yr), c, 3)          # front face
        cv2.putText(img, f'#{i + 1}', P(o['x_front'] + o['length'] + 0.05, yl),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1)
    cv2.circle(img, (size // 2, size), 6, (0, 0, 0), -1)
    return img


if __name__ == '__main__':
    os.makedirs('s4_out', exist_ok=True)
    for path in sorted(glob.glob('depth_*.npy')):
        name = os.path.basename(path)[len('depth_'):-len('.npy')]
        depth = np.load(path).astype(np.float32)
        valid = stage1_valid(depth)
        x, y, z = stage2_points(depth, valid)
        mask = stage3_obstacle_mask(x, y, z, valid)
        obstacles, pix_labels = stage4_cluster(x, y, z, mask)

        print(f'{name:18s} {len(obstacles)} obstacle(s)')
        for i, o in enumerate(obstacles):
            print(f"   #{i + 1}  x_front={o['x_front']:.2f}  y_center={o['y_center']:+.2f}  "
                  f"width={o['width']:.2f}  height={o['height']:.2f}  length={o['length']:.2f}  "
                  f"min_dist={o['min_distance']:.2f}  conf={o['confidence']:.2f}")

        rgb_path = f'rgb_{name}.png'
        rgb = cv2.imread(rgb_path) if os.path.exists(rgb_path) else np.zeros((*depth.shape, 3), np.uint8)
        cv2.imwrite(f's4_out/camera_{name}.png', draw_camera(rgb, obstacles, pix_labels))
        cv2.imwrite(f's4_out/top_{name}.png', draw_top(obstacles))