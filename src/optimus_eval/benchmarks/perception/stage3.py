import glob, math, os
import cv2
import numpy as np

# ---------------- camera model (from optimus.urdf.xacro + optimus_gazebo.xacro) ----------------
W, H = 640, 480
HFOV = 1.2217                       # rad (70 deg)
FX = FY = (W / 2) / math.tan(HFOV / 2)   # ~457 px: "zoom" in pixels
CX, CY = W / 2, H / 2               # image centre (320, 240)
CAM_X = 0.13                        # camera is 0.13 m in front of base_footprint
CAM_Z = 0.18                        # camera is 0.18 m above the floor
PITCH = math.radians(15.0)          # tilted 15 deg down

# ---------------- Stage 1 + 2 settings (same as before) ----------------
TOP_F, BOT_F = 0.45, 0.85
ROW_STEP, MIN_RUN, MAX_RUN, LINK_DU, MIN_POINTS = 8, 3, 45, 25, 10
LOOKAHEAD = 0.60                    # report each tape's sideways position this far ahead [m]
COLORS = [(0, 200, 0), (255, 0, 0), (0, 165, 255), (255, 0, 255)]


def find_tapes(img):
    """Stage 1 + Stage 2 packed into one function. Returns list of tapes, each [(u, v), ...]."""
    h = img.shape[0]
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    top, bottom = int(TOP_F * h), int(BOT_F * h)
    _, mask = cv2.threshold(gray[top:bottom, :], 100, 255, cv2.THRESH_BINARY_INV)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                            cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)))
    tapes = []
    for v_roi in range(mask.shape[0] - 1, -1, -ROW_STEP):
        v = top + v_roi
        on = (mask[v_roi] > 0).astype(np.int8)
        edges = np.diff(np.concatenate(([0], on, [0])))
        starts, ends = np.where(edges == 1)[0], np.where(edges == -1)[0] - 1
        used = set()
        for s, e in zip(starts, ends):
            if not (MIN_RUN <= e - s + 1 <= MAX_RUN):
                continue
            u = (s + e) / 2
            best, best_d = None, LINK_DU
            for i, t in enumerate(tapes):
                lu, lv = t[-1]
                if i in used or lv - v > 3 * ROW_STEP:
                    continue
                if abs(u - lu) < best_d:
                    best, best_d = i, abs(u - lu)
            if best is None:
                tapes.append([(u, v)]); used.add(len(tapes) - 1)
            else:
                tapes[best].append((u, v)); used.add(best)
    return [t for t in tapes if len(t) >= MIN_POINTS]


def pixel_to_ground(u, v):
    """Stage 3: follow the ray through pixel (u, v) down to the floor.
    Returns (x forward, y left) in metres in base_footprint, or None if the ray never hits the floor."""
    # 1) pixel -> direction in the camera (x right, y down, z straight out of the lens)
    xn = (u - CX) / FX
    yn = (v - CY) / FY
    # 2) tilt by the 15 deg pitch -> direction in robot terms
    forward = math.cos(PITCH) - yn * math.sin(PITCH)
    down = math.sin(PITCH) + yn * math.cos(PITCH)
    left = -xn
    if down <= 1e-6:            # ray points at or above the horizon -> never reaches the floor
        return None
    # 3) stretch the ray until it has dropped CAM_Z metres -> that's where it hits the floor
    t = CAM_Z / down
    # 4) shift from the camera to base_footprint
    return CAM_X + t * forward, t * left


def bird_eye(ground_tapes, size=400, scale=200):
    """Top-down picture: robot at bottom-centre, forward = up, 1 m = 200 px, grid every 0.2 m."""
    img = np.full((size, size, 3), 255, np.uint8)
    def px(x, y):
        return int(size / 2 - y * scale), int(size - x * scale)
    for k in range(-5, 6):
        cv2.line(img, px(0, k * 0.2), px(2, k * 0.2), (230, 230, 230), 1)
        cv2.line(img, px(k * 0.2 + 1, -1), px(k * 0.2 + 1, 1), (230, 230, 230), 1)
    cv2.circle(img, px(0, 0), 6, (0, 0, 0), -1)                  # base_footprint
    for i, pts in enumerate(ground_tapes):
        for x, y in pts:
            cv2.circle(img, px(x, y), 3, COLORS[i % len(COLORS)], -1)
    return img


os.makedirs('s3_out', exist_ok=True)
for path in sorted(glob.glob('pose_*.png')):
    img = cv2.imread(path)
    tapes_px = find_tapes(img)
    tapes_px.sort(key=lambda t: t[0][0])

    ground_tapes, report = [], []
    for i, t in enumerate(tapes_px):
        pts = [p for p in (pixel_to_ground(u, v) for u, v in t) if p is not None]
        ground_tapes.append(pts)
        xs = np.array([p[0] for p in pts]); ys = np.array([p[1] for p in pts])
        slope, intercept = np.polyfit(xs, ys, 1)       # straight line  y = slope * x + intercept
        y_at = slope * LOOKAHEAD + intercept
        angle = math.degrees(math.atan(slope))
        report.append(f'{chr(65 + i)}: y={y_at:+.3f} m @x={LOOKAHEAD} m, angle={angle:+.1f} deg')

    cv2.imwrite(os.path.join('s3_out', os.path.basename(path).replace('pose_', 's3_')),
                bird_eye(ground_tapes))
    print(f'{os.path.basename(path)}: ' + ' | '.join(report))
