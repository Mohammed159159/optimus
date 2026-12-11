import glob, math, os
import cv2
import numpy as np

# ---------------- camera model ----------------
W, H = 640, 480
HFOV = 1.2217
FX = FY = (W / 2) / math.tan(HFOV / 2)
CX, CY = W / 2, H / 2
CAM_X, CAM_Z, PITCH = 0.13, 0.18, math.radians(15.0)

# ---------------- Stage 1-2 settings ----------------
TOP_F, BOT_F = 0.45, 0.85
ROW_STEP, MIN_RUN, MAX_RUN, LINK_DU, MIN_POINTS = 8, 3, 45, 25, 10

# ---------------- Stage 4 settings ----------------
LANE_WIDTH = 0.40        # nominal lane width [m]
WIDTH_TOL = 0.05         # accept 0.35 .. 0.45 m between the two boundary tapes
LOOKAHEAD = 0.60         # where tape_offsets_y are reported [m]


# ======================= Stage 1 + 2 =======================
def find_tapes(img):
    """Stage 1 + 2: returns tapes = list of [(u, v), ...] in full-image pixels."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    top, bottom = int(TOP_F * H), int(BOT_F * H)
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
            if not (MIN_RUN <= e - s + 1 <= MAX_RUN) or s == 0 or e == mask.shape[1] - 1:
                continue                                   # too wide/narrow, or cut by image edge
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


# ======================= Stage 3 =======================
def pixel_to_ground(u, v):
    xn, yn = (u - CX) / FX, (v - CY) / FY
    forward = math.cos(PITCH) - yn * math.sin(PITCH)
    down = math.sin(PITCH) + yn * math.cos(PITCH)
    if down <= 1e-6:
        return None
    t = CAM_Z / down
    return CAM_X + t * forward, -t * xn


def fit_line(tape_px):
    """Pixels -> floor points -> straight line y = slope * x + intercept."""
    pts = [p for p in (pixel_to_ground(u, v) for u, v in tape_px) if p is not None]
    xs, ys = np.array([p[0] for p in pts]), np.array([p[1] for p in pts])
    slope, intercept = np.polyfit(xs, ys, 1)
    return slope, intercept


# ======================= Stage 4 =======================
def lane_from_lines(lines):
    """lines = list of (slope, intercept). Returns a dict with the LaneState fields."""
    out = dict(lateral_error=0.0, heading_error=0.0, lane_width=LANE_WIDTH, confidence=0.0,
               left_detected=False, right_detected=False, tape_offsets_y=[],
               left_line=None, right_line=None)
    if not lines:
        return out

    # 4.5a  every tape's sideways position at the look-ahead distance, sorted right -> left
    out['tape_offsets_y'] = sorted(s * LOOKAHEAD + b for s, b in lines)

    # 4.2  nearest tape on each side of the robot, judged at the look-ahead distance
    #      (that is where the camera actually sees the tapes: ~0.4..0.9 m ahead)
    def y_ahead(l):
        return l[0] * LOOKAHEAD + l[1]
    lefts = [l for l in lines if y_ahead(l) > 0]      # tape is on my left
    rights = [l for l in lines if y_ahead(l) <= 0]    # tape is on my right
    left = min(lefts, key=y_ahead) if lefts else None
    right = max(rights, key=y_ahead) if rights else None
    out['left_detected'], out['right_detected'] = left is not None, right is not None

    if left and right:
        width = (y_ahead(left) - y_ahead(right)) * math.cos(math.atan(left[0]))   # perpendicular gap
        out['lane_width'] = width
        out['confidence'] = 1.0 if abs(width - LANE_WIDTH) <= WIDTH_TOL else 0.3
    elif left:                                   # only one side seen: assume the other is 40 cm away
        right = (left[0], left[1] - LANE_WIDTH / math.cos(math.atan(left[0])))
        out['confidence'] = 0.5
    else:
        left = (right[0], right[1] + LANE_WIDTH / math.cos(math.atan(right[0])))
        out['confidence'] = 0.5
    out['left_line'], out['right_line'] = left, right

    # 4.4  heading error: average tape direction. +ve = robot nose LEFT of lane direction
    lane_angle = (math.atan(left[0]) + math.atan(right[0])) / 2
    out['heading_error'] = -lane_angle

    # 4.3  lateral error: robot offset from lane centre, beside the robot (x = 0). +ve = robot LEFT of centre
    #      cos(lane_angle) turns the sideways gap into the perpendicular distance when the lane is tilted
    centre_y = (left[1] + right[1]) / 2
    out['lateral_error'] = -centre_y * math.cos(lane_angle)
    return out


def ground_to_pixel(x, y):
    """Inverse of Stage 3 (for drawing): floor point -> pixel."""
    f, l, d = x - CAM_X, y, CAM_Z                 # relative to camera: forward, left, down
    zc = f * math.cos(PITCH) + d * math.sin(PITCH)
    yc = -f * math.sin(PITCH) + d * math.cos(PITCH)
    return int(CX + FX * (-l) / zc), int(CY + FY * yc / zc)


def draw(img, tapes_px, lane):
    dbg = img.copy()
    for t in tapes_px:
        for u, v in t:
            cv2.circle(dbg, (int(u), int(v)), 3, (0, 200, 0), -1)
    if lane['left_line']:
        xs = np.linspace(0.40, 1.20, 20)
        for (s, b), col in ((lane['left_line'], (255, 0, 0)), (lane['right_line'], (255, 0, 0))):
            pts = [ground_to_pixel(x, s * x + b) for x in xs]
            cv2.polylines(dbg, [np.array(pts)], False, col, 2)
        (sl, bl), (sr, br) = lane['left_line'], lane['right_line']
        centre = [ground_to_pixel(x, ((sl + sr) / 2) * x + (bl + br) / 2) for x in xs]
        cv2.polylines(dbg, [np.array(centre)], False, (0, 0, 255), 2)        # lane centre: red
    txt = (f"lat={lane['lateral_error']:+.3f} m  head={math.degrees(lane['heading_error']):+.1f} deg"
           f"  conf={lane['confidence']:.2f}")
    cv2.putText(dbg, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
    return dbg


if __name__ == '__main__':
    os.makedirs('s4_out', exist_ok=True)
    for path in sorted(glob.glob('pose_*.png')):
        img = cv2.imread(path)
        tapes_px = find_tapes(img)
        lines = [fit_line(t) for t in tapes_px]
        lane = lane_from_lines(lines)
        cv2.imwrite(os.path.join('s4_out', os.path.basename(path).replace('pose_', 's4_')),
                    draw(img, tapes_px, lane))
        offs = ', '.join(f'{y:+.2f}' for y in lane['tape_offsets_y'])
        print(f"{os.path.basename(path):28s} lat={lane['lateral_error']:+.3f} m  "
              f"head={math.degrees(lane['heading_error']):+5.1f} deg  "
              f"width={lane['lane_width']:.2f}  conf={lane['confidence']:.1f}  "
              f"L={int(lane['left_detected'])} R={int(lane['right_detected'])}  tapes=[{offs}]")
