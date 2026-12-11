import glob, os
import cv2
import numpy as np

# ---- settings (tune these) ----
TOP_F, BOT_F = 0.45, 0.85   # crop band, same as Stage 1
ROW_STEP = 8                # look at every 8th row
MIN_RUN, MAX_RUN = 3, 45    # a tape crossing a row is 3..45 px wide
LINK_DU = 25                # max sideways jump (px) between neighbouring sampled rows
MIN_POINTS = 10            # a real tape crosses at least 10 sampled rows after testing with 5 

COLORS = [(0, 200, 0), (255, 0, 0), (0, 165, 255), (255, 0, 255), (0, 255, 255)]


def stage1(img):
    """Stage 1: grayscale -> crop -> threshold -> close. Returns mask and crop rows."""
    h = img.shape[0]
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    top, bottom = int(TOP_F * h), int(BOT_F * h)
    _, mask = cv2.threshold(gray[top:bottom, :], 100, 255, cv2.THRESH_BINARY_INV)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel), top, bottom


def find_runs(row):
    """Return (start, end) column pairs of every continuous white piece in one row."""
    on = (row > 0).astype(np.int8)                    # 1 = white, 0 = black
    edges = np.diff(np.concatenate(([0], on, [0])))   # +1 where white starts, -1 after it ends
    starts = np.where(edges == 1)[0]
    ends = np.where(edges == -1)[0] - 1
    return list(zip(starts, ends))


os.makedirs('s2_out', exist_ok=True)
for path in sorted(glob.glob('pose_*.png')):
    img = cv2.imread(path)
    h, w = img.shape[:2]
    mask, top, bottom = stage1(img)
    debug = img.copy()
    cv2.rectangle(debug, (0, top), (w - 1, bottom - 1), (180, 180, 180), 1)   # show the crop

    # ---- 2.1 + 2.2: scan rows bottom -> top, keep only tape-width runs ----
    rows = []
    for v_roi in range(mask.shape[0] - 1, -1, -ROW_STEP):
        v = top + v_roi                                # row number in the FULL image
        centers = []
        for s, e in find_runs(mask[v_roi]):
            width = e - s + 1
            if MIN_RUN <= width <= MAX_RUN:
                centers.append((s + e) / 2)            # keep: centre of the tape in this row
            else:
                cv2.line(debug, (int(s), v), (int(e), v), (0, 0, 255), 2)   # rejected -> red
        rows.append((v, centers))

    # ---- 2.3: link points of neighbouring rows into tapes ----
    tapes = []                                         # each tape = list of (u, v), bottom first
    for v, centers in rows:
        used = set()
        for u in centers:
            best, best_d = None, LINK_DU
            for i, t in enumerate(tapes):
                last_u, last_v = t[-1]
                if i in used or last_v - v > 3 * ROW_STEP:   # already took a point this row / too old
                    continue
                d = abs(u - last_u)
                if d < best_d:
                    best, best_d = i, d
            if best is None:
                tapes.append([(u, v)])
                used.add(len(tapes) - 1)
            else:
                tapes[best].append((u, v))
                used.add(best)

    tapes = [t for t in tapes if len(t) >= MIN_POINTS]   # drop short leftovers
    tapes.sort(key=lambda t: t[0][0])                    # left-to-right by bottom point

    # ---- draw + report ----
    for i, t in enumerate(tapes):
        c = COLORS[i % len(COLORS)]
        for u, v in t:
            cv2.circle(debug, (int(u), int(v)), 3, c, -1)
        cv2.putText(debug, chr(65 + i), (int(t[0][0]), int(t[0][1]) - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, c, 2)
    out = os.path.join('s2_out', os.path.basename(path).replace('pose_', 's2_'))
    cv2.imwrite(out, debug)
    summary = ', '.join(f'{chr(65 + i)}: bottom u={t[0][0]:.0f} ({len(t)} pts)'
                        for i, t in enumerate(tapes))
    print(f'{os.path.basename(path)}: {len(tapes)} tapes -> {summary}')
