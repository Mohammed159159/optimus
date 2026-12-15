import glob, os
import cv2

os.makedirs('s1_out', exist_ok=True)

for path in sorted(glob.glob('pose_*.png')):
    img = cv2.imread(path)                              # 1) read
    h, w = img.shape[:2]

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)        # 2) grayscale

    top, bottom = int(0.45 * h), int(0.85 * h)          # 3) ROI (floor band only)
    roi = gray[top:bottom, :]

    _, mask = cv2.threshold(roi, 100, 255, cv2.THRESH_BINARY_INV)   # 4) dark -> white

    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))      # 5) close gaps
    closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    # stack ROI | raw mask | closed mask vertically so you can compare them in one picture
    compare = cv2.vconcat([roi, mask, closed])
    name = os.path.basename(path).replace('pose_', 's1_')
    cv2.imwrite(os.path.join('s1_out', name), compare)
    print(f'{path}: size {w}x{h}, tape pixels after closing = {cv2.countNonZero(closed)}')
