"""Drive the Task-2 route for real and check /environment/state against the world file.

Same idea as verify_lane.py / verify_obstacles.py: the script knows the truth (Gazebo's
true pose + task2_world.sdf), the world model only sees camera + odometry.  At the end it
prints a PASS/FAIL table and saves wm_out/ (a CSV log and two pictures).

Run with the sim up (T1).  T2 is not needed: the driver releases the e-stop itself.
"""
import csv
import math
import os
import sys

import cv2
import numpy as np
import rclpy
from optimus_interfaces.msg import EnvironmentState
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger

from drive_route import RouteDriver, route_y

# ---- truth from task2_world.sdf (world frame = odom frame, robot starts at the origin) ----
BOX = dict(name='box', x_front=3.88, y=0.00, width=0.22, lane=1)
BAG = dict(name='bag', x_front=7.87, y=0.40, width=0.22, lane=2)
LANE_NAMES = {0: '?', 1: 'RIGHT', 2: 'LEFT', 3: 'BOTH'}


class Recorder(RouteDriver):
    def __init__(self):
        super().__init__('verify_world_model')
        self.rows = []                                # one row per EnvironmentState
        self.create_subscription(EnvironmentState, '/environment/state', self._env_cb, 10)
        self.reset_cli = self.create_client(Trigger, '/world_model/reset')

    def _env_cb(self, msg):
        if self.gt is None:
            return
        self.rows.append(dict(gt_x=self.gt[0], gt_y=self.gt[1], gt_yaw=self.gt[2], msg=msg))


def match(o, ref, tol=0.25):
    return abs(o.x_front - ref['x_front']) < tol and abs(o.y_center - ref['y']) < tol


def main():
    rclpy.init()
    node = Recorder()
    ex = SingleThreadedExecutor()
    ex.add_node(node)

    # wait for the world model and the true pose, then reset the run origin
    while rclpy.ok() and (node.gt is None or not node.reset_cli.service_is_ready()):
        ex.spin_once(timeout_sec=0.2)
    node.done = True                                   # hold still while resetting
    fut = node.reset_cli.call_async(Trigger.Request())
    while rclpy.ok() and not fut.done():
        ex.spin_once(timeout_sec=0.1)
    node.rows.clear()
    for _ in range(10):
        ex.spin_once(timeout_sec=0.1)
    x0 = node.gt[0]
    if abs(x0) > 0.3 or abs(node.gt[1]) > 0.1:
        print(f'robot is not at the start (x={x0:.2f}, y={node.gt[1]:.2f}); restart the sim')
        node.destroy_node()
        rclpy.shutdown()
        return
    print(f'world model reset at true x = {x0:.3f}; driving the route ...')
    node.done = False
    last = -1.0
    while rclpy.ok() and not node.done:
        ex.spin_once(timeout_sec=0.1)
        if node.gt[0] - last >= 1.0:
            last = node.gt[0]
            m = node.rows[-1]['msg'] if node.rows else None
            if m:
                print(f'  x={node.gt[0]:5.2f}  s={m.progress_s:5.2f}  '
                      f'R_blk={int(m.right_lane_blocked)} L_blk={int(m.left_lane_blocked)} '
                      f'tracks={len(m.tracked_obstacles)} lost={m.tape_lost_frames}')
            sys.stdout.flush()
    for _ in range(20):                                # let the last frames arrive
        ex.spin_once(timeout_sec=0.1)
    rows = node.rows
    node.destroy_node()
    rclpy.shutdown()
    evaluate(rows, x0)


def evaluate(rows, x0):
    os.makedirs('wm_out', exist_ok=True)
    checks = []

    def check(name, measured, expected, ok):
        checks.append((name, measured, expected, ok))

    # 1) progress_s follows the true distance travelled
    err = [abs(r['msg'].progress_s - (r['gt_x'] - x0)) for r in rows if r['gt_x'] > x0 + 0.05]
    check('progress_s vs true distance', f'max err {max(err) * 100:.1f} cm', '< 10 cm',
          max(err) < 0.10)
    # 2) vision-anchored track frame
    last = rows[-1]['msg']
    check('track_y_offset (end)', f'{last.track_y_offset * 100:+.1f} cm', '0 +- 3 cm',
          abs(last.track_y_offset) < 0.03)
    check('track_heading (end)', f'{math.degrees(last.track_heading):+.2f} deg', '0 +- 1 deg',
          abs(math.degrees(last.track_heading)) < 1.0)

    # 3) obstacles: final estimate of each, first confirmation, id stability
    for ref in (BOX, BAG):
        seen = [(r, o) for r in rows for o in r['msg'].tracked_obstacles
                if o.confirmed and match(o, ref)]
        if not seen:
            check(f"{ref['name']} confirmed", 'never', 'yes', False)
            continue
        r_first, _ = seen[0]
        r_last, o = seen[-1]
        ids = sorted({o2.id for _, o2 in seen})
        check(f"{ref['name']} x_front", f'{o.x_front:.3f}', f"{ref['x_front']:.2f} +- 5 cm",
              abs(o.x_front - ref['x_front']) < 0.05)
        check(f"{ref['name']} y_center", f'{o.y_center:+.3f}', f"{ref['y']:+.2f} +- 5 cm",
              abs(o.y_center - ref['y']) < 0.05)
        check(f"{ref['name']} width", f'{o.width:.3f}', f"{ref['width']:.2f} +- 3 cm",
              abs(o.width - ref['width']) < 0.03)
        check(f"{ref['name']} lane", LANE_NAMES[o.lane_id], LANE_NAMES[ref['lane']],
              o.lane_id == ref['lane'])
        d_conf = ref['x_front'] - r_first['gt_x']
        check(f"{ref['name']} confirmed early", f'{d_conf:.2f} m before it',
              '>= 2.2 m (switch trigger)', d_conf >= 2.2)
        check(f"{ref['name']} keeps one id", str(ids), 'one id', len(ids) == 1)

    # 4) memory: box kept while beside the robot, dropped once safely passed
    beside = [r for r in rows if 3.95 <= r['gt_x'] <= 4.15]
    kept = all(any(match(o, BOX) for o in r['msg'].tracked_obstacles) for r in beside)
    check('box remembered while beside robot', 'yes' if kept else 'no', 'yes',
          kept and bool(beside))
    after = [r for r in rows if r['gt_x'] > 4.18 + 0.60 + 0.15]
    gone = not any(match(o, BOX) for r in after for o in r['msg'].tracked_obstacles)
    check('box forgotten after passing', 'yes' if gone else 'no', 'yes', gone)

    # 5) no phantom obstacles inside the lanes
    phantoms = {(o.id, round(o.x_front, 1)) for r in rows for o in r['msg'].tracked_obstacles
                if o.confirmed and o.lane_id != 0 and not (match(o, BOX) or match(o, BAG))}
    check('no phantom in-lane obstacles', str(len(phantoms)), '0', not phantoms)

    # 6) lane-blocked flags along the route
    def flag_ok(key, x_lo, x_hi, want):
        rs = [r for r in rows if x_lo <= r['gt_x'] <= x_hi]
        return bool(rs) and all(getattr(r['msg'], key) == want for r in rs)
    check('right blocked, x 1.0..3.8', '', 'True', flag_ok('right_lane_blocked', 1.0, 3.8, True))
    check('right free,    x 4.4..10', '', 'False', flag_ok('right_lane_blocked', 4.4, 10.0, False))
    check('left free,     x 0.5..4.2', '', 'False', flag_ok('left_lane_blocked', 0.5, 4.2, False))
    check('left blocked,  x 4.6..7.8', '', 'True', flag_ok('left_lane_blocked', 4.6, 7.8, True))

    # 7) tape end
    early = max((r['msg'].tape_lost_frames for r in rows if r['gt_x'] < 9.0), default=0)
    check('tape_lost_frames before x 9.0', str(early), '0', early == 0)
    check('tape_lost_frames at the end', str(last.tape_lost_frames), '>= 5',
          last.tape_lost_frames >= 5)

    # ---- print ----
    print(f"\n{'check':36s} {'measured':>22s} {'expected':>26s}  result")
    for name, meas, exp, ok in checks:
        print(f'{name:36s} {meas:>22s} {exp:>26s}  {"PASS" if ok else "FAIL"}')
    n_ok = sum(c[3] for c in checks)
    print(f'\n{n_ok}/{len(checks)} checks passed')

    save_csv(rows)
    draw_map(rows)
    draw_timeline(rows)
    print('saved wm_out/world_model_log.csv, wm_out/map.png, wm_out/timeline.png')


def save_csv(rows):
    with open('wm_out/world_model_log.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['gt_x', 'gt_y', 'progress_s', 'track_y_offset', 'track_heading_deg',
                    'lane_conf', 'tape_lost', 'right_blocked', 'left_blocked', 'obstacles'])
        for r in rows:
            m = r['msg']
            obs = ' | '.join(f'#{o.id} s={o.x_front:.2f} d={o.y_center:+.2f} w={o.width:.2f} '
                             f'{LANE_NAMES[o.lane_id]} {"C" if o.confirmed else o.confidence}'
                             for o in m.tracked_obstacles)
            w.writerow([f"{r['gt_x']:.3f}", f"{r['gt_y']:.3f}", f'{m.progress_s:.3f}',
                        f'{m.track_y_offset:.4f}', f'{math.degrees(m.track_heading):.3f}',
                        f'{m.lane_confidence:.2f}', m.tape_lost_frames,
                        int(m.right_lane_blocked), int(m.left_lane_blocked), obs])


def draw_map(rows, scale=120, margin=40):
    """Top view of the whole track: truth (grey), robot path (blue), tracked boxes (red)."""
    W = int(10.6 * scale) + 2 * margin
    H = int(1.4 * scale) + 2 * margin
    img = np.full((H, W, 3), 255, np.uint8)

    def P(x, y):                                     # world -> pixel (x right, y up)
        return int(margin + x * scale), int(H - margin - (y + 0.45) * scale)
    for ty in (-0.20, 0.20, 0.60):
        cv2.line(img, P(0, ty), P(10, ty), (40, 40, 40), 2)
    for ref, size in ((BOX, 0.24), (BAG, 0.26)):
        cv2.rectangle(img, P(ref['x_front'], ref['y'] + 0.11),
                      P(ref['x_front'] + size, ref['y'] - 0.11), (170, 170, 170), -1)
    xs = np.linspace(0, 10.4, 200)
    for a, b in zip(xs, xs[1:]):
        cv2.line(img, P(a, route_y(a)), P(b, route_y(b)), (230, 200, 160), 1)
    for r in rows[::5]:
        cv2.circle(img, P(r['gt_x'], r['gt_y']), 1, (200, 80, 0), -1)
    final = {}
    for r in rows:
        for o in r['msg'].tracked_obstacles:
            if o.confirmed:
                final[o.id] = o
    for o in final.values():
        cv2.rectangle(img, P(o.x_front, o.y_center + o.width / 2),
                      P(o.x_front + o.length, o.y_center - o.width / 2), (0, 0, 220), 2)
        cv2.putText(img, f'#{o.id} {LANE_NAMES[o.lane_id]}', P(o.x_front, o.y_center + 0.2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 220), 1)
    for k in range(11):
        cv2.putText(img, f'{k}', P(k, -0.42), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    cv2.putText(img, 'grey = true box/bag, red = world model (last confirmed estimate), '
                'blue = robot path', (margin, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    cv2.imwrite('wm_out/map.png', img)


def draw_timeline(rows, w=1200, h=420):
    """Signals vs true x: progress error, flags, tape lost, number of tracks."""
    img = np.full((h, w, 3), 255, np.uint8)
    m0, x_max = 60, 10.6

    def X(x):
        return int(m0 + x / x_max * (w - m0 - 20))
    lanes = [('right_lane_blocked', 'R blocked', (0, 0, 200)),
             ('left_lane_blocked', 'L blocked', (200, 0, 0))]
    for i, (key, label, col) in enumerate(lanes):
        y0 = 40 + i * 60
        cv2.putText(img, label, (2, y0 + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)
        for r in rows:
            if getattr(r['msg'], key):
                cv2.line(img, (X(r['gt_x']), y0 - 15), (X(r['gt_x']), y0 + 15), col, 1)
    y0 = 200
    cv2.putText(img, 'progress err', (2, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 0, 0), 1)
    cv2.line(img, (m0, y0), (w - 20, y0), (200, 200, 200), 1)
    x0 = rows[0]['gt_x']
    for r in rows:
        e = r['msg'].progress_s - (r['gt_x'] - x0)
        cv2.circle(img, (X(r['gt_x']), int(y0 - e * 400)), 1, (0, 120, 0), -1)  # 10 cm = 40 px
    y0 = 300
    cv2.putText(img, 'tracks', (2, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    for r in rows:
        n = len(r['msg'].tracked_obstacles)
        cv2.circle(img, (X(r['gt_x']), y0 + 30 - 15 * n), 1, (120, 0, 120), -1)
    y0 = 380
    cv2.putText(img, 'tape lost', (2, y0), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
    for r in rows:
        if r['msg'].tape_lost_frames > 0:
            cv2.line(img, (X(r['gt_x']), y0 - 10), (X(r['gt_x']), y0 + 10), (0, 0, 0), 1)
    for k in range(11):
        cv2.line(img, (X(k), 10), (X(k), h - 20), (235, 235, 235), 1)
        cv2.putText(img, f'x={k}', (X(k) - 10, h - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                    (0, 0, 0), 1)
    cv2.imwrite('wm_out/timeline.png', img)


if __name__ == '__main__':
    main()
