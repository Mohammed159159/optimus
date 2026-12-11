"""Teleport the robot to known poses and check /perception/lane_state against the true answer."""
import math, subprocess, time
import rclpy
from rclpy.node import Node
from optimus_interfaces.msg import LaneState

# (name, x, y, yaw_deg, expected_lateral_m, expected_heading_deg)
TESTS = [
    ('right_center',      0.5,  0.00,   0,  0.00,   0),
    ('right_drift_left',  1.5,  0.08,   0, +0.08,   0),
    ('right_drift_right', 1.5, -0.08,   0, -0.08,   0),
    ('right_yaw_left',    2.0,  0.00,  10,  0.00, +10),
    ('right_yaw_right',   2.0,  0.00, -10,  0.00, -10),
    ('obs1_near',         3.0,  0.00,   0,  0.00,   0),
    ('switch_left_mid',   3.0,  0.20,  20, -0.20, +20),
    ('left_center',       5.0,  0.40,   0,  0.00,   0),
    ('left_drift_right',  5.5,  0.32,   0, -0.08,   0),
    ('obs2_near',         7.0,  0.40,   0,  0.00,   0),
    ('switch_right_mid',  7.0,  0.20, -20, +0.20, -20),
    ('near_finish',       9.3,  0.00,   0,  0.00,   0),
]
TOL_LAT, TOL_HEAD = 0.02, 2.0          # pass if within 2 cm and 2 deg
WORLD, ROBOT, Z, SETTLE_S = 'task2_world', 'optimus', 0.01, 2.0


class Verify(Node):
    def __init__(self):
        super().__init__('verify_lane')
        self.last = None
        self.create_subscription(LaneState, '/perception/lane_state',
                                 lambda m: setattr(self, 'last', m), 10)

    def teleport(self, x, y, yaw_deg):
        yaw = math.radians(yaw_deg)
        req = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: {Z}}}, '
               f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        subprocess.run(['ign', 'service', '-s', f'/world/{WORLD}/set_pose',
                        '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
                        '--timeout', '2000', '--req', req], check=False, capture_output=True)

    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    node = Verify()
    passed = 0
    print(f"{'pose':20s} {'lat':>8s} {'exp':>7s} {'head':>7s} {'exp':>6s} {'conf':>5s}  result")
    for name, x, y, yaw, exp_lat, exp_head in TESTS:
        node.teleport(x, y, yaw)
        node.last = None
        node.wait(SETTLE_S)
        m = node.last
        if m is None:
            print(f'{name:20s} no /perception/lane_state received  FAIL')
            continue
        head = math.degrees(m.heading_error)
        ok = (abs(m.lateral_error - exp_lat) <= TOL_LAT and abs(head - exp_head) <= TOL_HEAD
              and m.confidence > 0.0)
        passed += ok
        print(f'{name:20s} {m.lateral_error:+8.3f} {exp_lat:+7.2f} {head:+7.1f} {exp_head:+6.0f} '
              f'{m.confidence:5.2f}  {"PASS" if ok else "FAIL"}')
    node.teleport(0.0, 0.0, 0)                      # put the robot back at the start
    print(f'\n{passed}/{len(TESTS)} poses passed')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()