"""Teleport the robot to known poses and check /perception/obstacles against the world file."""
import math, subprocess, time
import rclpy
from rclpy.node import Node
from optimus_interfaces.msg import ObstacleArray

# (name, robot x, y, yaw_deg, expected x_front, y_center, width)  -> nearest obstacle (#1)
# expected values come from task2_world.sdf (box face x=3.88, bag face x=7.87, post at 10/-0.35)
TESTS = [
    ('right_center',     0.5,  0.00,  0, 3.38,  0.00, 0.22),
    ('obs1_far',         2.0,  0.00,  0, 1.88,  0.00, 0.22),
    ('obs1_near',        3.0,  0.00,  0, 0.88,  0.00, 0.22),
    ('obs1_very_near',   3.4,  0.00,  0, 0.48,  0.00, 0.22),
    ('obs1_offset',      3.0, -0.08,  0, 0.88, +0.08, 0.22),
    ('obs1_yaw_left',    3.0,  0.00, 10, 0.85, -0.15, 0.22),
    ('beside_obs1',      4.0,  0.40,  0, 3.87,  0.00, 0.22),
    ('left_center',      5.0,  0.40,  0, 2.87,  0.00, 0.22),
    ('obs2_near',        7.0,  0.40,  0, 0.87,  0.00, 0.22),
    ('right_after_obs2', 8.5,  0.00,  0, 1.48, -0.35, 0.05),
    ('near_finish',      9.3,  0.00,  0, 0.68, -0.35, 0.05),
]
TRUNCATED = ('switch_left_mid', 3.0, 0.20, 20)    # box partly outside the view -> conf <= 0.5
TOL = 0.03                                         # metres
WORLD, ROBOT, Z, SETTLE_S = 'task2_world', 'optimus', 0.01, 2.0


class Verify(Node):
    def __init__(self):
        super().__init__('verify_obstacles')
        self.last = None
        self.create_subscription(ObstacleArray, '/perception/obstacles',
                                 lambda m: setattr(self, 'last', m), 10)

    def teleport(self, x, y, yaw_deg):
        yaw = math.radians(yaw_deg)
        req = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: {Z}}}, '
               f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        subprocess.run(['ign', 'service', '-s', f'/world/{WORLD}/set_pose',
                        '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
                        '--timeout', '2000', '--req', req], check=False, capture_output=True)

    def measure(self, x, y, yaw):
        self.teleport(x, y, yaw)
        self.last = None
        end = time.time() + SETTLE_S
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.last


def main():
    rclpy.init()
    node = Verify()
    passed, total = 0, len(TESTS) + 1
    print(f"{'pose':18s} {'x_front':>8s} {'exp':>6s} {'y_ctr':>7s} {'exp':>6s} "
          f"{'width':>6s} {'exp':>5s} {'conf':>5s}  result")
    for name, x, y, yaw, ex, ey, ew in TESTS:
        m = node.measure(x, y, yaw)
        if m is None or not m.obstacles:
            print(f'{name:18s} no obstacle reported{"":38s}FAIL')
            continue
        o = m.obstacles[0]
        ok = (abs(o.x_front - ex) <= TOL and abs(o.y_center - ey) <= TOL
              and abs(o.width - ew) <= TOL)
        passed += ok
        print(f'{name:18s} {o.x_front:8.2f} {ex:6.2f} {o.y_center:+7.2f} {ey:+6.2f} '
              f'{o.width:6.2f} {ew:5.2f} {o.confidence:5.2f}  {"PASS" if ok else "FAIL"}')

    name, x, y, yaw = TRUNCATED
    m = node.measure(x, y, yaw)
    ok = m is not None and len(m.obstacles) >= 1 and m.obstacles[0].confidence <= 0.5
    passed += ok
    conf = f'{m.obstacles[0].confidence:.2f}' if m is not None and m.obstacles else '-'
    print(f'{name:18s} truncated box -> expect conf <= 0.5, got {conf}{"":14s}'
          f'{"PASS" if ok else "FAIL"}')

    node.teleport(0.0, 0.0, 0)
    print(f'\n{passed}/{total} checks passed')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()