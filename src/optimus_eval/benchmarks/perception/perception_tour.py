"""Move the robot along the Task-2 route by teleporting in small steps (no teleop),
and print what the lane and obstacle detectors report at every step.
Watch /perception/debug_image and /perception/obstacle_debug_image while it runs."""
import math, subprocess, sys, time
import rclpy
from rclpy.node import Node
from optimus_interfaces.msg import LaneState, ObstacleArray

STEP = 0.20          # metres between positions
SETTLE_S = 1.2       # wait per position so both detectors see the new view (raise on slow WSL)
WORLD, ROBOT, Z = 'task2_world', 'optimus', 0.01


def route_y(x):
    """Task-2 plan: right lane -> switch left before the box (x 2.0..3.5) ->
    left lane -> switch right before the bag (x 6.0..7.5) -> right lane to the finish."""
    def blend(a, b):                       # smooth 0 -> 1 between x=a and x=b
        if x <= a:
            return 0.0
        if x >= b:
            return 1.0
        return 0.5 - 0.5 * math.cos(math.pi * (x - a) / (b - a))
    return 0.40 * blend(2.0, 3.5) - 0.40 * blend(6.0, 7.5)


class Tour(Node):
    def __init__(self):
        super().__init__('perception_tour')
        self.lane, self.obs = None, None
        self.create_subscription(LaneState, '/perception/lane_state',
                                 lambda m: setattr(self, 'lane', m), 10)
        self.create_subscription(ObstacleArray, '/perception/obstacles',
                                 lambda m: setattr(self, 'obs', m), 10)

    def teleport(self, x, y, yaw):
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
    node = Tour()
    print(f"{'x':>5s} {'y':>6s} {'yaw':>5s} | {'lat':>7s} {'head':>6s} {'conf':>4s} | "
          f"{'#obs':>4s} {'x_front':>7s} {'y_ctr':>6s} {'width':>5s} {'conf':>4s}")
    x = 0.0
    try:
        while x <= 9.6:
            y = route_y(x)
            yaw = math.atan2(route_y(x + 0.05) - route_y(x - 0.05), 0.10)
            node.teleport(x, y, yaw)
            node.lane, node.obs = None, None
            node.wait(SETTLE_S)
            ln = node.lane
            lane_txt = (f'{ln.lateral_error:+7.3f} {math.degrees(ln.heading_error):+6.1f} '
                        f'{ln.confidence:4.1f}') if ln else f"{'-':>7s} {'-':>6s} {'-':>4s}"
            if node.obs and node.obs.obstacles:
                o = node.obs.obstacles[0]
                obs_txt = (f'{len(node.obs.obstacles):4d} {o.x_front:7.2f} {o.y_center:+6.2f} '
                           f'{o.width:5.2f} {o.confidence:4.1f}')
            else:
                obs_txt = f"{0 if node.obs else '-':>4} {'-':>7s} {'-':>6s} {'-':>5s} {'-':>4s}"
            print(f'{x:5.2f} {y:+6.2f} {math.degrees(yaw):+5.1f} | {lane_txt} | {obs_txt}')
            sys.stdout.flush()
            x += STEP
    except KeyboardInterrupt:
        pass
    node.teleport(0.0, 0.0, 0.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()