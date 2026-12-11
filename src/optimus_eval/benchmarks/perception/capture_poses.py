import math, subprocess, time
import rclpy, cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# (name, x [m], y [m], yaw [deg])  — world frame, x along track, y left
POSES = [
    ('right_center',       0.5,  0.00,   0),
    ('right_drift_left',   1.5,  0.08,   0),
    ('right_drift_right',  1.5, -0.08,   0),
    ('right_yaw_left',     2.0,  0.00,  10),
    ('right_yaw_right',    2.0,  0.00, -10),
    ('obs1_far',           2.0,  0.00,   0),
    ('obs1_near',          3.0,  0.00,   0),
    ('switch_left_mid',    3.0,  0.20,  20),
    ('left_center',        5.0,  0.40,   0),
    ('left_drift_right',   5.5,  0.32,   0),
    ('obs2_near',          7.0,  0.40,   0),
    ('switch_right_mid',   7.0,  0.20, -20),
    ('right_after_obs2',   8.5,  0.00,   0),
    ('near_finish',        9.3,  0.00,   0),
]
WORLD, ROBOT, Z = 'task2_world', 'optimus', 0.01
SETTLE_S = 2.0   # WSL is slow: wait for the camera to show the new view

class Capture(Node):
    def __init__(self):
        super().__init__('capture_poses')
        self.bridge, self.last = CvBridge(), None
        self.create_subscription(Image, '/camera/image_raw',
                                 lambda m: setattr(self, 'last', m), qos_profile_sensor_data)

    def teleport(self, x, y, yaw_deg):
        yaw = math.radians(yaw_deg)
        req = (f'name: "{ROBOT}", position: {{x: {x}, y: {y}, z: {Z}}}, '
               f'orientation: {{x: 0, y: 0, z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}')
        subprocess.run(['ign', 'service', '-s', f'/world/{WORLD}/set_pose',
                        '--reqtype', 'ignition.msgs.Pose', '--reptype', 'ignition.msgs.Boolean',
                        '--timeout', '2000', '--req', req], check=False)

    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

def main():
    rclpy.init()
    node = Capture()
    for name, x, y, yaw in POSES:
        node.teleport(x, y, yaw)
        node.last = None
        node.wait(SETTLE_S)                     # let the camera render the new pose
        if node.last is None:
            node.get_logger().warn(f'no image for {name}')
            continue
        cv2.imwrite(f'pose_{name}.png', node.bridge.imgmsg_to_cv2(node.last, 'bgr8'))
        node.get_logger().info(f'saved pose_{name}.png')
    node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
