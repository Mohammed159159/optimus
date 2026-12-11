import math, subprocess, time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# (name, x [m], y [m], yaw [deg])  — world frame
POSES = [
    ('right_center',     0.5,  0.00,   0),
    ('obs1_far',         2.0,  0.00,   0),
    ('obs1_near',        3.0,  0.00,   0),
    ('obs1_very_near',   3.4,  0.00,   0),
    ('obs1_offset',      3.0, -0.08,   0),
    ('obs1_yaw_left',    3.0,  0.00,  10),
    ('switch_left_mid',  3.0,  0.20,  20),
    ('beside_obs1',      4.0,  0.40,   0),
    ('left_center',      5.0,  0.40,   0),
    ('obs2_near',        7.0,  0.40,   0),
    ('right_after_obs2', 8.5,  0.00,   0),
    ('near_finish',      9.3,  0.00,   0),
]
WORLD, ROBOT, Z, SETTLE_S = 'task2_world', 'optimus', 0.01, 2.0
MAX_VIS_M = 4.0          # colour scale for the preview picture: 0 m = red ... 4 m = blue


class CaptureDepth(Node):
    def __init__(self):
        super().__init__('capture_depth')
        self.bridge = CvBridge()
        self.rgb, self.depth = None, None
        self.create_subscription(Image, '/camera/image_raw',
                                 lambda m: setattr(self, 'rgb', m), qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth/image_raw',
                                 lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)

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


def depth_preview(depth):
    """Colour picture of a depth image: near = red, far = blue, invalid (NaN/inf) = black."""
    valid = np.isfinite(depth)
    scaled = np.zeros(depth.shape, np.uint8)
    scaled[valid] = (255 * (1.0 - np.clip(depth[valid] / MAX_VIS_M, 0, 1))).astype(np.uint8)
    vis = cv2.applyColorMap(scaled, cv2.COLORMAP_JET)
    vis[~valid] = 0
    return vis


def main():
    rclpy.init()
    node = CaptureDepth()
    for name, x, y, yaw in POSES:
        node.teleport(x, y, yaw)
        node.rgb, node.depth = None, None
        node.wait(SETTLE_S)
        if node.rgb is None or node.depth is None:
            node.get_logger().warn(f'missing image for {name}')
            continue
        rgb = node.bridge.imgmsg_to_cv2(node.rgb, 'bgr8')
        depth = node.bridge.imgmsg_to_cv2(node.depth, 'passthrough').astype(np.float32)
        cv2.imwrite(f'rgb_{name}.png', rgb)
        np.save(f'depth_{name}.npy', depth)
        cv2.imwrite(f'depthvis_{name}.png', depth_preview(depth))
        v = depth[np.isfinite(depth)]
        node.get_logger().info(
            f'{name}: encoding={node.depth.encoding} valid={v.size}/{depth.size} '
            f'min={v.min() if v.size else float("nan"):.2f} m  '
            f'centre pixel={depth[depth.shape[0] // 2, depth.shape[1] // 2]:.2f} m')
    node.teleport(0.0, 0.0, 0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()