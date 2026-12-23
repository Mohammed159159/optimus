#!/usr/bin/env python3
# Copyright 2026 Optimus Team
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""
Gazebo-only mock world model publisher for Planning L3 (dev_mode:=planning_only).

Reads /ground_truth/odom strictly inside this throwaway simulation harness (never
in production world_model_node) and publishes /environment/state + /world_model/reset
so behavior_planner_node and motion_controller_node can be tested end-to-end without
Perception.
"""

from typing import List

from nav_msgs.msg import Odometry
from optimus_interfaces.msg import EnvironmentState, Obstacle
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    qos_profile_sensor_data,
    ReliabilityPolicy,
)
from std_srvs.srv import Trigger


class MockEnvironmentNode(Node):
    """Temporary Gazebo dev mock publishing /environment/state for Planning."""

    def __init__(self) -> None:
        """Initialize parameters, subscriptions, /world_model/reset, and 20 Hz timer."""
        super().__init__('mock_environment_node')

        self.declare_parameter('task', 1)
        self.declare_parameter('detection_range_m', 3.5)
        self.declare_parameter('publish_rate_hz', 20.0)
        # Tape leaves the camera's near ROI when base_footprint is this far before tape end.
        self.declare_parameter('tape_length_m', 10.0)
        self.declare_parameter('camera_near_roi_offset_m', 0.50)

        self._task = int(self.get_parameter('task').value)
        self._detection_range_m = float(self.get_parameter('detection_range_m').value)
        rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
        self._tape_lost_at_s = float(self.get_parameter('tape_length_m').value) - float(
            self.get_parameter('camera_near_roi_offset_m').value
        )

        self._origin_x = 0.0
        self._origin_y = 0.0
        self._robot_x = 0.0
        self._robot_y = 0.0
        self._tape_lost_frames = 0

        env_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._env_pub = self.create_publisher(EnvironmentState, '/environment/state', env_qos)
        self.create_subscription(
            Odometry, '/ground_truth/odom', self._odom_cb, qos_profile_sensor_data
        )
        self.create_service(Trigger, '/world_model/reset', self._reset_cb)
        self.create_timer(1.0 / rate_hz, self._tick_cb)

        self.get_logger().info(
            f'mock_environment_node ready (task={self._task}, '
            f'range={self._detection_range_m:.1f}m) — dev_mode:=planning_only'
        )

    def _odom_cb(self, msg: Odometry) -> None:
        self._robot_x = float(msg.pose.pose.position.x)
        self._robot_y = float(msg.pose.pose.position.y)

    def _reset_cb(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self._origin_x = self._robot_x
        self._origin_y = self._robot_y
        self._tape_lost_frames = 0
        res.success = True
        res.message = 'Mock world model reset'
        self.get_logger().info('mock_environment_node reset.')
        return res

    def _visible_task2_obstacles(self, progress_s: float) -> List[Obstacle]:
        """Return synthetic Task 2 SDF obstacles within forward sensor/retention window."""
        if self._task != 2:
            return []

        specs = [
            (1, 3.90, 0.00, 0.20, 0.20, 0.30, Obstacle.LANE_RIGHT),
            (2, 7.90, 0.40, 0.20, 0.20, 0.30, Obstacle.LANE_LEFT),
        ]
        visible: List[Obstacle] = []
        for oid, x_front, y_c, width, length, height, lane_id in specs:
            x_rear = x_front + length
            dx_ahead = x_front - progress_s
            if dx_ahead <= self._detection_range_m and x_rear >= progress_s - 0.50:
                obs = Obstacle()
                obs.id = oid
                obs.x_front = x_front
                obs.y_center = y_c
                obs.width = width
                obs.length = length
                obs.height = height
                obs.min_distance = max(0.0, dx_ahead)
                obs.confidence = 1.0
                obs.lane_id = lane_id
                obs.confirmed = True
                visible.append(obs)
        return visible

    def _tick_cb(self) -> None:
        progress_s = max(0.0, self._robot_x - self._origin_x)
        past_tape_end = progress_s >= self._tape_lost_at_s
        if past_tape_end:
            self._tape_lost_frames += 1
        else:
            self._tape_lost_frames = 0

        obstacles = self._visible_task2_obstacles(progress_s)

        msg = EnvironmentState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.track_y_offset = self._origin_y
        msg.track_heading = 0.0
        msg.progress_s = progress_s
        msg.num_lanes = 2 if self._task == 2 else 1
        msg.lane_width = 0.40
        msg.lane_confidence = 0.0 if past_tape_end else 1.0
        msg.left_tape_detected = not past_tape_end
        msg.right_tape_detected = not past_tape_end
        msg.tape_lost_frames = self._tape_lost_frames
        msg.lane_locked = True
        msg.lane_age_s = 0.0
        msg.tape_d = [(i - 0.5) * 0.40 for i in range(msg.num_lanes + 1)]
        msg.tape_measured = [not past_tape_end] * (msg.num_lanes + 1)
        msg.right_lane_blocked = any(
            o.lane_id in (Obstacle.LANE_RIGHT, Obstacle.LANE_BOTH) and o.x_front > progress_s
            for o in obstacles
        )
        msg.left_lane_blocked = any(
            o.lane_id in (Obstacle.LANE_LEFT, Obstacle.LANE_BOTH) and o.x_front > progress_s
            for o in obstacles
        )
        msg.tracked_obstacles = obstacles
        self._env_pub.publish(msg)


def main(args=None) -> None:
    """Run mock_environment_node."""
    rclpy.init(args=args)
    node = MockEnvironmentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
