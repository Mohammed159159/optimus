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
Thin ROS 2 wrapper node for the Option B structured local world model.

Timestamp matching: every LaneState / ObstacleArray is fused with the robot pose AT ITS
CAMERA STAMP (never the latest pose).  The pose comes from a short history of
/odometry/filtered, which carries exactly the pose that ekf_node broadcasts as the
odom -> base_footprint transform, interpolated at the stamp.  A message newer than the
latest odometry waits in a small queue until odometry catches up.  This avoids blocking
tf2 lookups, which starve rclpy's TF listener thread at camera rate.
"""

import bisect
from collections import deque
import math

from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from optimus_interfaces.msg import EnvironmentState, LaneState, Obstacle, ObstacleArray
from optimus_perception.core.lane_detector_base import LaneResult
from optimus_perception.core.local_world_model import LocalWorldModel, WorldModelConfig
from optimus_perception.core.obstacle_detector_base import DetectedObstacle
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


NEVER_SEEN_S = 1.0e3                  # lane_age_s before the first accepted measurement
MAP_VIZ_PERIOD_S = 0.5                # the stored tape points are many: publish them slowly


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WorldModelNode(Node):
    """Fuse /odometry/filtered, /perception/lane_state, and /perception/obstacles."""

    def __init__(self) -> None:
        """Initialize TF2 buffer, LocalWorldModel core, publishers, and reset service."""
        super().__init__('world_model_node')

        self.declare_parameter('num_lanes', 1)
        self.declare_parameter('lane_width', 0.40)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('pose_history_s', 3.0)
        self.declare_parameter('max_pending_s', 0.5)
        self.declare_parameter('track_length_m', 10.0)
        self.declare_parameter('lane_lookahead_m', 0.60)
        defaults = WorldModelConfig()
        for name in WorldModelConfig.__dataclass_fields__:
            self.declare_parameter(name, getattr(defaults, name))

        num_lanes = int(self.get_parameter('num_lanes').value)
        lane_width = float(self.get_parameter('lane_width').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self._odom_frame = str(self.get_parameter('odom_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._history_s = float(self.get_parameter('pose_history_s').value)
        self._max_pending_s = float(self.get_parameter('max_pending_s').value)
        self._track_length = float(self.get_parameter('track_length_m').value)
        cfg = WorldModelConfig(**{
            name: type(getattr(defaults, name))(self.get_parameter(name).value)
            for name in WorldModelConfig.__dataclass_fields__
        })

        self._core = LocalWorldModel(
            num_lanes=num_lanes, lane_width=lane_width, config=cfg,
            lookahead_m=float(self.get_parameter('lane_lookahead_m').value))
        self._latest_odom = None
        self._pose_t = []                 # odometry stamps [s], ascending
        self._pose_v = []                 # matching (x, y, yaw) in odom
        self._pending = deque()           # (stamp_s, kind, msg) waiting for newer odometry
        self._dropped = 0
        self._last_map_viz_s = 0.0

        env_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._env_pub = self.create_publisher(EnvironmentState, '/environment/state', env_qos)
        self._markers_pub = self.create_publisher(MarkerArray, '/environment/markers', env_qos)

        self._odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._odom_cb, odom_qos
        )
        self._lane_sub = self.create_subscription(
            LaneState, '/perception/lane_state', self._lane_cb, env_qos
        )
        self._obs_sub = self.create_subscription(
            ObstacleArray, '/perception/obstacles', self._obs_cb, env_qos
        )
        self._reset_srv = self.create_service(Trigger, '/world_model/reset', self._reset_cb)
        self._timer = self.create_timer(1.0 / rate_hz, self._publish_loop)

        self.get_logger().info(
            f'world_model_node ready (num_lanes={num_lanes}, lane_width={lane_width})'
        )

    # ------------------------------------------------------------------ inputs
    def _pose_at(self, stamp_s: float):
        """
        Pose (x, y, yaw) of base_footprint in odom AT stamp_s, or None if not covered.

        Linear interpolation between the two odometry samples around the stamp.
        """
        ts = self._pose_t
        if not ts or stamp_s > ts[-1] or stamp_s < ts[0]:
            return None
        i = bisect.bisect_left(ts, stamp_s)
        if ts[i] == stamp_s or i == 0:
            return self._pose_v[i]
        t0, t1 = ts[i - 1], ts[i]
        (x0, y0, a0), (x1, y1, a1) = self._pose_v[i - 1], self._pose_v[i]
        f = (stamp_s - t0) / (t1 - t0)
        da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * da

    def _odom_cb(self, msg: Odometry) -> None:
        """Store the EKF pose history, update progress_s, then release waiting messages."""
        self._latest_odom = msg
        p = msg.pose.pose.position
        pose = (p.x, p.y, _yaw(msg.pose.pose.orientation))
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self._pose_t and t <= self._pose_t[-1]:
            if t < self._pose_t[-1] - 1.0:            # sim clock reset: start over
                self._pose_t.clear()
                self._pose_v.clear()
                self._pending.clear()
            else:
                return
        self._pose_t.append(t)
        self._pose_v.append(pose)
        while self._pose_t and self._pose_t[0] < t - self._history_s:
            self._pose_t.pop(0)
            self._pose_v.pop(0)
        self._core.update_odom(*pose)
        self._process_pending()

    def _lane_cb(self, msg: LaneState) -> None:
        """Queue a LaneState for fusion with the pose at its camera stamp."""
        self._enqueue('lane', msg)

    def _obs_cb(self, msg: ObstacleArray) -> None:
        """Queue an ObstacleArray for fusion with the pose at its camera stamp."""
        self._enqueue('obs', msg)

    def _enqueue(self, kind: str, msg) -> None:
        self._pending.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, kind, msg))
        self._process_pending()

    def _process_pending(self) -> None:
        """Fuse every queued message whose stamp is covered by the odometry history."""
        latest = self._pose_t[-1] if self._pose_t else None
        keep = deque()
        while self._pending:
            stamp_s, kind, msg = self._pending.popleft()
            pose = self._pose_at(stamp_s)
            if pose is None and latest is not None and stamp_s > latest and \
                    stamp_s - latest <= self._max_pending_s:
                keep.append((stamp_s, kind, msg))           # odometry not there yet: wait
                continue
            if pose is None:
                self._dropped += 1
                self.get_logger().warn(
                    f'no odometry covering stamp {stamp_s:.3f} s ({kind}); '
                    f'dropped {self._dropped} so far', throttle_duration_sec=2.0)
            if kind == 'lane':
                self._fuse_lane(msg, pose, stamp_s)
            elif pose is not None:
                self._fuse_obstacles(msg, pose, stamp_s)
        self._pending = keep

    def _fuse_lane(self, msg: LaneState, pose, stamp_s: float) -> None:
        tapes, start = [], 0
        for n in msg.tape_sizes:
            tapes.append([(p.x, p.y) for p in msg.tape_points[start:start + n]])
            start += n
        lane = LaneResult(
            lateral_error=msg.lateral_error,
            heading_error=msg.heading_error,
            lane_width=msg.lane_width,
            confidence=msg.confidence,
            left_detected=msg.left_detected,
            right_detected=msg.right_detected,
            tape_offsets_y=list(msg.tape_offsets_y),
            tape_points=tapes,
        )
        if pose is None:
            self._core.update_lane_status(lane)     # tape counters never need a pose
        else:
            was_locked = self._core.snapshot.lane_locked
            snap = self._core.update_lane(lane, pose, stamp_s)
            if snap.lane_locked and not was_locked:
                self.get_logger().info(
                    f'lane locked: offset {snap.track_y_offset:+.3f} m, '
                    f'heading {math.degrees(snap.track_heading):+.1f} deg')

    def _fuse_obstacles(self, msg: ObstacleArray, pose, stamp_s: float) -> None:
        dets = [
            DetectedObstacle(
                x_front=o.x_front, y_center=o.y_center, width=o.width, length=o.length,
                height=o.height, min_distance=o.min_distance, confidence=o.confidence)
            for o in msg.obstacles
        ]
        self._core.update_obstacles(dets, pose, stamp_s)

    # ------------------------------------------------------------------ outputs
    def _publish_loop(self) -> None:
        """Publish /environment/state and /environment/markers at fixed rate."""
        snap = self._core.snapshot
        now_time = self.get_clock().now()
        now = now_time.to_msg()
        env_msg = EnvironmentState()
        env_msg.header.stamp = now
        env_msg.header.frame_id = self._odom_frame
        env_msg.track_y_offset = snap.track_y_offset
        env_msg.track_heading = snap.track_heading
        env_msg.progress_s = snap.progress_s
        env_msg.num_lanes = snap.num_lanes
        env_msg.lane_width = snap.lane_width
        env_msg.lane_confidence = snap.lane_confidence
        env_msg.left_tape_detected = snap.left_tape_detected
        env_msg.right_tape_detected = snap.right_tape_detected
        env_msg.tape_lost_frames = snap.tape_lost_frames
        env_msg.lane_locked = snap.lane_locked
        env_msg.lane_age_s = NEVER_SEEN_S if snap.last_lane_stamp_s is None else \
            min(NEVER_SEEN_S, max(0.0, now_time.nanoseconds * 1e-9 - snap.last_lane_stamp_s))
        env_msg.tape_d = [float(d) for d in snap.tape_d]
        env_msg.tape_measured = [bool(m) for m in snap.tape_measured]
        env_msg.right_lane_blocked = snap.right_lane_blocked
        env_msg.left_lane_blocked = snap.left_lane_blocked
        for t in snap.tracked_obstacles:
            o = Obstacle()
            o.id = t.id
            o.x_front = float(t.x_front)          # track s (same axis as progress_s)
            o.y_center = float(t.y_center)        # track d (from right-lane centerline)
            o.width = float(t.width)
            o.length = float(t.length)
            o.height = float(t.height)
            o.min_distance = float(t.min_distance)
            o.confidence = float(t.confidence)
            o.lane_id = int(t.lane_id)
            o.confirmed = bool(t.confirmed)
            env_msg.tracked_obstacles.append(o)
        self._env_pub.publish(env_msg)

        if self._markers_pub.get_subscription_count() > 0:
            self._markers_pub.publish(self._markers(snap, now))

    def _marker(self, ns, mid, mtype, stamp, rgba):
        m = Marker()
        m.header.frame_id = self._odom_frame
        m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.lifetime = DurationMsg(sec=0, nanosec=300_000_000)
        return m

    def _markers(self, snap, stamp) -> MarkerArray:
        """Seen tapes, free/blocked lane strips, obstacle boxes, finish line (all in odom)."""
        core, W, L = self._core, snap.lane_width, self._track_length
        arr = MarkerArray()

        def pt(s, d, z=0.0):
            x, y = core.to_odom(s, d)
            return Point(x=x, y=y, z=z)

        h = snap.track_heading
        qz, qw = math.sin(h / 2.0), math.cos(h / 2.0)

        def flat_slab(ns, mid, s_c, d_c, len_s, wid_d, z, rgba):
            m = self._marker(ns, mid, Marker.CUBE, stamp, rgba)
            m.pose.position = pt(s_c, d_c, z)
            m.pose.orientation.z = qz
            m.pose.orientation.w = qw
            m.scale.x = max(len_s, 0.01)
            m.scale.y = max(wid_d, 0.01)
            m.scale.z = 0.004
            return m

        # tapes: the line fitted to what the camera saw, only as long as it was seen
        for i, fit in enumerate(snap.tape_fits):
            if fit is None:
                continue
            m = self._marker('tapes', i, Marker.LINE_STRIP, stamp, (0.05, 0.05, 0.05, 1.0))
            m.scale.x = 0.02
            m.points = [pt(s, fit.d_at(s), 0.004) for s in (fit.s_min, fit.s_max)]
            arr.markers.append(m)
        # every tape point stored so far this run
        now_s = Time.from_msg(stamp).nanoseconds * 1e-9
        if not 0.0 <= now_s - self._last_map_viz_s < MAP_VIZ_PERIOD_S:
            self._last_map_viz_s = now_s
            m = self._marker('tape_points', 0, Marker.POINTS, stamp, (0.1, 0.4, 0.9, 0.9))
            m.scale.x = m.scale.y = 0.02
            m.lifetime = DurationMsg(sec=2, nanosec=0)
            m.points = [Point(x=x, y=y, z=0.006) for x, y in core.tape_map.points()]
            if m.points:
                arr.markers.append(m)
        # lane strips over blocked_lookahead_m ahead: green free / red blocked
        lookahead_s = core.cfg.blocked_lookahead_m
        s0 = snap.progress_s
        s1 = min(L, s0 + lookahead_s)
        seg_len = max(s1 - s0, 0.01)
        for i, blocked in enumerate([snap.right_lane_blocked, snap.left_lane_blocked]
                                    [:snap.num_lanes]):
            col = (0.9, 0.1, 0.1, 0.45) if blocked else (0.1, 0.8, 0.1, 0.45)
            arr.markers.append(
                flat_slab('lanes', i, 0.5 * (s0 + s1), i * W, seg_len, W * 0.8, 0.002, col)
            )
        # blocked_lookahead_m horizon tick across all lanes
        d_mid = -W / 2.0 + 0.5 * snap.num_lanes * W
        arr.markers.append(
            flat_slab(
                'lookahead_horizon', 0, s1, d_mid, 0.02, snap.num_lanes * W,
                0.003, (0.53, 0.75, 0.82, 0.8),
            )
        )
        # finish line
        arr.markers.append(
            flat_slab(
                'finish', 0, L, d_mid, 0.03, snap.num_lanes * W,
                0.003, (1.0, 1.0, 1.0, 1.0),
            )
        )
        # tracked obstacles: solid box (confirmed red / tentative yellow) + label
        for t in snap.tracked_obstacles:
            col = (0.9, 0.1, 0.1, 0.7) if t.confirmed else (1.0, 0.8, 0.0, 0.4)
            b = self._marker('obstacles', t.id, Marker.CUBE, stamp, col)
            c = pt(t.x_front + t.length / 2.0, t.y_center, t.height / 2.0)
            b.pose.position = c
            h = snap.track_heading
            b.pose.orientation.z, b.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            b.scale.x, b.scale.y, b.scale.z = t.length, max(t.width, 0.01), max(t.height, 0.01)
            arr.markers.append(b)
            txt = self._marker('obstacle_labels', t.id, Marker.TEXT_VIEW_FACING, stamp,
                               (1.0, 1.0, 1.0, 1.0))
            txt.pose.position = pt(t.x_front, t.y_center, t.height + 0.12)
            txt.scale.z = 0.12
            lane = {0: '?', 1: 'R', 2: 'L', 3: 'R+L'}[t.lane_id]
            txt.text = f'#{t.id} s={t.x_front:.2f} {lane} {"OK" if t.confirmed else t.hits}'
            arr.markers.append(txt)
        return arr

    def _reset_cb(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Snapshot run-local origin, clear buffers/obstacles, and purge RViz markers."""
        self._pending.clear()
        self._pose_t.clear()
        self._pose_v.clear()
        if self._latest_odom is not None:
            p = self._latest_odom.pose.pose.position
            self._core.reset(p.x, p.y, _yaw(self._latest_odom.pose.pose.orientation))
        else:
            self._core.reset()

        if self._markers_pub.get_subscription_count() > 0:
            clear_arr = MarkerArray()
            delete_all = Marker()
            delete_all.header.frame_id = self._odom_frame
            delete_all.header.stamp = self.get_clock().now().to_msg()
            delete_all.action = Marker.DELETEALL
            clear_arr.markers.append(delete_all)
            self._markers_pub.publish(clear_arr)

        response.success = True
        response.message = 'World model reset'
        self.get_logger().info('world model reset (run-local origin snapshotted)')
        return response


def main(args=None) -> None:
    """Entry point for world_model_node."""
    rclpy.init(args=args)
    node = WorldModelNode()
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
