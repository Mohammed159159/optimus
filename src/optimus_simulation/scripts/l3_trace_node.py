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

"""Dev-only observer/verifier for the Planning L3 bench.

Prints the mission-state and planning-mode trace live and, on ``FINISH`` (or
timeout), emits a single machine-greppable verdict line::

    L3 VERDICT: PASS task=2 trace=[READY, FOLLOW_RIGHT, ...] elapsed=21.3s

``run_l3_planning.sh --verify`` watches for that line and returns 0/1, which is
what CI uses. This node never actuates anything.
"""

from optimus_interfaces.msg import LocalTrajectory, MissionStatus
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
import time

STATE_NAMES = {
    MissionStatus.STATE_IDLE: 'IDLE',
    MissionStatus.STATE_READY: 'READY',
    MissionStatus.STATE_STOPPED: 'STOPPED',
    MissionStatus.STATE_ERROR: 'ERROR',
    MissionStatus.STATE_FOLLOW_RIGHT: 'FOLLOW_RIGHT',
    MissionStatus.STATE_SWITCH_LEFT: 'SWITCH_LEFT',
    MissionStatus.STATE_FOLLOW_LEFT: 'FOLLOW_LEFT',
    MissionStatus.STATE_SWITCH_RIGHT: 'SWITCH_RIGHT',
    MissionStatus.STATE_FINISH: 'FINISH',
    MissionStatus.STATE_SEARCH_LANE: 'SEARCH_LANE',
}

MODE_NAMES = {
    LocalTrajectory.MODE_STOP: 'STOP',
    LocalTrajectory.MODE_LANE_KEEP: 'LANE_KEEP',
    LocalTrajectory.MODE_SWITCH_LEFT: 'SWITCH_LEFT',
    LocalTrajectory.MODE_SWITCH_RIGHT: 'SWITCH_RIGHT',
    LocalTrajectory.MODE_FINISH: 'FINISH',
    LocalTrajectory.MODE_SEARCH: 'SEARCH',
}

# Required in-order state sequence per task (extra states are tolerated).
EXPECTED = {
    1: ['READY', 'FOLLOW_RIGHT', 'FINISH'],
    2: ['READY', 'FOLLOW_RIGHT', 'SWITCH_LEFT', 'FOLLOW_LEFT',
        'SWITCH_RIGHT', 'FOLLOW_RIGHT', 'FINISH'],
}


def _is_ordered_subsequence(expected, observed):
    it = iter(observed)
    return all(name in it for name in expected)


class L3TraceNode(Node):
    """Log mission/mode transitions and verify the expected FSM trace."""

    def __init__(self) -> None:
        super().__init__('l3_trace_node')

        self.declare_parameter('task', 2)
        self.declare_parameter('timeout_s', 60.0)

        self._task = int(self.get_parameter('task').value)
        self._timeout = float(self.get_parameter('timeout_s').value)

        reliable = QoSProfile(
            depth=20, reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST)

        self._last_state = None
        self._last_mode = None
        self._states = []
        self._modes = []
        self._progress = 0.0
        self._elapsed = 0.0
        self._verdict_emitted = False
        self._started_mono = time.monotonic()

        self.create_subscription(
            MissionStatus, '/mission/status', self._status_cb, reliable)
        self.create_subscription(
            LocalTrajectory, '/planning/trajectory', self._traj_cb, reliable)
        # Wall-clock watchdog: sim time can run fast/jump under load.
        wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0, self._watchdog, clock=wall_clock)

        self.get_logger().info(
            'L3 TRACE (dev-only observer): task=%d expected=%s'
            % (self._task, ' -> '.join(EXPECTED.get(self._task, []))))

    def _status_cb(self, msg: MissionStatus) -> None:
        self._progress = msg.progress_s
        self._elapsed = msg.elapsed_time_s
        if msg.state == self._last_state:
            return
        self._last_state = msg.state
        name = STATE_NAMES.get(msg.state, 'STATE_%d' % msg.state)
        self._states.append(name)
        self.get_logger().info(
            'MISSION STATE -> %d %s | s=%.2f | "%s"'
            % (msg.state, name, msg.progress_s, msg.status_message))
        if msg.state == MissionStatus.STATE_FINISH:
            self._emit_verdict(reason='FINISH')
        elif msg.state == MissionStatus.STATE_ERROR:
            self._emit_verdict(reason='ERROR state')

    def _traj_cb(self, msg: LocalTrajectory) -> None:
        if msg.mode == self._last_mode:
            return
        self._last_mode = msg.mode
        name = MODE_NAMES.get(msg.mode, 'MODE_%d' % msg.mode)
        self._modes.append(name)
        self.get_logger().info(
            'PLAN MODE -> %d %s | target_speed=%.2f | points=%d'
            % (msg.mode, name, msg.target_speed, len(msg.points)))

    def _watchdog(self) -> None:
        if self._verdict_emitted:
            return
        # Only guard the pre-start phase; FINISH/ERROR drive the verdict.
        if self._last_state is not None and self._last_state != MissionStatus.STATE_IDLE:
            self.get_logger().debug(
                'trace alive: state=%s s=%.2f elapsed=%.1fs'
                % (STATE_NAMES.get(self._last_state, '?'),
                   self._progress, self._elapsed))
            return
        wall_elapsed = time.monotonic() - self._started_mono
        if wall_elapsed >= self._timeout:
            self._emit_verdict(reason='timeout waiting for mission start')

    def _emit_verdict(self, reason: str) -> None:
        if self._verdict_emitted:
            return
        self._verdict_emitted = True
        expected = EXPECTED.get(self._task, [])
        ok = (bool(expected)
              and self._states
              and self._states[-1] == 'FINISH'
              and _is_ordered_subsequence(expected, self._states))
        verdict = 'PASS' if ok else 'FAIL'
        print(
            'L3 VERDICT: %s task=%d trace=[%s] elapsed=%.1fs reason=%s'
            % (verdict, self._task, ', '.join(self._states),
               self._elapsed, reason),
            flush=True)
        if not ok:
            self.get_logger().error(
                'expected in-order %s, observed %s'
                % (expected, self._states))


def main(args=None) -> None:
    """Run l3_trace_node."""
    rclpy.init(args=args)
    node = L3TraceNode()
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
