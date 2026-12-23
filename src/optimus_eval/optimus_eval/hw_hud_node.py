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

"""Hardware data source for the arcade HUD: mission status and robot health."""

import time
from typing import Dict, List, Optional, Tuple

from nav_msgs.msg import Odometry
from optimus_eval.hud_base import HUD_COLOR_GREEN, HUD_COLOR_RED
from optimus_eval.sim_hud_node import run_hud, SimHudNode
from optimus_interfaces.msg import MissionStatus
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    qos_profile_sensor_data,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import CameraInfo, JointState
from std_msgs.msg import Bool

STALE_AFTER_S = 1.0

STATE_PILLS = {
    MissionStatus.STATE_IDLE: ('IDLE', 'idle'),
    MissionStatus.STATE_READY: ('READY', 'ok'),
    MissionStatus.STATE_STOPPED: ('STOPPED', 'warn'),
    MissionStatus.STATE_ERROR: ('ERROR', 'error'),
    MissionStatus.STATE_FOLLOW_RIGHT: ('RACING', 'active'),
    MissionStatus.STATE_SWITCH_LEFT: ('RACING', 'active'),
    MissionStatus.STATE_FOLLOW_LEFT: ('RACING', 'active'),
    MissionStatus.STATE_SWITCH_RIGHT: ('RACING', 'active'),
    MissionStatus.STATE_FINISH: ('FINISHED', 'ok'),
    MissionStatus.STATE_SEARCH_LANE: ('SEARCHING', 'active'),
}


class HwHudNode(SimHudNode):
    """
    Feed the arcade HUD from the physical robot.

    There is no ground truth on hardware, so tape touches and collisions are not
    scored; the rows show robot health instead.
    """

    HARDWARE = True
    METRIC_LABELS = ('Progress', 'Speed', 'ESP32 Link', 'Camera', 'E-Stop Lock')

    def __init__(self) -> None:
        """Initialize live robot state and the shared HUD node."""
        self.fsm_state = int(MissionStatus.STATE_IDLE)
        self.status_message = ''
        self.progress_s = 0.0
        self.speed = 0.0
        self.estop_active = False
        self._last_rx: Dict[str, float] = {}
        super().__init__('hw_hud_node')

    def _create_data_subscriptions(self) -> None:
        """Subscribe to mission status, odometry, and the hardware heartbeats."""
        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sensor_qos = qos_profile_sensor_data
        self.create_subscription(MissionStatus, '/mission/status', self._status_cb, status_qos)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, sensor_qos)
        self.create_subscription(Bool, '/safety/estop_active', self._estop_cb, 10)
        self.create_subscription(
            JointState, '/wheel_states', lambda _msg: self._mark('mcu'), sensor_qos
        )
        # CameraInfo stands in for the images, which are too heavy to receive here.
        self.create_subscription(
            CameraInfo, '/camera/camera_info', lambda _msg: self._mark('camera'), sensor_qos
        )

    def _mark(self, source: str) -> None:
        self._last_rx[source] = time.monotonic()

    def _fresh(self, source: str) -> bool:
        last = self._last_rx.get(source)
        return last is not None and time.monotonic() - last < STALE_AFTER_S

    def _status_cb(self, msg: MissionStatus) -> None:
        self._mark('mission')
        self.fsm_state = int(msg.state)
        self.status_message = str(msg.status_message)
        self.task = int(msg.task_mode)
        self.progress_s = float(msg.progress_s)
        if self._resetting:
            return
        self.elapsed_time_s = float(msg.elapsed_time_s)
        was_finished = self.finished
        self.finished = self.fsm_state == MissionStatus.STATE_FINISH
        if self.finished and not was_finished:
            if self.best_time_s is None or self.elapsed_time_s < self.best_time_s:
                self.best_time_s = self.elapsed_time_s

    def _odom_cb(self, msg: Odometry) -> None:
        self._mark('odom')
        self.speed = float(msg.twist.twist.linear.x)

    def _estop_cb(self, msg: Bool) -> None:
        self._mark('estop')
        self.estop_active = bool(msg.data)

    def _reset_sequence(self) -> None:
        """Reset only through supervisor_node; there is no simulator to fall back on."""
        if self._supervisor_reset_client.wait_for_service(timeout_sec=1.0):
            super()._reset_sequence()
        else:
            self.get_logger().error('/optimus/reset_run unavailable; nothing was reset.')
            self._resetting = False

    def status(self) -> Tuple[str, str]:
        """Return the mission state, or OFFLINE when the planner is silent."""
        if not self._fresh('mission'):
            return 'OFFLINE', 'error'
        return STATE_PILLS.get(self.fsm_state, ('UNKNOWN', 'warn'))

    def message(self) -> str:
        """Tell the operator what is blocking the run or what to do next."""
        if not self._fresh('mission'):
            return 'Planner not running: START and STOP have no effect.'
        if self.fsm_state in (MissionStatus.STATE_STOPPED, MissionStatus.STATE_FINISH):
            return 'Put the robot back at the start line, then press RESET.'
        if self.fsm_state == MissionStatus.STATE_ERROR:
            return f'{self.status_message}. Fix the cause, then press RESET.'
        return self.status_message

    def metrics(self) -> List[Tuple[str, str]]:
        """Return progress, speed, and health rows."""
        def link(source: str) -> Tuple[str, str]:
            return ('OK', HUD_COLOR_GREEN) if self._fresh(source) else ('LOST', HUD_COLOR_RED)

        # twist_mux treats a silent E-stop topic as locked.
        if not self._fresh('estop'):
            estop = ('NO SIGNAL', HUD_COLOR_RED)
        elif self.estop_active:
            estop = ('LOCKED', HUD_COLOR_RED)
        else:
            estop = ('CLEAR', HUD_COLOR_GREEN)
        return [
            (f'{self.progress_s:.2f} m' if self._fresh('mission') else '-- m', ''),
            (f'{self.speed:.2f} m/s' if self._fresh('odom') else '-- m/s', ''),
            link('mcu'),
            link('camera'),
            estop,
        ]


def main(args: Optional[list] = None) -> None:
    """Run hw_hud_node."""
    run_hud(HwHudNode, args)


if __name__ == '__main__':
    main()
