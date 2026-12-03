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

"""Milestone 2 hardware trackside HUD skeleton using shared hud_base widgets."""

import signal
import sys
from typing import Optional

from optimus_eval.hud_base import (
    add_metric_row,
    apply_status_pill,
    HUD_STYLESHEET,
    make_divider,
)
from optimus_interfaces.msg import MissionStatus
from PyQt5 import QtCore, QtWidgets
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class HwHudNode(Node):
    """
    Milestone 2 ROS 2 subscriber backing the trackside hardware HUD.

    TODO(milestone2 — docs/design/v2/hardware_and_deferred.md §1.6):
    1. Subscribe to MCU watchdog status, battery voltage (3S LiPo), and wheel PID health
       published by optimus_hardware.
    2. Add optional direct mission-control buttons (Start, Stop, Reset, profile) calling
       /mission/start, /mission/stop, and /mission/reset.
    """

    def __init__(self) -> None:
        """Initialize hardware status subscriptions."""
        super().__init__('hw_hud_node')

        self.fsm_state = MissionStatus.STATE_IDLE
        self.task_mode = MissionStatus.TASK_1
        self.elapsed_time_s = 0.0
        self.progress_s = 0.0
        self.estop_active = False

        status_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(MissionStatus, '/mission/status', self._status_cb, status_qos)
        self.create_subscription(Bool, '/safety/estop_active', self._estop_cb, 10)

    def _status_cb(self, msg: MissionStatus) -> None:
        self.fsm_state = int(msg.state)
        self.task_mode = int(msg.task_mode)
        self.elapsed_time_s = float(msg.elapsed_time_s)
        self.progress_s = float(msg.progress_s)

    def _estop_cb(self, msg: Bool) -> None:
        self.estop_active = bool(msg.data)


class HwHudWindow(QtWidgets.QWidget):
    """PyQt5 trackside hardware HUD sharing hud_base styling."""

    def __init__(self, node: HwHudNode) -> None:
        """Build skeleton hardware telemetry layout."""
        super().__init__()
        self._node = node
        self.setWindowTitle('Optimus Hardware HUD (M2 Skeleton)')
        self.setWindowFlags(QtCore.Qt.WindowStaysOnTopHint)
        self.setFixedWidth(290)
        self._build_ui()

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._on_tick)
        self._timer.start(50)

    def _build_ui(self) -> None:
        """Build shared dark-mode widgets for hardware health monitoring."""
        self.setStyleSheet(HUD_STYLESHEET)
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(8)

        header = QtWidgets.QHBoxLayout()
        title_lbl = QtWidgets.QLabel('OPTIMUS · HARDWARE')
        title_lbl.setObjectName('Title')
        self._status_lbl = QtWidgets.QLabel('IDLE')
        self._status_lbl.setAlignment(QtCore.Qt.AlignCenter)
        self._status_lbl.setFixedWidth(86)
        header.addWidget(title_lbl)
        header.addStretch()
        header.addWidget(self._status_lbl)
        root.addLayout(header)

        self._timer_lbl = QtWidgets.QLabel('00.00 s')
        self._timer_lbl.setObjectName('Timer')
        self._timer_lbl.setAlignment(QtCore.Qt.AlignCenter)
        root.addWidget(self._timer_lbl)
        root.addWidget(make_divider())

        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(5)
        self._progress_val = add_metric_row(grid, 0, 'Progress', '0.00 m')
        self._battery_val = add_metric_row(grid, 1, 'Battery (M2 TODO)', '--.- V')
        self._watchdog_val = add_metric_row(grid, 2, 'MCU Watchdog (M2)', 'PENDING')
        self._estop_val = add_metric_row(grid, 3, 'E-Stop Lock', 'CLEAR')
        root.addLayout(grid)

    def _on_tick(self) -> None:
        """Spin ROS callbacks once and refresh hardware HUD fields."""
        if not rclpy.ok():
            self.close()
            return
        for _ in range(5):
            rclpy.spin_once(self._node, timeout_sec=0.0)
        n = self._node
        self._timer_lbl.setText(f'{n.elapsed_time_s:05.2f} s')
        self._progress_val.setText(f'{n.progress_s:.2f} m')
        self._estop_val.setText('ACTIVE' if n.estop_active else 'CLEAR')
        if n.estop_active or n.fsm_state == MissionStatus.STATE_ERROR:
            apply_status_pill(self._status_lbl, 'FAULT', 'error')
        elif n.fsm_state == MissionStatus.STATE_FINISH:
            apply_status_pill(self._status_lbl, 'FINISHED', 'ok')
        elif n.fsm_state in (
            MissionStatus.STATE_FOLLOW_RIGHT,
            MissionStatus.STATE_SWITCH_LEFT,
            MissionStatus.STATE_FOLLOW_LEFT,
            MissionStatus.STATE_SWITCH_RIGHT,
        ):
            apply_status_pill(self._status_lbl, 'RACING', 'active')
        else:
            apply_status_pill(self._status_lbl, 'IDLE', 'idle')


def main(args: Optional[list] = None) -> None:
    """Run hw_hud_node."""
    rclpy.init(args=args)
    app = QtWidgets.QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    node = HwHudNode()
    window = HwHudWindow(node)
    window.show()

    try:
        app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
