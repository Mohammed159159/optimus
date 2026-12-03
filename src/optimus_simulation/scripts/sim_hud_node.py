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

"""PyQt5 always-on-top arcade scoreboard HUD for Optimus Gazebo simulation."""

import math
import random
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Optional

from PyQt5 import QtCore, QtGui, QtWidgets
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, Int32
from std_srvs.srv import Trigger


class SimHudNode(Node):
    """ROS 2 subscriber & reset client backing the PyQt5 arcade scoreboard."""

    def __init__(self) -> None:
        """Initialize HUD parameters, evaluation subscriptions, and reset client."""
        super().__init__('sim_hud_node')

        self.declare_parameter('task', 1)
        self.declare_parameter('robot_name', 'optimus')
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_z', 0.01)
        self.declare_parameter('spawn_yaw', 0.0)

        self.task = int(self.get_parameter('task').value)
        self.robot_name = str(self.get_parameter('robot_name').value)
        self.spawn_x = float(self.get_parameter('spawn_x').value)
        self.spawn_y = float(self.get_parameter('spawn_y').value)
        self.spawn_z = float(self.get_parameter('spawn_z').value)
        self.spawn_yaw = float(self.get_parameter('spawn_yaw').value)

        self.elapsed_time_s = 0.0
        self.best_time_s: Optional[float] = None
        self.tape_touches = 0
        self.center_tape_touches = 0
        self.obstacle_collisions = 0
        self.finished = False
        self.min_tape_clearance: Optional[float] = None
        self.min_obstacle_clearance: Optional[float] = None
        self._resetting = False

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(Float64, '/eval/elapsed_time', self._elapsed_cb, qos)
        self.create_subscription(Int32, '/eval/tape_touches', self._tape_cb, qos)
        self.create_subscription(Int32, '/eval/center_tape_touches', self._center_cb, qos)
        self.create_subscription(Int32, '/eval/obstacle_collisions', self._obs_cb, qos)
        self.create_subscription(Bool, '/eval/finished', self._finished_cb, qos)
        self.create_subscription(Float64, '/eval/min_tape_clearance', self._tape_clr_cb, qos)
        self.create_subscription(
            Float64, '/eval/min_obstacle_clearance', self._obs_clr_cb, qos
        )

        self._reset_client = self.create_client(Trigger, '/eval/reset')

    def _elapsed_cb(self, msg: Float64) -> None:
        if not self._resetting:
            self.elapsed_time_s = float(msg.data)

    def _tape_cb(self, msg: Int32) -> None:
        if not self._resetting:
            self.tape_touches = int(msg.data)

    def _center_cb(self, msg: Int32) -> None:
        if not self._resetting:
            self.center_tape_touches = int(msg.data)

    def _obs_cb(self, msg: Int32) -> None:
        if not self._resetting:
            self.obstacle_collisions = int(msg.data)

    def _finished_cb(self, msg: Bool) -> None:
        if self._resetting:
            return
        was_finished = self.finished
        self.finished = bool(msg.data)
        if self.finished and not was_finished:
            if self.best_time_s is None or self.elapsed_time_s < self.best_time_s:
                self.best_time_s = self.elapsed_time_s

    def _tape_clr_cb(self, msg: Float64) -> None:
        if not self._resetting:
            self.min_tape_clearance = float(msg.data)

    def _obs_clr_cb(self, msg: Float64) -> None:
        if not self._resetting:
            self.min_obstacle_clearance = float(msg.data)

    def trigger_reset(self) -> None:
        """Teleport Optimus to start first, then reset evaluator counters."""
        self._resetting = True
        self.elapsed_time_s = 0.0
        self.tape_touches = 0
        self.center_tape_touches = 0
        self.obstacle_collisions = 0
        self.finished = False
        self.min_tape_clearance = None
        self.min_obstacle_clearance = None

        threading.Thread(target=self._reset_sequence, daemon=True).start()

    def _reset_sequence(self) -> None:
        """Run teleport before /eval/reset and await completion to prevent flicker."""
        try:
            self._teleport_to_start()
            if self._reset_client.service_is_ready():
                future = self._reset_client.call_async(Trigger.Request())
                deadline = time.monotonic() + 1.5
                while not future.done() and time.monotonic() < deadline:
                    time.sleep(0.02)
            else:
                self.get_logger().warn('/eval/reset service not ready yet.')
            time.sleep(0.15)
        finally:
            self._resetting = False

    def _teleport_to_start(self) -> None:
        """Call Gazebo Fortress set_pose service asynchronously to snap robot to start."""
        world_name = f'task{self.task}_world'
        qz = math.sin(0.5 * self.spawn_yaw)
        qw = math.cos(0.5 * self.spawn_yaw)
        pose_req = (
            f'name: "{self.robot_name}", '
            f'position: {{x: {self.spawn_x}, y: {self.spawn_y}, z: {self.spawn_z}}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {qz}, w: {qw}}}'
        )

        if shutil.which('ign') is not None:
            cmd = [
                'ign', 'service',
                '-s', f'/world/{world_name}/set_pose',
                '--reqtype', 'ignition.msgs.Pose',
                '--reptype', 'ignition.msgs.Boolean',
                '--timeout', '1500',
                '--req', pose_req,
            ]
        elif shutil.which('gz') is not None:
            cmd = [
                'gz', 'service',
                '-s', f'/world/{world_name}/set_pose',
                '--reqtype', 'gz.msgs.Pose',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '1500',
                '--req', pose_req,
            ]
        else:
            self.get_logger().warn(
                'Neither ign nor gz CLI found; reset evaluator counters only.'
            )
            return

        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=3.0)
            if res.returncode != 0:
                self.get_logger().warn(f'Teleport failed: {res.stderr.strip()}')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Teleport exception: {exc}')


class ArcadeHudWindow(QtWidgets.QWidget):
    """Draggable always-on-top dark-mode arcade scoreboard widget."""

    def __init__(self, node: SimHudNode) -> None:
        """Build the PyQt5 HUD layout and start the ROS spin/UI refresh timer."""
        super().__init__()
        self._node = node
        self._drag_offset: Optional[QtCore.QPoint] = None
        self._was_finished = False
        self._confetti: list = []

        self.setWindowTitle('Optimus Arcade HUD')
        self.setWindowFlags(
            QtCore.Qt.WindowStaysOnTopHint
            | QtCore.Qt.FramelessWindowHint
            | QtCore.Qt.Tool
        )
        self.setAttribute(QtCore.Qt.WA_TranslucentBackground, False)
        self.setFixedWidth(290)

        self._build_ui()
        self._position_top_right()

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self._on_tick)
        self._timer.start(30)

    def _build_ui(self) -> None:
        """Create dark-mode labels, clearance indicators, and Reset button."""
        self.setStyleSheet(
            'QWidget { background-color: #131722; color: #E5E9F0; '
            'font-family: "DejaVu Sans", sans-serif; border-radius: 8px; }'
            'QLabel#Title { font-size: 13px; font-weight: 700; color: #88C0D0; }'
            'QLabel#Timer { font-family: "DejaVu Sans Mono", monospace; '
            'font-size: 30px; font-weight: 700; color: #ECEFF4; }'
            'QLabel#Best { font-family: "DejaVu Sans Mono", monospace; '
            'font-size: 12px; color: #A3BE8C; }'
            'QLabel.MetricKey { font-size: 12px; color: #9AA5B8; }'
            'QLabel.MetricVal { font-family: "DejaVu Sans Mono", monospace; '
            'font-size: 13px; font-weight: 700; }'
            'QPushButton#ResetBtn { background-color: #2E3440; color: #ECEFF4; '
            'border: 1px solid #4C566A; border-radius: 6px; padding: 8px; '
            'font-size: 12px; font-weight: 700; }'
            'QPushButton#ResetBtn:hover { background-color: #3B4252; '
            'border-color: #88C0D0; }'
            'QPushButton#ResetBtn:pressed { background-color: #434C5E; }'
        )

        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(8)

        # Header row: Task label + status pill
        header = QtWidgets.QHBoxLayout()
        self._title_lbl = QtWidgets.QLabel(f'OPTIMUS · TASK {self._node.task}')
        self._title_lbl.setObjectName('Title')
        self._status_lbl = QtWidgets.QLabel('READY')
        self._status_lbl.setAlignment(QtCore.Qt.AlignCenter)
        self._status_lbl.setFixedWidth(86)
        header.addWidget(self._title_lbl)
        header.addStretch()
        header.addWidget(self._status_lbl)
        root.addLayout(header)

        # Timer + Personal Best
        self._timer_lbl = QtWidgets.QLabel('00.00 s')
        self._timer_lbl.setObjectName('Timer')
        self._timer_lbl.setAlignment(QtCore.Qt.AlignCenter)
        root.addWidget(self._timer_lbl)

        self._best_lbl = QtWidgets.QLabel('BEST: --.-- s')
        self._best_lbl.setObjectName('Best')
        self._best_lbl.setAlignment(QtCore.Qt.AlignCenter)
        root.addWidget(self._best_lbl)

        sep = QtWidgets.QFrame()
        sep.setFrameShape(QtWidgets.QFrame.HLine)
        sep.setStyleSheet('background-color: #2A3142; max-height: 1px;')
        root.addWidget(sep)

        # Score grid
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(5)

        self._tape_val = self._add_metric_row(grid, 0, 'Outer Tape Touches')
        self._center_val = self._add_metric_row(grid, 1, 'Center Tape Crosses')
        self._obs_val = self._add_metric_row(grid, 2, 'Obstacle Collisions')
        self._tape_clr_val = self._add_metric_row(grid, 3, 'Tape Clearance')
        self._obs_clr_val = self._add_metric_row(grid, 4, 'Obstacle Clearance')
        root.addLayout(grid)

        if self._node.task == 1:
            self._center_val.setText('N/A')
            self._obs_val.setText('N/A')
            self._obs_clr_val.setText('N/A')

        # Reset button
        self._reset_btn = QtWidgets.QPushButton('RESET RUN  (Teleport + Zero)')
        self._reset_btn.setObjectName('ResetBtn')
        self._reset_btn.setCursor(QtCore.Qt.PointingHandCursor)
        self._reset_btn.clicked.connect(self._on_reset_clicked)
        root.addWidget(self._reset_btn)

        self._refresh_labels()

    def _add_metric_row(
        self, grid: QtWidgets.QGridLayout, row: int, label_text: str
    ) -> QtWidgets.QLabel:
        """Add one label/value row to the scoreboard grid."""
        key_lbl = QtWidgets.QLabel(label_text)
        key_lbl.setProperty('class', 'MetricKey')
        val_lbl = QtWidgets.QLabel('0')
        val_lbl.setProperty('class', 'MetricVal')
        val_lbl.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
        grid.addWidget(key_lbl, row, 0)
        grid.addWidget(val_lbl, row, 1)
        return val_lbl

    def _position_top_right(self) -> None:
        """Place HUD at the top-right corner of the primary screen."""
        screen = QtWidgets.QApplication.primaryScreen()
        if screen is not None:
            geo = screen.availableGeometry()
            self.move(geo.right() - self.width() - 24, geo.top() + 48)

    def _on_reset_clicked(self) -> None:
        """Handle Reset button click."""
        self._was_finished = False
        self._confetti.clear()
        self._node.trigger_reset()
        self._refresh_labels()
        self.update()

    def _on_tick(self) -> None:
        """Pump ROS callbacks without blocking Qt and refresh HUD values."""
        if not rclpy.ok():
            self.close()
            return
        for _ in range(10):
            rclpy.spin_once(self._node, timeout_sec=0.0)
        if self._node.finished and not self._was_finished:
            self._spawn_confetti()
        self._was_finished = self._node.finished
        self._step_confetti()
        self._refresh_labels()

    def _spawn_confetti(self) -> None:
        """Spawn a burst of celebratory confetti particles on finish."""
        colors = ['#88C0D0', '#A3BE8C', '#EBCB8B', '#BF616A', '#B48EAD', '#D08770']
        w = max(self.width(), 200)
        self._confetti = [
            {
                'x': random.uniform(20.0, w - 20.0),
                'y': random.uniform(10.0, 50.0),
                'vx': random.uniform(-2.5, 2.5),
                'vy': random.uniform(-3.5, 0.5),
                'size': random.uniform(4.0, 7.0),
                'color': QtGui.QColor(random.choice(colors)),
                'life': random.randint(35, 60),
            }
            for _ in range(42)
        ]

    def _step_confetti(self) -> None:
        """Advance confetti physics and schedule repaint if active."""
        if not self._confetti:
            return
        alive = []
        for p in self._confetti:
            p['x'] += p['vx']
            p['y'] += p['vy']
            p['vy'] += 0.22
            p['life'] -= 1
            if p['life'] > 0 and p['y'] < self.height() + 10:
                alive.append(p)
        self._confetti = alive
        self.update()

    def paintEvent(self, event: QtGui.QPaintEvent) -> None:
        """Draw widget background and active confetti particles."""
        super().paintEvent(event)
        if not self._confetti:
            return
        painter = QtGui.QPainter(self)
        painter.setRenderHint(QtGui.QPainter.Antialiasing)
        for p in self._confetti:
            painter.setBrush(p['color'])
            painter.setPen(QtCore.Qt.NoPen)
            painter.drawRect(
                QtCore.QRectF(p['x'], p['y'], p['size'], p['size'] * 0.65)
            )
        painter.end()

    def _refresh_labels(self) -> None:
        """Update scoreboard widgets from latest evaluator state."""
        n = self._node
        self._timer_lbl.setText(f'{n.elapsed_time_s:05.2f} s')

        if n.best_time_s is not None:
            self._best_lbl.setText(f'BEST: {n.best_time_s:05.2f} s')

        if n.finished:
            self._status_lbl.setText('FINISHED')
            self._status_lbl.setStyleSheet(
                'background-color: #2E5A36; color: #A3BE8C; '
                'border-radius: 4px; padding: 2px 6px; font-size: 11px; font-weight: 700;'
            )
        elif n.elapsed_time_s > 0.0:
            self._status_lbl.setText('RACING')
            self._status_lbl.setStyleSheet(
                'background-color: #224B6E; color: #88C0D0; '
                'border-radius: 4px; padding: 2px 6px; font-size: 11px; font-weight: 700;'
            )
        else:
            self._status_lbl.setText('READY')
            self._status_lbl.setStyleSheet(
                'background-color: #2E3440; color: #D8DEE9; '
                'border-radius: 4px; padding: 2px 6px; font-size: 11px; font-weight: 700;'
            )

        penalty = n.tape_touches // 3
        self._tape_val.setText(f'{n.tape_touches} (-{penalty})')
        tape_color = '#BF616A' if n.tape_touches > 0 else '#A3BE8C'
        self._tape_val.setStyleSheet(f'color: {tape_color};')

        if n.min_tape_clearance is not None and math.isfinite(n.min_tape_clearance):
            self._tape_clr_val.setText(f'{n.min_tape_clearance * 100.0:+.1f} cm')
        else:
            self._tape_clr_val.setText('-- cm')

        if n.task == 2:
            self._center_val.setText(str(n.center_tape_touches))
            self._obs_val.setText(str(n.obstacle_collisions))
            obs_color = '#BF616A' if n.obstacle_collisions > 0 else '#A3BE8C'
            self._obs_val.setStyleSheet(f'color: {obs_color};')
            if (
                n.min_obstacle_clearance is not None
                and math.isfinite(n.min_obstacle_clearance)
            ):
                self._obs_clr_val.setText(f'{n.min_obstacle_clearance * 100.0:+.1f} cm')
            else:
                self._obs_clr_val.setText('-- cm')

    def mousePressEvent(self, event: QtGui.QMouseEvent) -> None:
        """Allow dragging the frameless HUD anywhere on screen."""
        if event.button() == QtCore.Qt.LeftButton:
            self._drag_offset = event.globalPos() - self.frameGeometry().topLeft()
            event.accept()

    def mouseMoveEvent(self, event: QtGui.QMouseEvent) -> None:
        """Move window while dragging."""
        if self._drag_offset is not None and (event.buttons() & QtCore.Qt.LeftButton):
            self.move(event.globalPos() - self._drag_offset)
            event.accept()

    def mouseReleaseEvent(self, event: QtGui.QMouseEvent) -> None:
        """End drag gesture."""
        self._drag_offset = None
        super().mouseReleaseEvent(event)


def main(args=None) -> None:
    """Entry point for sim_hud_node."""
    rclpy.init(args=args)
    app = QtWidgets.QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    node = SimHudNode()
    window = ArcadeHudWindow(node)
    window.show()

    try:
        app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
