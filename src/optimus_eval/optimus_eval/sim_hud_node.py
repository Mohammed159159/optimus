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

"""PyQt5 always-on-top arcade scoreboard HUD, shared by simulation and hardware."""

import math
import random
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import List, Optional, Tuple

from optimus_eval.hud_base import (
    add_metric_row,
    apply_status_pill,
    HUD_COLOR_GREEN,
    HUD_COLOR_RED,
    HUD_COLOR_YELLOW,
    HUD_STYLESHEET,
    launch_rviz_layout,
    list_rviz_layouts,
    make_divider,
)
from PyQt5 import QtCore, QtGui, QtWidgets
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, Int32, String
from std_srvs.srv import Trigger


class SimHudNode(Node):
    """
    ROS 2 subscriber & reset client backing the PyQt5 arcade scoreboard.

    HwHudNode overrides the data sources and metric rows for the physical robot.
    """

    HARDWARE = False
    METRIC_LABELS: Tuple[str, ...] = (
        'Outer Tape Touches',
        'Center Tape Crosses',
        'Obstacle Collisions',
        'Tape Clearance',
        'Obstacle Clearance',
    )

    def __init__(self, node_name: str = 'sim_hud_node') -> None:
        """Initialize HUD parameters, data subscriptions, and mission clients."""
        super().__init__(node_name)

        self.declare_parameter('task', 1)
        self.declare_parameter('profile', 'safe')
        self.declare_parameter('robot_name', 'optimus')
        self.declare_parameter('spawn_x', 0.0)
        self.declare_parameter('spawn_y', 0.0)
        self.declare_parameter('spawn_z', 0.01)
        self.declare_parameter('spawn_yaw', 0.0)

        self.task = int(self.get_parameter('task').value)
        self.profile = str(self.get_parameter('profile').value)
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

        self._create_data_subscriptions()

        self._reset_client = self.create_client(Trigger, '/eval/reset')
        self._supervisor_reset_client = self.create_client(Trigger, '/optimus/reset_run')
        self._sim_reset_client = self.create_client(Trigger, '/sim/reset_pose')
        self._start_client = self.create_client(Trigger, '/mission/start')
        self._stop_client = self.create_client(Trigger, '/mission/stop')
        # supervisor_node owns the profiles: the HUD sends a name and shows the
        # profile it reports, so no profile files are needed on this machine.
        self._profile_client = self.create_client(
            SetParameters, '/supervisor_node/set_parameters')
        self.create_subscription(
            String,
            '/optimus/profile',
            self._profile_cb,
            QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            ),
        )

    def _create_data_subscriptions(self) -> None:
        """Subscribe to the ground-truth evaluator scores."""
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

    def status(self) -> Tuple[str, str]:
        """Return the status pill text and tone."""
        if self.finished:
            return 'FINISHED', 'ok'
        if self.elapsed_time_s > 0.0:
            return 'RACING', 'active'
        return 'READY', 'idle'

    def message(self) -> str:
        """Return the operator hint line (empty hides it)."""
        return ''

    def metrics(self) -> List[Tuple[str, str]]:
        """Return (text, color) for each METRIC_LABELS row; empty color keeps the default."""
        def count(value: int) -> str:
            return HUD_COLOR_RED if value > 0 else HUD_COLOR_GREEN

        def clearance(value: Optional[float]) -> str:
            if value is None or not math.isfinite(value):
                return '-- cm'
            return f'{value * 100.0:+.1f} cm'

        two_lane = self.task == 2
        return [
            (f'{self.tape_touches} (-{self.tape_touches // 3})', count(self.tape_touches)),
            (str(self.center_tape_touches) if two_lane else 'N/A', ''),
            (str(self.obstacle_collisions), count(self.obstacle_collisions))
            if two_lane else ('N/A', ''),
            (clearance(self.min_tape_clearance), ''),
            (clearance(self.min_obstacle_clearance) if two_lane else 'N/A', ''),
        ]

    def trigger_start(self) -> None:
        """Call /mission/start asynchronously."""
        if self._start_client.service_is_ready():
            self._start_client.call_async(Trigger.Request())
        else:
            self.get_logger().warn('/mission/start service not ready yet.')

    def trigger_stop(self) -> None:
        """Call /mission/stop asynchronously."""
        if self._stop_client.service_is_ready():
            self._stop_client.call_async(Trigger.Request())
        else:
            self.get_logger().warn('/mission/stop service not ready yet.')

    def trigger_profile(self, profile: str) -> None:
        """Ask supervisor_node to switch the speed profile (safe / fast / turbo)."""
        if not self._profile_client.service_is_ready():
            self.get_logger().warn('supervisor_node not running: profile not changed.')
            return
        value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=profile)
        future = self._profile_client.call_async(
            SetParameters.Request(parameters=[Parameter(name='profile', value=value)]))
        future.add_done_callback(lambda fut: self._profile_done(profile, fut))

    def _profile_done(self, profile: str, future) -> None:
        if future.exception() is not None:
            self.get_logger().warn(f'Profile {profile} failed: {future.exception()}')
            return
        result = future.result().results[0]
        if result.successful:
            self.get_logger().info(f'Speed profile -> {profile}')
        else:
            self.get_logger().warn(f'Profile {profile} not applied: {result.reason}')

    def _profile_cb(self, msg: String) -> None:
        self.profile = msg.data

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
        """Clear the scoreboard and run the shared reset sequence."""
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
        """Call shared /optimus/reset_run service, with local fallback if standalone."""
        try:
            if self._supervisor_reset_client.wait_for_service(timeout_sec=0.25):
                future = self._supervisor_reset_client.call_async(Trigger.Request())
                deadline = time.monotonic() + 5.0
                while not future.done() and time.monotonic() < deadline:
                    time.sleep(0.02)
                if not future.done():
                    self.get_logger().warn('/optimus/reset_run timed out.')
            else:
                self.get_logger().warn(
                    '/optimus/reset_run unavailable (standalone sim.launch.py?); '
                    'falling back to Gazebo teleport + /eval/reset.'
                )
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
        """Reset pose via /sim/reset_pose (MuJoCo) or Gazebo Harmonic set_pose CLI."""
        if self._sim_reset_client.wait_for_service(timeout_sec=0.2):
            future = self._sim_reset_client.call_async(Trigger.Request())
            deadline = time.monotonic() + 1.5
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if not future.done():
                self.get_logger().warn('/sim/reset_pose timed out.')
            else:
                exc = future.exception()
                if exc is not None:
                    self.get_logger().warn(f'/sim/reset_pose failed: {exc}')
                else:
                    res = future.result()
                    if res is not None and not res.success:
                        self.get_logger().warn(
                            f'/sim/reset_pose returned failure: {res.message}'
                        )
            return

        world_name = f'task{self.task}_world'
        qz = math.sin(0.5 * self.spawn_yaw)
        qw = math.cos(0.5 * self.spawn_yaw)
        pose_req = (
            f'name: "{self.robot_name}", '
            f'position: {{x: {self.spawn_x}, y: {self.spawn_y}, z: {self.spawn_z}}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {qz}, w: {qw}}}'
        )

        if shutil.which('gz') is not None:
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
                'gz CLI not found; reset evaluator counters only.'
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
        self.setStyleSheet(HUD_STYLESHEET)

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

        root.addWidget(make_divider())

        # Metric grid
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(5)

        self._metric_vals = [
            add_metric_row(grid, row, label)
            for row, label in enumerate(self._node.METRIC_LABELS)
        ]
        root.addLayout(grid)

        self._message_lbl = QtWidgets.QLabel('')
        self._message_lbl.setWordWrap(True)
        self._message_lbl.setMinimumHeight(48)
        self._message_lbl.setStyleSheet(f'color: {HUD_COLOR_YELLOW}; font-size: 11px;')
        self._message_lbl.setVisible(self._node.HARDWARE)
        root.addWidget(self._message_lbl)

        # Mission controls: Start / Stop / Reset
        ctrl_row = QtWidgets.QHBoxLayout()
        ctrl_row.setSpacing(6)
        self._start_btn = QtWidgets.QPushButton('START')
        self._start_btn.setObjectName('StartBtn')
        self._start_btn.setCursor(QtCore.Qt.PointingHandCursor)
        self._start_btn.clicked.connect(self._on_start_clicked)
        ctrl_row.addWidget(self._start_btn)

        self._stop_btn = QtWidgets.QPushButton('STOP')
        self._stop_btn.setObjectName('StopBtn')
        self._stop_btn.setCursor(QtCore.Qt.PointingHandCursor)
        self._stop_btn.clicked.connect(self._on_stop_clicked)
        ctrl_row.addWidget(self._stop_btn)

        self._reset_btn = QtWidgets.QPushButton('RESET')
        self._reset_btn.setObjectName('ResetBtn')
        self._reset_btn.setCursor(QtCore.Qt.PointingHandCursor)
        self._reset_btn.clicked.connect(self._on_reset_clicked)
        ctrl_row.addWidget(self._reset_btn)
        root.addLayout(ctrl_row)

        # Speed profile toggles: safe / fast / turbo
        self._profile_btns = {}
        prof_row = QtWidgets.QHBoxLayout()
        prof_row.setSpacing(6)
        for prof in ('safe', 'fast', 'turbo'):
            btn = QtWidgets.QPushButton(prof.upper())
            btn.setObjectName('ProfileBtn')
            btn.setCheckable(True)
            btn.setChecked(prof == self._node.profile)
            btn.setCursor(QtCore.Qt.PointingHandCursor)
            btn.clicked.connect(lambda _chk, p=prof: self._on_profile_clicked(p))
            self._profile_btns[prof] = btn
            prof_row.addWidget(btn)
        root.addLayout(prof_row)

        # RViz layout launcher
        util_row = QtWidgets.QHBoxLayout()
        util_row.setSpacing(6)
        self._rviz_combo = QtWidgets.QComboBox()
        self._rviz_combo.setObjectName('RvizCombo')
        for name, path in list_rviz_layouts():
            self._rviz_combo.addItem(name, path)
        e2e_idx = self._rviz_combo.findText('e2e_debug.rviz')
        if e2e_idx >= 0:
            self._rviz_combo.setCurrentIndex(e2e_idx)
        util_row.addWidget(self._rviz_combo, 1)

        self._rviz_btn = QtWidgets.QPushButton('RVIZ')
        self._rviz_btn.setObjectName('ActionBtn')
        self._rviz_btn.setCursor(QtCore.Qt.PointingHandCursor)
        self._rviz_btn.setEnabled(self._rviz_combo.count() > 0)
        self._rviz_btn.clicked.connect(self._on_rviz_clicked)
        util_row.addWidget(self._rviz_btn)
        root.addLayout(util_row)

        self._refresh_labels()

    def _position_top_right(self) -> None:
        """Place HUD at the top-right corner of the primary screen."""
        screen = QtWidgets.QApplication.primaryScreen()
        if screen is not None:
            geo = screen.availableGeometry()
            self.move(geo.right() - self.width() - 24, geo.top() + 48)

    def _on_start_clicked(self) -> None:
        """Handle Start button click."""
        self._node.trigger_start()

    def _on_stop_clicked(self) -> None:
        """Handle Stop button click."""
        self._node.trigger_stop()

    def _on_profile_clicked(self, profile: str) -> None:
        """Ask for a profile; the buttons then follow what supervisor_node reports."""
        self._sync_profile_buttons()
        self._node.trigger_profile(profile)

    def _sync_profile_buttons(self) -> None:
        for name, btn in self._profile_btns.items():
            btn.setChecked(name == self._node.profile)

    def _on_rviz_clicked(self) -> None:
        """Open the selected RViz2 layout on the clock the stack is using."""
        path = self._rviz_combo.currentData()
        if path:
            launch_rviz_layout(str(path), use_sim_time=not self._node.HARDWARE)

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
        """Update scoreboard widgets from the latest node state."""
        n = self._node
        self._title_lbl.setText(f'OPTIMUS · TASK {n.task}')
        self._timer_lbl.setText(f'{n.elapsed_time_s:05.2f} s')

        if n.best_time_s is not None:
            self._best_lbl.setText(f'BEST: {n.best_time_s:05.2f} s')

        apply_status_pill(self._status_lbl, *n.status())
        for label, (text, color) in zip(self._metric_vals, n.metrics()):
            label.setText(text)
            label.setStyleSheet(f'color: {color};' if color else '')
        self._message_lbl.setText(n.message())
        self._sync_profile_buttons()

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


def run_hud(node_class, args=None) -> None:
    """Run the arcade window on top of the given HUD node."""
    rclpy.init(args=args)
    app = QtWidgets.QApplication(sys.argv)
    signal.signal(signal.SIGINT, lambda *_: app.quit())

    node = node_class()
    window = ArcadeHudWindow(node)
    window.show()

    try:
        app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None) -> None:
    """Run sim_hud_node."""
    run_hud(SimHudNode, args)


if __name__ == '__main__':
    main()
