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

"""Shared PyQt5 widgets, Nord color palette, and helpers for Optimus HUDs."""

import glob
import os
import subprocess
from typing import List, Tuple

from ament_index_python.packages import get_package_share_directory
from PyQt5 import QtCore, QtWidgets

HUD_COLOR_GREEN = '#A3BE8C'
HUD_COLOR_RED = '#BF616A'
HUD_COLOR_CYAN = '#88C0D0'
HUD_COLOR_YELLOW = '#EBCB8B'

HUD_STYLESHEET = (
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
    'border: 1px solid #4C566A; border-radius: 6px; padding: 6px 8px; '
    'font-size: 11px; font-weight: 700; }'
    'QPushButton#ResetBtn:hover { background-color: #3B4252; '
    'border-color: #88C0D0; }'
    'QPushButton#ResetBtn:pressed { background-color: #434C5E; }'
    'QPushButton#StartBtn { background-color: #2E5A36; color: #ECEFF4; '
    'border: 1px solid #4A8B56; border-radius: 6px; padding: 6px 8px; '
    'font-size: 11px; font-weight: 700; }'
    'QPushButton#StartBtn:hover { background-color: #386E42; }'
    'QPushButton#StopBtn { background-color: #5C282D; color: #ECEFF4; '
    'border: 1px solid #8F3E46; border-radius: 6px; padding: 6px 8px; '
    'font-size: 11px; font-weight: 700; }'
    'QPushButton#StopBtn:hover { background-color: #723238; }'
    'QPushButton#ActionBtn { background-color: #232938; color: #D8DEE9; '
    'border: 1px solid #3B4252; border-radius: 5px; padding: 5px 7px; '
    'font-size: 10px; font-weight: 700; }'
    'QPushButton#ActionBtn:hover { background-color: #2E3440; border-color: #88C0D0; }'
    'QPushButton#ProfileBtn { background-color: #232938; color: #9AA5B8; '
    'border: 1px solid #3B4252; border-radius: 5px; padding: 4px 6px; '
    'font-size: 10px; font-weight: 700; }'
    'QPushButton#ProfileBtn:checked { background-color: #224B6E; color: #ECEFF4; '
    'border-color: #88C0D0; }'
    'QComboBox#RvizCombo { background-color: #232938; color: #E5E9F0; '
    'border: 1px solid #3B4252; border-radius: 5px; padding: 4px 6px; '
    'font-size: 10px; }'
)

STATUS_PILL_STYLES = {
    'ok': (
        'background-color: #2E5A36; color: #A3BE8C; '
        'border-radius: 4px; padding: 2px 6px; font-size: 11px; font-weight: 700;'
    ),
    'active': (
        'background-color: #224B6E; color: #88C0D0; '
        'border-radius: 4px; padding: 2px 6px; font-size: 11px; font-weight: 700;'
    ),
    'idle': (
        'background-color: #2E3440; color: #D8DEE9; '
        'border-radius: 4px; padding: 2px 6px; font-size: 11px; font-weight: 700;'
    ),
    'warn': (
        'background-color: #5E4B23; color: #EBCB8B; '
        'border-radius: 4px; padding: 2px 6px; font-size: 11px; font-weight: 700;'
    ),
    'error': (
        'background-color: #5C282D; color: #BF616A; '
        'border-radius: 4px; padding: 2px 6px; font-size: 11px; font-weight: 700;'
    ),
}


def add_metric_row(
    grid: QtWidgets.QGridLayout,
    row: int,
    label_text: str,
    initial_value: str = '0',
) -> QtWidgets.QLabel:
    """Create and attach one key/value row to a HUD scoreboard grid."""
    key_lbl = QtWidgets.QLabel(label_text)
    key_lbl.setProperty('class', 'MetricKey')
    val_lbl = QtWidgets.QLabel(initial_value)
    val_lbl.setProperty('class', 'MetricVal')
    val_lbl.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
    grid.addWidget(key_lbl, row, 0)
    grid.addWidget(val_lbl, row, 1)
    return val_lbl


def apply_status_pill(label: QtWidgets.QLabel, text: str, tone: str) -> None:
    """Set status pill text and color styling by tone key."""
    label.setText(text)
    label.setStyleSheet(STATUS_PILL_STYLES.get(tone, STATUS_PILL_STYLES['idle']))


def make_divider() -> QtWidgets.QFrame:
    """Return a thin horizontal divider matching the dark HUD theme."""
    sep = QtWidgets.QFrame()
    sep.setFrameShape(QtWidgets.QFrame.HLine)
    sep.setStyleSheet('background-color: #2A3142; max-height: 1px;')
    return sep


def metric_row_pair(
    grid: QtWidgets.QGridLayout, row: int, label_text: str, initial_value: str = '0'
) -> Tuple[QtWidgets.QLabel, QtWidgets.QLabel]:
    """Return both key and value QLabels when callers need to restyle keys too."""
    key_lbl = QtWidgets.QLabel(label_text)
    key_lbl.setProperty('class', 'MetricKey')
    val_lbl = QtWidgets.QLabel(initial_value)
    val_lbl.setProperty('class', 'MetricVal')
    val_lbl.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
    grid.addWidget(key_lbl, row, 0)
    grid.addWidget(val_lbl, row, 1)
    return key_lbl, val_lbl


def list_rviz_layouts() -> List[Tuple[str, str]]:
    """Return sorted (filename, full_path) pairs from optimus_eval/rviz."""
    try:
        rviz_dir = os.path.join(get_package_share_directory('optimus_eval'), 'rviz')
    except Exception:
        return []
    paths = sorted(glob.glob(os.path.join(rviz_dir, '*.rviz')))
    return [(os.path.basename(p), p) for p in paths]


def launch_rviz_layout(config_path: str, use_sim_time: bool) -> None:
    """Spawn rviz2 in a detached session for the chosen layout."""
    if not config_path or not os.path.isfile(config_path):
        return
    stem = os.path.splitext(os.path.basename(config_path))[0]
    clean_stem = ''.join(ch if ch.isalnum() else '_' for ch in stem).strip('_') or 'view'
    while '__' in clean_stem:
        clean_stem = clean_stem.replace('__', '_')
    node_name = f'rviz_{clean_stem}_{os.getpid()}'
    sim_arg = 'true' if use_sim_time else 'false'
    subprocess.Popen(
        [
            'rviz2', '-d', config_path,
            '--ros-args', '-p', f'use_sim_time:={sim_arg}',
            '-r', f'__node:={node_name}',
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
