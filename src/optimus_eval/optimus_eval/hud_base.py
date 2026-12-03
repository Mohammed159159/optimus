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

from typing import Tuple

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
    'border: 1px solid #4C566A; border-radius: 6px; padding: 8px; '
    'font-size: 12px; font-weight: 700; }'
    'QPushButton#ResetBtn:hover { background-color: #3B4252; '
    'border-color: #88C0D0; }'
    'QPushButton#ResetBtn:pressed { background-color: #434C5E; }'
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
