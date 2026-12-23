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

"""Unit tests for the speed profile loader."""

import os

from optimus_bringup.profiles import parse_profile, profile_path, VALID_PROFILES
import pytest
from rcl_interfaces.msg import ParameterType
import yaml

PROFILE_DIR = os.path.join(os.path.dirname(__file__), '..', 'config', 'profiles')


def test_parse_profile_types_and_node_names() -> None:
    """Values keep their YAML type and node names get a leading slash."""
    out = parse_profile({
        'behavior_planner_node': {'ros__parameters': {'target_speed': 1.4}},
        '/motion_controller_node': {'ros__parameters': {
            'v_max': 2, 'enabled': True, 'mode': 'fast'}},
    })
    assert set(out) == {'/behavior_planner_node', '/motion_controller_node'}
    (speed,) = out['/behavior_planner_node']
    assert speed.name == 'target_speed'
    assert speed.value.type == ParameterType.PARAMETER_DOUBLE
    assert speed.value.double_value == pytest.approx(1.4)
    types = {p.name: p.value.type for p in out['/motion_controller_node']}
    assert types == {
        'v_max': ParameterType.PARAMETER_INTEGER,
        'enabled': ParameterType.PARAMETER_BOOL,
        'mode': ParameterType.PARAMETER_STRING,
    }


@pytest.mark.parametrize('profile', VALID_PROFILES)
def test_shipped_profiles_target_planner_and_controller(profile: str) -> None:
    """Every shipped profile parses and only targets nodes supervisor_node manages."""
    with open(os.path.join(PROFILE_DIR, f'{profile}.yaml'), encoding='utf-8') as f:
        out = parse_profile(yaml.safe_load(f))
    assert out
    assert set(out) <= {'/behavior_planner_node', '/motion_controller_node'}


def test_unknown_profile_is_rejected() -> None:
    """Names outside safe / fast / turbo never reach the file system."""
    with pytest.raises(ValueError):
        profile_path('../../etc/passwd')
