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

"""Speed profiles (safe / fast / turbo): load a preset as SetParameters requests."""

import os
from typing import Dict, List

from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
import yaml

VALID_PROFILES = ('safe', 'fast', 'turbo')


def profile_path(profile: str) -> str:
    """Return the installed YAML file of a profile."""
    if profile not in VALID_PROFILES:
        raise ValueError(f"Unknown profile '{profile}'; use one of {', '.join(VALID_PROFILES)}")
    return os.path.join(
        get_package_share_directory('optimus_bringup'), 'config', 'profiles', f'{profile}.yaml')


def to_parameter(name: str, value) -> Parameter:
    """Convert one YAML value to an rcl_interfaces Parameter."""
    pv = ParameterValue()
    if isinstance(value, bool):
        pv.type = ParameterType.PARAMETER_BOOL
        pv.bool_value = value
    elif isinstance(value, int):
        pv.type = ParameterType.PARAMETER_INTEGER
        pv.integer_value = value
    elif isinstance(value, float):
        pv.type = ParameterType.PARAMETER_DOUBLE
        pv.double_value = value
    else:
        pv.type = ParameterType.PARAMETER_STRING
        pv.string_value = str(value)
    return Parameter(name=str(name), value=pv)


def parse_profile(data: dict) -> Dict[str, List[Parameter]]:
    """Turn a parsed profile YAML into Parameter lists keyed by node name (/node)."""
    out: Dict[str, List[Parameter]] = {}
    for node_key, section in (data or {}).items():
        if not isinstance(section, dict):
            continue
        params = [
            to_parameter(name, value)
            for name, value in section.get('ros__parameters', {}).items()
        ]
        fqn = node_key if str(node_key).startswith('/') else f'/{node_key}'
        out[fqn] = params
    return out


def load_profile(profile: str) -> Dict[str, List[Parameter]]:
    """Load an installed profile as Parameter lists keyed by node name."""
    with open(profile_path(profile), 'r', encoding='utf-8') as f:
        return parse_profile(yaml.safe_load(f))
