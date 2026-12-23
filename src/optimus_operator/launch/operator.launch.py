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
Watch and control the robot from an operator PC: arcade HUD and RViz.

Run this on a PC with a screen, on the same network, ROS_DOMAIN_ID and RMW as the
robot running hw_bringup.launch.py. RViz draws the robot from /robot_description
and loads the meshes from the local optimus_description package.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VALID_PROFILES = ('safe', 'fast', 'turbo')


def _rviz_config(name):
    """Resolve a path, or a file name in optimus_eval/rviz with or without .rviz."""
    if os.path.isfile(name):
        return name
    rviz_dir = os.path.join(get_package_share_directory('optimus_eval'), 'rviz')
    candidate = os.path.join(rviz_dir, name if name.endswith('.rviz') else f'{name}.rviz')
    if not os.path.isfile(candidate):
        raise RuntimeError(f"RViz config not found: '{name}' (looked in {rviz_dir})")
    return candidate


def _launch_setup(context, *_args, **_kwargs):
    """Validate arguments and start the HUD and RViz."""
    def value(name):
        return LaunchConfiguration(name).perform(context).strip()

    def flag(name):
        return value(name).lower() == 'true'

    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise RuntimeError('No display found: run this launch file on a PC with a screen.')

    profile = value('profile')
    if profile not in VALID_PROFILES:
        raise RuntimeError(
            f"Invalid profile: '{profile}'. Valid options: {', '.join(VALID_PROFILES)}"
        )

    actions = []
    if flag('hud'):
        actions.append(Node(
            package='optimus_eval',
            executable='hw_hud_node',
            name='hw_hud_node',
            output='screen',
            parameters=[{'task': int(value('task')), 'profile': profile}],
            remappings=[('/wheel_states', value('joint_state_topic'))],
        ))
    if flag('rviz'):
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', _rviz_config(value('rviz_config'))],
        ))
    if not actions:
        raise RuntimeError('Nothing to start: hud and rviz are both false.')
    return actions


def generate_launch_description():
    """Declare arguments and build the operator launch."""
    arguments = {
        'hud': ('true', 'Open the arcade HUD (hw_hud_node)'),
        'rviz': ('true', 'Open RViz with the robot model'),
        'rviz_config': (
            'e2e_debug', 'RViz config path, or file name in optimus_eval/rviz'),
        'task': ('1', 'Competition task shown on the HUD; match the robot'),
        'profile': ('safe', 'Speed profile shown on the HUD (safe | fast | turbo)'),
        'joint_state_topic': ('/wheel_states', 'JointState topic published by the ESP32'),
    }
    declared = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, (default, description) in arguments.items()
    ]
    return LaunchDescription([*declared, OpaqueFunction(function=_launch_setup)])
