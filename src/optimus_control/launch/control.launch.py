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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *_args, **_kwargs):
    pkg_share = get_package_share_directory('optimus_control')
    params_file = os.path.join(pkg_share, 'config', 'control_params.yaml')
    profile_params_file = LaunchConfiguration('profile_params_file').perform(context).strip()

    node_params = [params_file]
    if profile_params_file and os.path.isfile(profile_params_file):
        node_params.append(profile_params_file)

    node_params.append({
        'controller_type': LaunchConfiguration('controller').perform(context),
        'use_sim_time': LaunchConfiguration('use_sim_time').perform(context).lower() == 'true',
    })

    return [
        Node(
            package='optimus_control',
            executable='motion_controller_node',
            name='motion_controller_node',
            output='screen',
            parameters=node_params,
        )
    ]


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation /clock time'
    )
    controller_arg = DeclareLaunchArgument(
        'controller',
        default_value='pure_pursuit',
        description='Tracking controller (pid | stanley | pure_pursuit | mpc)',
    )
    profile_params_arg = DeclareLaunchArgument(
        'profile_params_file',
        default_value='',
        description='Optional speed-profile YAML override (safe | fast | turbo)',
    )

    return LaunchDescription([
        use_sim_time_arg,
        controller_arg,
        profile_params_arg,
        OpaqueFunction(function=_launch_setup),
    ])
