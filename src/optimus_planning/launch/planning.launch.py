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
    pkg_share = get_package_share_directory('optimus_planning')
    params_file = os.path.join(pkg_share, 'config', 'planning_params.yaml')
    profile_params_file = LaunchConfiguration('profile_params_file').perform(context).strip()

    node_params = [params_file]
    if profile_params_file and os.path.isfile(profile_params_file):
        node_params.append(profile_params_file)

    node_params.append({
        'task_mode': int(LaunchConfiguration('task').perform(context)),
        'planner_algo': LaunchConfiguration('planner_algo').perform(context),
        'input_timeout_s': float(LaunchConfiguration('input_timeout_s').perform(context)),
        'use_sim_time': LaunchConfiguration('use_sim_time').perform(context).lower() == 'true',
    })

    return [
        Node(
            package='optimus_planning',
            executable='behavior_planner_node',
            name='behavior_planner_node',
            output='screen',
            parameters=node_params,
        )
    ]


def generate_launch_description():
    task_arg = DeclareLaunchArgument(
        'task', default_value='1', description='Task mode (1 = single lane, 2 = two-lane)'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation /clock time'
    )
    planner_algo_arg = DeclareLaunchArgument(
        'planner_algo',
        default_value='quintic_spline',
        description='Trajectory generator (step_offset | cubic_spline | quintic_spline)',
    )
    input_timeout_arg = DeclareLaunchArgument(
        'input_timeout_s',
        default_value='0.5',
        description='Staleness timeout for /environment/state and /odometry/filtered -> ERROR',
    )
    profile_params_arg = DeclareLaunchArgument(
        'profile_params_file',
        default_value='',
        description='Optional speed-profile YAML override (safe | fast | turbo)',
    )

    return LaunchDescription([
        task_arg,
        use_sim_time_arg,
        planner_algo_arg,
        input_timeout_arg,
        profile_params_arg,
        OpaqueFunction(function=_launch_setup),
    ])
