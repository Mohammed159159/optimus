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

SUPPORTED_ESTIMATORS = ('ekf_rl', 'wheel_only')


def _launch_setup(context, *_args, **_kwargs):
    """Validate estimator backend and return the matching estimation nodes."""
    estimator = LaunchConfiguration('estimator').perform(context).strip()
    use_sim_bool = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'

    if estimator == 'custom_ekf':
        raise RuntimeError(
            "Estimator 'custom_ekf' is not implemented (deferred; robot_localization "
            "'ekf_rl' with sensor covariance conditioning is the active EKF backend, "
            "and 'wheel_only' is available for benchmarking). "
            "Use estimator:=ekf_rl or estimator:=wheel_only."
        )

    if estimator not in SUPPORTED_ESTIMATORS:
        raise RuntimeError(
            f"Invalid estimator: '{estimator}'. "
            f"Supported options: {', '.join(SUPPORTED_ESTIMATORS)} "
            "(note: 'custom_ekf' is deferred/not implemented)"
        )

    est_pkg = get_package_share_directory('optimus_estimation')

    if estimator == 'wheel_only':
        wheel_config = os.path.join(est_pkg, 'config', 'wheel_only.yaml')
        return [
            Node(
                package='optimus_estimation',
                executable='wheel_odom_estimator_node',
                name='wheel_odom_estimator_node',
                output='screen',
                parameters=[
                    wheel_config,
                    {'use_sim_time': use_sim_bool},
                ],
            )
        ]

    cov_config = os.path.join(est_pkg, 'config', 'covariance_conditioner.yaml')
    ekf_config = os.path.join(est_pkg, 'config', 'ekf.yaml')

    cov_node = Node(
        package='optimus_estimation',
        executable='sensor_covariance_node',
        name='sensor_covariance_node',
        output='screen',
        parameters=[
            cov_config,
            {'use_sim_time': use_sim_bool},
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_config,
            {'use_sim_time': use_sim_bool},
        ],
        remappings=[
            ('odometry/filtered', '/odometry/filtered'),
        ],
    )

    return [cov_node, ekf_node]


def generate_launch_description():
    """Build the state-estimation launch description."""
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation /clock time',
    )
    estimator_arg = DeclareLaunchArgument(
        'estimator',
        default_value='ekf_rl',
        description='State estimator backend (ekf_rl | wheel_only; custom_ekf not implemented)',
    )

    return LaunchDescription([
        use_sim_time_arg,
        estimator_arg,
        OpaqueFunction(function=_launch_setup),
    ])
