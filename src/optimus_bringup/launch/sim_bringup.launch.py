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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

VALID_DEV_MODES = (
    'disabled',
    'control_only',
    'planning_only',
    'perception_sim',
    'perception_bag',
)


def _launch_setup(context, *_args, **_kwargs):
    """Validate dev_mode and assemble the matching simulation sub-tree."""
    dev_mode = LaunchConfiguration('dev_mode').perform(context).strip()
    if dev_mode not in VALID_DEV_MODES:
        raise RuntimeError(
            f"Invalid dev_mode: '{dev_mode}'. "
            f"Valid options: {', '.join(VALID_DEV_MODES)}"
        )

    sim_pkg = get_package_share_directory('optimus_simulation')
    est_pkg = get_package_share_directory('optimus_estimation')
    perc_pkg = get_package_share_directory('optimus_perception')
    plan_pkg = get_package_share_directory('optimus_planning')
    ctrl_pkg = get_package_share_directory('optimus_control')

    task = LaunchConfiguration('task')
    use_sim_time = LaunchConfiguration('use_sim_time')

    # TODO(bringup): Pass profile:=safe|fast|turbo YAML overrides into planning & control
    # once algorithm cores are implemented, and add optional RViz2 launch condition.
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'task': task,
            'headless': LaunchConfiguration('headless'),
            'enable_hud': LaunchConfiguration('enable_hud'),
            'enable_evaluator': LaunchConfiguration('enable_evaluator'),
            'use_sim_time': use_sim_time,
        }.items(),
    )

    est_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(est_pkg, 'launch', 'estimation.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'estimator': LaunchConfiguration('estimator'),
        }.items(),
    )

    perc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(perc_pkg, 'launch', 'perception.launch.py')),
        launch_arguments={
            'task': task,
            'use_sim_time': use_sim_time,
            'lane_algo': LaunchConfiguration('lane_algo'),
            'obstacle_algo': LaunchConfiguration('obstacle_algo'),
        }.items(),
    )

    plan_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(plan_pkg, 'launch', 'planning.launch.py')),
        launch_arguments={
            'task': task,
            'use_sim_time': use_sim_time,
            'planner_algo': LaunchConfiguration('planner_algo'),
        }.items(),
    )

    ctrl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ctrl_pkg, 'launch', 'control.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'controller': LaunchConfiguration('controller'),
        }.items(),
    )

    task_int = int(task.perform(context))
    use_sim_bool = use_sim_time.perform(context).lower() == 'true'

    mock_trajectory_node = Node(
        package='optimus_simulation',
        executable='mock_trajectory_node',
        name='mock_trajectory_node',
        output='screen',
        parameters=[{
            'task': task_int,
            'target_speed': 0.6,
            'publish_rate_hz': 20.0,
            'use_sim_time': use_sim_bool,
        }],
    )

    mock_environment_node = Node(
        package='optimus_simulation',
        executable='mock_environment_node',
        name='mock_environment_node',
        output='screen',
        parameters=[{
            'task': task_int,
            'detection_range_m': 3.5,
            'publish_rate_hz': 20.0,
            'use_sim_time': use_sim_bool,
        }],
    )

    if dev_mode == 'disabled':
        return [sim_launch, est_launch, perc_launch, plan_launch, ctrl_launch]
    if dev_mode == 'control_only':
        return [sim_launch, est_launch, mock_trajectory_node, ctrl_launch]
    if dev_mode == 'planning_only':
        return [sim_launch, est_launch, mock_environment_node, plan_launch, ctrl_launch]
    if dev_mode == 'perception_sim':
        return [sim_launch, est_launch, perc_launch]
    return [perc_launch]


def generate_launch_description():
    declare_args = [
        DeclareLaunchArgument(
            'dev_mode', default_value='disabled',
            description=(
                'Parallel team isolation mode '
                '(disabled | control_only | planning_only | perception_sim | perception_bag)'
            ),
        ),
        DeclareLaunchArgument(
            'task', default_value='1',
            description='Competition task (1 = single lane, 2 = two-lane obstacles)',
        ),
        DeclareLaunchArgument(
            'profile', default_value='safe',
            description='Speed profile preset (safe | fast | turbo)',
        ),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run Gazebo server headless without GUI',
        ),
        DeclareLaunchArgument(
            'enable_hud', default_value='true',
            description='Launch PyQt5 arcade scoreboard HUD',
        ),
        DeclareLaunchArgument(
            'enable_evaluator', default_value='true',
            description='Run ground-truth sim_evaluator_node',
        ),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use simulation /clock time across all nodes',
        ),
        DeclareLaunchArgument(
            'estimator', default_value='ekf_rl',
            description='State estimator backend (ekf_rl | wheel_only | custom_ekf)',
        ),
        DeclareLaunchArgument(
            'lane_algo', default_value='ipm_sliding_window',
            description='Lane algorithm (threshold_centroid | ipm_sliding_window)',
        ),
        DeclareLaunchArgument(
            'obstacle_algo', default_value='depth_roi',
            description='Obstacle algorithm (depth_roi | virtual_scan)',
        ),
        DeclareLaunchArgument(
            'planner_algo', default_value='quintic_spline',
            description='Planner algorithm (step_offset | cubic_spline | quintic_spline)',
        ),
        DeclareLaunchArgument(
            'controller', default_value='pure_pursuit',
            description='Controller backend (pid | stanley | pure_pursuit | mpc)',
        ),
    ]

    return LaunchDescription(declare_args + [OpaqueFunction(function=_launch_setup)])
