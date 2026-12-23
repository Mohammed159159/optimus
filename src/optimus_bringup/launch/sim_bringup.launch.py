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
    'estimation_only',
    'perception_sim',
    'perception_bag',
)

VALID_PROFILES = ('safe', 'fast', 'turbo')
VALID_SIM_BACKENDS = ('gazebo', 'mujoco')


def _launch_setup(context, *_args, **_kwargs):
    """Validate dev_mode/profile/sim_backend and assemble the simulation sub-tree."""
    dev_mode = LaunchConfiguration('dev_mode').perform(context).strip()
    if dev_mode not in VALID_DEV_MODES:
        raise RuntimeError(
            f"Invalid dev_mode: '{dev_mode}'. "
            f"Valid options: {', '.join(VALID_DEV_MODES)}"
        )

    profile = LaunchConfiguration('profile').perform(context).strip()
    if profile not in VALID_PROFILES:
        raise RuntimeError(
            f"Invalid profile: '{profile}'. "
            f"Valid options: {', '.join(VALID_PROFILES)}"
        )

    sim_backend = LaunchConfiguration('sim_backend').perform(context).strip()
    if sim_backend not in VALID_SIM_BACKENDS:
        raise RuntimeError(
            f"Invalid sim_backend: '{sim_backend}'. "
            f"Valid options: {', '.join(VALID_SIM_BACKENDS)}"
        )

    bringup_pkg = get_package_share_directory('optimus_bringup')
    eval_pkg = get_package_share_directory('optimus_eval')
    sim_pkg = get_package_share_directory('optimus_simulation')
    est_pkg = get_package_share_directory('optimus_estimation')
    perc_pkg = get_package_share_directory('optimus_perception')
    plan_pkg = get_package_share_directory('optimus_planning')
    ctrl_pkg = get_package_share_directory('optimus_control')

    profile_params_file = os.path.join(bringup_pkg, 'config', 'profiles', f'{profile}.yaml')

    task = LaunchConfiguration('task')
    use_sim_time = LaunchConfiguration('use_sim_time')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'task': task,
            'sim_backend': sim_backend,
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
            'profile_params_file': profile_params_file,
            # Dev benches start Gazebo + nodes together; tolerate sim-clock
            # settle transients instead of latching a sticky ERROR.
            'input_timeout_s': '3.0' if dev_mode == 'planning_only' else '0.5',
        }.items(),
    )

    ctrl_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ctrl_pkg, 'launch', 'control.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'controller': LaunchConfiguration('controller'),
            'profile_params_file': profile_params_file,
        }.items(),
    )

    task_int = int(task.perform(context))
    use_sim_bool = use_sim_time.perform(context).lower() == 'true'
    odom_source = LaunchConfiguration('odom_source').perform(context).strip()
    auto_start_bool = LaunchConfiguration('auto_start').perform(context).lower() == 'true'
    mock_controller_bool = (
        LaunchConfiguration('mock_controller').perform(context).lower() == 'true'
    )
    trace_bool = LaunchConfiguration('trace').perform(context).lower() == 'true'

    if odom_source not in ('ground_truth', 'ekf'):
        raise RuntimeError(
            f"Invalid odom_source: '{odom_source}'. Valid options: ground_truth, ekf"
        )

    gt_odom_shim_node = Node(
        package='optimus_simulation',
        executable='gt_odom_shim_node',
        name='gt_odom_shim_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_bool}],
    )

    # Dev L3 one-node stand-in for optimus_control: follows /planning/trajectory
    # (mode or points), unlocks the twist_mux E-stop, and optionally auto-starts.
    mock_controller_node = Node(
        package='optimus_simulation',
        executable='mock_controller_node',
        name='mock_controller_node',
        output='screen',
        parameters=[{
            'task': task_int,
            'lane_width': 0.40,
            'cruise_speed': 0.50,
            'switch_length_m': 0.0,  # auto: mirror planner L_switch at v
            'lookahead_m': 0.50,
            'auto_start': auto_start_bool,
            'use_sim_time': use_sim_bool,
        }],
    )

    # Odometry feed: real EKF when implemented, otherwise a GT relay so the
    # planner can arm in dev benches.
    odom_launch = gt_odom_shim_node if odom_source == 'ground_truth' else est_launch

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

    # Dev-only observer: prints the FSM trace and a greppable PASS/FAIL verdict.
    l3_trace_node = Node(
        package='optimus_simulation',
        executable='l3_trace_node',
        name='l3_trace_node',
        output='screen',
        parameters=[{
            'task': task_int,
            'timeout_s': 90.0,
            'use_sim_time': use_sim_bool,
        }],
    )

    # Dev-only observer: compares /odometry/filtered vs /ground_truth/odom.
    l3_estimation_verifier_node = Node(
        package='optimus_simulation',
        executable='l3_estimation_verifier_node',
        name='l3_estimation_verifier_node',
        output='screen',
        parameters=[{
            'task': task_int,
            'estimator': LaunchConfiguration('estimator').perform(context).strip(),
            'timeout_s': 90.0,
            'use_sim_time': use_sim_bool,
        }],
    )

    supervisor_node = Node(
        package='optimus_bringup',
        executable='supervisor_node',
        name='supervisor_node',
        output='screen',
        parameters=[{
            'sim_mode': True,
            'sim_backend': sim_backend,
            'manage_estop': not (
                dev_mode == 'estimation_only'
                or (dev_mode == 'planning_only' and mock_controller_bool)
            ),
            'task': task_int,
            'profile': profile,
            'use_sim_time': use_sim_bool,
        }],
    )

    rviz_bool = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    rviz_config_arg = LaunchConfiguration('rviz_config').perform(context).strip()
    if not rviz_config_arg:
        rviz_config_arg = os.path.join(eval_pkg, 'rviz', 'e2e_debug.rviz')
    elif not os.path.isabs(rviz_config_arg) and not os.path.isfile(rviz_config_arg):
        candidate = os.path.join(eval_pkg, 'rviz', rviz_config_arg)
        if os.path.isfile(candidate):
            rviz_config_arg = candidate

    rviz_nodes = []
    if rviz_bool:
        rviz_nodes.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', rviz_config_arg],
                parameters=[{'use_sim_time': use_sim_bool}],
            )
        )

    if dev_mode == 'disabled':
        return [
            sim_launch,
            est_launch,
            perc_launch,
            plan_launch,
            ctrl_launch,
            supervisor_node,
            *rviz_nodes,
        ]
    if dev_mode == 'control_only':
        # Real control + mock planner trajectory. Odometry is selected by
        # odom_source (GT relay until the EKF is implemented).
        return [
            sim_launch,
            odom_launch,
            mock_trajectory_node,
            ctrl_launch,
            supervisor_node,
            *rviz_nodes,
        ]
    if dev_mode == 'planning_only':
        # Real planning is the only real subsystem under test; perception,
        # estimation, and control are explicit dev mocks.
        nodes = [sim_launch, odom_launch, mock_environment_node, plan_launch, supervisor_node]
        if mock_controller_bool:
            nodes.append(mock_controller_node)
        if trace_bool:
            nodes.append(l3_trace_node)
        nodes.extend(rviz_nodes)
        return nodes
    if dev_mode == 'estimation_only':
        # Real EKF against a scripted S-curve. The GT-driven mock controller
        # moves the robot so /odometry/filtered can be compared with
        # /ground_truth/odom.
        nodes = [
            sim_launch,
            est_launch,
            mock_trajectory_node,
            mock_controller_node,
            supervisor_node,
        ]
        if trace_bool:
            nodes.append(l3_estimation_verifier_node)
        nodes.extend(rviz_nodes)
        return nodes
    if dev_mode == 'perception_sim':
        return [sim_launch, est_launch, perc_launch, supervisor_node, *rviz_nodes]
    return [perc_launch, *rviz_nodes]


def generate_launch_description():
    declare_args = [
        DeclareLaunchArgument(
            'dev_mode', default_value='disabled',
            description=(
                'Parallel team isolation mode '
                '(disabled | control_only | planning_only | estimation_only | '
                'perception_sim | perception_bag)'
            ),
        ),
        DeclareLaunchArgument(
            'odom_source', default_value='ground_truth',
            description=(
                "Odometry feed for dev modes: 'ground_truth' relays "
                '/ground_truth/odom onto /odometry/filtered (until EKF is '
                "implemented), 'ekf' runs robot_localization"
            ),
        ),
        DeclareLaunchArgument(
            'auto_start', default_value='true',
            description=(
                'Dev benches: auto-call /mission/start once the planner reports '
                'ready_for_start'
            ),
        ),
        DeclareLaunchArgument(
            'mock_controller', default_value='true',
            description=(
                'planning_only: drive via the dev mock controller (mode/points '
                'follower) instead of the real control node'
            ),
        ),
        DeclareLaunchArgument(
            'trace', default_value='true',
            description=(
                'planning_only: run l3_trace_node (prints the FSM trace and a '
                'PASS/FAIL verdict)'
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
            'sim_backend', default_value='gazebo',
            description='Simulation backend (gazebo | mujoco)',
        ),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run Gazebo server headless without GUI',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Launch RViz2 alongside simulation',
        ),
        DeclareLaunchArgument(
            'rviz_config', default_value='',
            description=(
                'RViz2 config path or filename in optimus_eval/rviz (default: e2e_debug.rviz)'
            ),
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
