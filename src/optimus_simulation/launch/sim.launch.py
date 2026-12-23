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
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory('optimus_description')
    sim_pkg = get_package_share_directory('optimus_simulation')
    eval_pkg = get_package_share_directory('optimus_eval')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    sim_backend_arg = DeclareLaunchArgument(
        'sim_backend',
        default_value='gazebo',
        description='Simulation backend (gazebo | mujoco)',
    )
    task_arg = DeclareLaunchArgument(
        'task',
        default_value='1',
        description='Competition task world (1 = single lane, 2 = two-lane with obstacles)',
    )
    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo Harmonic server headless (-s) without GUI',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation /clock time across all nodes',
    )
    enable_evaluator_arg = DeclareLaunchArgument(
        'enable_evaluator',
        default_value='true',
        description='Run Option A ground-truth sim_evaluator_node from optimus_eval',
    )
    enable_hud_arg = DeclareLaunchArgument(
        'enable_hud',
        default_value='true',
        description='Launch PyQt5 always-on-top arcade scoreboard HUD (disabled when headless)',
    )
    spawn_x_arg = DeclareLaunchArgument(
        'spawn_x', default_value='0.0', description='Initial spawn X in world [m]')
    spawn_y_arg = DeclareLaunchArgument(
        'spawn_y', default_value='0.0', description='Initial spawn Y in world [m]')
    spawn_yaw_arg = DeclareLaunchArgument(
        'spawn_yaw', default_value='0.0', description='Initial spawn yaw in world [rad]')

    sim_backend = LaunchConfiguration('sim_backend')
    task = LaunchConfiguration('task')
    headless = LaunchConfiguration('headless')
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_evaluator = LaunchConfiguration('enable_evaluator')
    enable_hud = LaunchConfiguration('enable_hud')

    gazebo_condition = IfCondition(
        PythonExpression(["'", sim_backend, "'.strip().lower() == 'gazebo'"])
    )
    mujoco_condition = IfCondition(
        PythonExpression(["'", sim_backend, "'.strip().lower() == 'mujoco'"])
    )

    world_file = PathJoinSubstitution([
        sim_pkg,
        'worlds',
        PythonExpression(["'task' + str(", task, ") + '_world.sdf'"]),
    ])

    # NOTE: the world file must always be appended. The previous form
    #   "'-r -s ' if <headless> else '-r '" + world_file
    # parsed as `A if cond else (B + world)`, so headless runs silently
    # dropped the world and Gazebo booted an empty `default` world.
    gz_args = PythonExpression([
        "('-r -s ' if '", headless, "'.lower() == 'true' else '-r ') + '",
        world_file, "'",
    ])

    bridge_config = os.path.join(sim_pkg, 'config', 'bridge_config.yaml')
    twist_mux_config = os.path.join(sim_pkg, 'config', 'twist_mux.yaml')
    evaluator_config = os.path.join(eval_pkg, 'config', 'evaluator_params.yaml')

    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_pkg, 'launch', 'description.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        condition=gazebo_condition,
        launch_arguments={
            'gz_args': gz_args,
            'on_exit_shutdown': 'true',
        }.items(),
    )

    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_optimus',
        output='screen',
        condition=gazebo_condition,
        arguments=[
            '-name', 'optimus',
            '-topic', '/robot_description',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', '0.01',
            '-Y', LaunchConfiguration('spawn_yaw'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    parameter_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_parameter_bridge',
        output='screen',
        condition=gazebo_condition,
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': use_sim_time,
        }],
    )

    image_bridge_node = Node(
        package='ros_gz_image',
        executable='image_bridge',
        name='ros_gz_image_bridge',
        output='screen',
        condition=gazebo_condition,
        arguments=['/camera/image', '/camera/depth_image'],
        parameters=[{
            'qos': 'sensor_data',
            'use_sim_time': use_sim_time,
        }],
        remappings=[
            ('/camera/image', '/camera/image_raw'),
            ('/camera/image/compressed', '/camera/image_raw/compressed'),
            ('/camera/image/theora', '/camera/image_raw/theora'),
            ('/camera/depth_image', '/camera/depth/image_raw'),
            ('/camera/depth_image/compressed', '/camera/depth/image_raw/compressed'),
            (
                '/camera/depth_image/compressedDepth',
                '/camera/depth/image_raw/compressedDepth',
            ),
        ],
    )

    mujoco_sim_node = Node(
        package='optimus_simulation',
        executable='mujoco_sim_node',
        name='mujoco_sim_node',
        output='screen',
        condition=mujoco_condition,
        parameters=[{
            'task': PythonExpression(['int(', task, ')']),
            'headless': PythonExpression(["'", headless, "'.lower() == 'true'"]),
            'spawn_x': PythonExpression(['float(', LaunchConfiguration('spawn_x'), ')']),
            'spawn_y': PythonExpression(['float(', LaunchConfiguration('spawn_y'), ')']),
            'spawn_yaw': PythonExpression(['float(', LaunchConfiguration('spawn_yaw'), ')']),
            'use_sim_time': False,
        }],
    )

    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[
            twist_mux_config,
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('cmd_vel_out', '/cmd_vel'),
        ],
    )

    evaluator_node = Node(
        package='optimus_eval',
        executable='sim_evaluator_node',
        name='sim_evaluator_node',
        output='screen',
        condition=IfCondition(enable_evaluator),
        parameters=[
            evaluator_config,
            {
                'task': PythonExpression(['int(', task, ')']),
                'use_sim_time': use_sim_time,
            },
        ],
    )

    hud_condition = IfCondition(
        PythonExpression([
            "'", enable_hud, "'.lower() == 'true' and '",
            headless, "'.lower() != 'true'",
        ])
    )
    hud_node = Node(
        package='optimus_eval',
        executable='sim_hud_node',
        name='sim_hud_node',
        output='screen',
        condition=hud_condition,
        parameters=[{
            'task': PythonExpression(['int(', task, ')']),
            'robot_name': 'optimus',
            'spawn_x': PythonExpression(['float(', LaunchConfiguration('spawn_x'), ')']),
            'spawn_y': PythonExpression(['float(', LaunchConfiguration('spawn_y'), ')']),
            'spawn_z': 0.01,
            'spawn_yaw': PythonExpression(['float(', LaunchConfiguration('spawn_yaw'), ')']),
            'use_sim_time': use_sim_time,
        }],
    )

    # Gazebo resolves package://optimus_description/meshes from this path.
    mesh_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_pkg))

    return LaunchDescription([
        sim_backend_arg,
        task_arg,
        headless_arg,
        use_sim_time_arg,
        enable_evaluator_arg,
        enable_hud_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_yaw_arg,
        mesh_path,
        robot_description_launch,
        gz_sim_launch,
        spawn_robot_node,
        parameter_bridge_node,
        image_bridge_node,
        mujoco_sim_node,
        twist_mux_node,
        evaluator_node,
        hud_node,
    ])
