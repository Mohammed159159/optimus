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

"""Bring up Optimus on the robot: ESP32 (micro-ROS), RealSense D435i and autonomy."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

VALID_PROFILES = ('safe', 'fast', 'turbo')
CAMERA_MOUNT_ARGS = ('camera_x', 'camera_y', 'camera_z', 'camera_pitch_deg')
WHEEL_ARGS = ('wheel_radius', 'wheel_separation')


def _include(package, launch_file, arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={'use_sim_time': 'false', **arguments}.items(),
    )


def _launch_setup(context, *_args, **_kwargs):
    """Validate arguments and assemble the hardware tree."""
    def value(name):
        return LaunchConfiguration(name).perform(context).strip()

    def flag(name):
        return value(name).lower() == 'true'

    profile = value('profile')
    if profile not in VALID_PROFILES:
        raise RuntimeError(
            f"Invalid profile: '{profile}'. Valid options: {', '.join(VALID_PROFILES)}"
        )

    bringup_pkg = get_package_share_directory('optimus_bringup')
    sim_pkg = get_package_share_directory('optimus_simulation')
    profile_params_file = os.path.join(bringup_pkg, 'config', 'profiles', f'{profile}.yaml')
    task = value('task')
    camera_mount = {name: value(name) for name in CAMERA_MOUNT_ARGS}
    wheels = {name: value(name) for name in WHEEL_ARGS}

    # robot_state_publisher needs the wheel joints under the firmware's topic name.
    description = GroupAction([
        SetRemap('joint_states', value('joint_state_topic')),
        _include('optimus_description', 'description.launch.py', {**camera_mount, **wheels}),
    ])

    micro_ros_agent = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=['serial', '--dev', value('serial_port'), '-b', value('serial_baud')],
        respawn=True,
        respawn_delay=2.0,
    )

    camera = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        namespace='camera',
        name='camera',
        output='screen',
        parameters=[os.path.join(bringup_pkg, 'config', 'realsense.yaml')],
        remappings=[
            ('~/color/image_raw', '/camera/image_raw'),
            ('~/color/camera_info', '/camera/camera_info'),
            ('~/aligned_depth_to_color/image_raw', '/camera/depth/image_raw'),
            ('~/imu', '/camera/imu'),
        ],
        respawn=True,
        respawn_delay=2.0,
    )

    wheel_odom = Node(
        package='optimus_estimation',
        executable='joint_state_odom_node',
        name='joint_state_odom_node',
        output='screen',
        parameters=[{
            'left_joint': value('left_joint'),
            'right_joint': value('right_joint'),
            'wait_for_imu': value('estimator') == 'ekf_rl',
            **{
                name: ParameterValue(LaunchConfiguration(name), value_type=float)
                for name in WHEEL_ARGS
            },
        }],
        remappings=[('/joint_states', value('joint_state_topic'))],
    )

    imu_frame = Node(
        package='optimus_estimation',
        executable='imu_frame_node',
        name='imu_frame_node',
        output='screen',
    )

    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[os.path.join(sim_pkg, 'config', 'twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/cmd_vel')],
    )

    # The ESP32 takes wheel speeds on /wheel_cmd, not /cmd_vel.
    wheel_command = Node(
        package='optimus_control',
        executable='wheel_command_node',
        name='wheel_command_node',
        output='screen',
        parameters=[{
            name: ParameterValue(LaunchConfiguration(name), value_type=float)
            for name in (*WHEEL_ARGS, 'max_wheel_speed')
        }],
    )

    # twist_mux treats a silent /safety/estop_active as locked, so something must
    # publish it or the robot never moves.
    supervisor = Node(
        package='optimus_bringup',
        executable='supervisor_node',
        name='supervisor_node',
        output='screen',
        parameters=[{
            'sim_mode': False,
            'manage_estop': flag('manage_estop'),
            'task': int(task),
        }],
    )

    estimation = _include(
        'optimus_estimation', 'estimation.launch.py', {'estimator': value('estimator')})

    actions = [
        description,
        micro_ros_agent,
        camera,
        wheel_odom,
        imu_frame,
        twist_mux,
        wheel_command,
        supervisor,
        estimation,
    ]
    if flag('enable_hud'):
        if os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'):
            actions.append(Node(
                package='optimus_eval',
                executable='hw_hud_node',
                name='hw_hud_node',
                output='screen',
                parameters=[{'task': int(task), 'profile': profile}],
                remappings=[('/wheel_states', value('joint_state_topic'))],
            ))
        else:
            actions.append(LogInfo(msg=(
                'No display: HUD skipped. On a laptop with the same ROS_DOMAIN_ID, run '
                "'ros2 run optimus_eval hw_hud_node'.")))
    if flag('autonomy'):
        actions += [
            _include('optimus_perception', 'perception.launch.py', {
                'task': task,
                'lane_algo': value('lane_algo'),
                'obstacle_algo': value('obstacle_algo'),
                **camera_mount,
            }),
            _include('optimus_planning', 'planning.launch.py', {
                'task': task,
                'planner_algo': value('planner_algo'),
                'profile_params_file': profile_params_file,
            }),
            _include('optimus_control', 'control.launch.py', {
                'controller': value('controller'),
                'profile_params_file': profile_params_file,
            }),
        ]
    return actions


def generate_launch_description():
    """Declare arguments and build the hardware bringup."""
    arguments = {
        'task': ('1', 'Competition task (1 = single lane, 2 = two-lane obstacles)'),
        'profile': ('safe', 'Speed profile preset (safe | fast | turbo)'),
        'autonomy': ('true', 'Also run perception, planning and control (false = sensors only)'),
        'enable_hud': ('true', 'Open the arcade HUD (skipped when there is no display)'),
        'serial_port': ('/dev/ttyUSB0', 'ESP32 serial device'),
        'serial_baud': ('115200', 'ESP32 baud rate; must match the firmware'),
        'joint_state_topic': ('/wheel_states', 'JointState topic published by the ESP32'),
        'left_joint': ('left_wheel_joint', 'Left wheel name in JointState'),
        'right_joint': ('right_wheel_joint', 'Right wheel name in JointState'),
        'wheel_radius': ('0.0418', 'Drive wheel radius [m]'),
        'wheel_separation': ('0.273', 'Drive wheel track, centre to centre [m]'),
        'max_wheel_speed': ('24.0', 'Wheel speed limit of the ESP32 firmware [rad/s]'),
        'camera_x': ('0.292', 'Camera X offset from rear axle [m]'),
        'camera_y': ('0.0325', 'Colour lens Y offset, left of the centre line [m]'),
        'camera_z': ('0.153', 'Camera height above ground [m]'),
        'camera_pitch_deg': ('18.0', 'Camera downward pitch [deg]'),
        'manage_estop': (
            'true', 'Publish /safety/estop_active; false if the ESP32 publishes it'),
        'estimator': ('ekf_rl', 'State estimator backend (ekf_rl | wheel_only)'),
        'lane_algo': ('threshold_centroid', 'Lane algorithm'),
        'obstacle_algo': ('depth_roi', 'Obstacle algorithm'),
        'planner_algo': (
            'quintic_spline', 'Planner (step_offset | cubic_spline | quintic_spline)'),
        'controller': ('pure_pursuit', 'Controller backend (pid | pure_pursuit)'),
    }
    declared = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, (default, description) in arguments.items()
    ]
    return LaunchDescription([*declared, OpaqueFunction(function=_launch_setup)])
