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
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('optimus_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'optimus.urdf.xacro')

    declare_args = [
        DeclareLaunchArgument(
            'use_sim_time', default_value='true', description='Use simulation /clock time'),
        DeclareLaunchArgument(
            'wheel_separation', default_value='0.273', description='Rear drive wheel track [m]'),
        DeclareLaunchArgument(
            'wheel_width', default_value='0.033', description='Drive wheel tire width [m]'),
        DeclareLaunchArgument(
            'wheel_radius', default_value='0.0418', description='Drive wheel radius [m]'),
        DeclareLaunchArgument(
            'chassis_length', default_value='0.371', description='Chassis body length [m]'),
        DeclareLaunchArgument(
            'chassis_width', default_value='0.228', description='Chassis body width [m]'),
        DeclareLaunchArgument(
            'chassis_height', default_value='0.183', description='Chassis body height [m]'),
        DeclareLaunchArgument(
            'caster_radius', default_value='0.0105', description='Front ball caster radius [m]'),
        DeclareLaunchArgument(
            'camera_x', default_value='0.292', description='Camera X offset from rear axle [m]'),
        DeclareLaunchArgument(
            'camera_y', default_value='0.0325',
            description='Colour lens Y offset, left of the centre line [m]'),
        DeclareLaunchArgument(
            'camera_z', default_value='0.153', description='Camera height above ground [m]'),
        DeclareLaunchArgument(
            'camera_pitch_deg', default_value='18.0', description='Camera downward pitch [deg]'),
        DeclareLaunchArgument(
            'imu_x', default_value='0.0', description='IMU X offset from rear axle [m]'),
        DeclareLaunchArgument(
            'imu_y', default_value='0.0', description='IMU Y offset from rear axle [m]'),
        DeclareLaunchArgument(
            'imu_z', default_value='0.050', description='IMU Z offset above base_link [m]'),
    ]

    robot_description_content = Command([
        FindExecutable(name='xacro'),
        ' ',
        xacro_file,
        ' wheel_separation:=', LaunchConfiguration('wheel_separation'),
        ' wheel_width:=', LaunchConfiguration('wheel_width'),
        ' wheel_radius:=', LaunchConfiguration('wheel_radius'),
        ' chassis_length:=', LaunchConfiguration('chassis_length'),
        ' chassis_width:=', LaunchConfiguration('chassis_width'),
        ' chassis_height:=', LaunchConfiguration('chassis_height'),
        ' caster_radius:=', LaunchConfiguration('caster_radius'),
        ' camera_x:=', LaunchConfiguration('camera_x'),
        ' camera_y:=', LaunchConfiguration('camera_y'),
        ' camera_z:=', LaunchConfiguration('camera_z'),
        ' camera_pitch_deg:=', LaunchConfiguration('camera_pitch_deg'),
        ' imu_x:=', LaunchConfiguration('imu_x'),
        ' imu_y:=', LaunchConfiguration('imu_y'),
        ' imu_z:=', LaunchConfiguration('imu_z'),
    ])

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(robot_description_content, value_type=str),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    return LaunchDescription(declare_args + [robot_state_publisher_node])
