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
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('optimus_perception')
    params_file = os.path.join(pkg_share, 'config', 'perception_params.yaml')

    task_arg = DeclareLaunchArgument(
        'task', default_value='1', description='Task mode (1 = single lane, 2 = two-lane)'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation /clock time'
    )
    lane_algo_arg = DeclareLaunchArgument(
        'lane_algo',
        default_value='ipm_sliding_window',
        description='Lane detection algorithm (threshold_centroid | ipm_sliding_window)',
    )
    obstacle_algo_arg = DeclareLaunchArgument(
        'obstacle_algo',
        default_value='depth_roi',
        description='Obstacle detection algorithm (depth_roi | virtual_scan)',
    )

    # Camera mount relative to base_footprint; must match the URDF.
    camera_mount_args = [
        DeclareLaunchArgument(
            'camera_x', default_value='0.292', description='Camera X offset [m]'),
        DeclareLaunchArgument(
            'camera_y', default_value='0.0325',
            description='Colour lens Y offset, left of the centre line [m]'),
        DeclareLaunchArgument(
            'camera_z', default_value='0.153', description='Camera height above ground [m]'),
        DeclareLaunchArgument(
            'camera_pitch_deg', default_value='18.0', description='Camera downward pitch [deg]'),
    ]
    camera_mount = {
        name: ParameterValue(LaunchConfiguration(name), value_type=float)
        for name in ('camera_x', 'camera_y', 'camera_z', 'camera_pitch_deg')
    }

    task = LaunchConfiguration('task')
    use_sim_time = LaunchConfiguration('use_sim_time')

    lane_node = Node(
        package='optimus_perception',
        executable='lane_detector_node',
        name='lane_detector_node',
        output='screen',
        parameters=[
            params_file,
            {
                'lane_algo': LaunchConfiguration('lane_algo'),
                **camera_mount,
                'use_sim_time': use_sim_time,
            },
        ],
    )

    obstacle_node = Node(
        package='optimus_perception',
        executable='obstacle_detector_node',
        name='obstacle_detector_node',
        output='screen',
        parameters=[
            params_file,
            {
                'obstacle_algo': LaunchConfiguration('obstacle_algo'),
                **camera_mount,
                'use_sim_time': use_sim_time,
            },
        ],
    )

    world_model_node = Node(
        package='optimus_perception',
        executable='world_model_node',
        name='world_model_node',
        output='screen',
        parameters=[
            params_file,
            {
                'num_lanes': PythonExpression(['int(', task, ')']),
                'use_sim_time': use_sim_time,
            },
        ],
    )

    return LaunchDescription([
        task_arg,
        use_sim_time_arg,
        lane_algo_arg,
        obstacle_algo_arg,
        *camera_mount_args,
        lane_node,
        obstacle_node,
        world_model_node,
    ])
