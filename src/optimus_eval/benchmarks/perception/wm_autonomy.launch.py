"""Lab-only launch: the REAL world model feeding the REAL planner, end to end.

Gazebo + EKF + perception (lane, obstacle, world model) + behavior_planner_node +
the repo's dev mock_controller (follows /planning/trajectory) + l3_trace_node, which
prints 'L3 VERDICT: PASS/FAIL'.  It is the planning_only bench with the mock world
model replaced by world_model_node.

  ros2 launch src/optimus_eval/benchmarks/perception/wm_autonomy.launch.py task:=2
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    task = LaunchConfiguration('task')
    headless = LaunchConfiguration('headless')

    def inc(pkg, name, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory(pkg), 'launch', name)),
            launch_arguments=args.items())

    task_int = PythonExpression(['int(', task, ')'])
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2'),
        DeclareLaunchArgument('headless', default_value='false'),
        inc('optimus_simulation', 'sim.launch.py',
            {'task': task, 'headless': headless, 'enable_hud': 'false',
             'enable_evaluator': 'true', 'use_sim_time': 'true'}),
        inc('optimus_estimation', 'estimation.launch.py',
            {'use_sim_time': 'true', 'estimator': 'ekf_rl'}),
        inc('optimus_perception', 'perception.launch.py',
            {'task': task, 'use_sim_time': 'true', 'lane_algo': 'threshold_centroid',
             'obstacle_algo': 'depth_roi'}),
        inc('optimus_planning', 'planning.launch.py',
            {'task': task, 'use_sim_time': 'true', 'planner_algo': 'quintic_spline',
             'input_timeout_s': '3.0'}),
        Node(package='optimus_simulation', executable='mock_controller_node',
             name='mock_controller_node', output='screen',
             parameters=[{'task': task_int, 'lane_width': 0.40, 'cruise_speed': 0.30,
                          'switch_length_m': 0.0, 'lookahead_m': 0.50, 'auto_start': True,
                          'use_sim_time': True}]),
        Node(package='optimus_simulation', executable='l3_trace_node', name='l3_trace_node',
             output='screen',
             parameters=[{'task': task_int, 'timeout_s': 240.0, 'use_sim_time': True}]),
    ])
