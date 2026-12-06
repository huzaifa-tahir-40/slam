"""Open-loop path driver + odometry logger.

  ros2 launch odom_cmd odom_log.launch.py [shape:=square] [num_loops:=3] [use_sim_time:=true]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('shape', default_value='circle'),      # 'circle' or 'square'
        DeclareLaunchArgument('num_loops', default_value='5'),
        Node(
            package='odom_cmd',
            executable='cmd_robot_path',
            name='cmd_robot_path',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'shape': LaunchConfiguration('shape'),
                'num_loops': ParameterValue(LaunchConfiguration('num_loops'), value_type=int),
            }]
        ),
        Node(
            package='odom_cmd',
            executable='logger',
            name='odom_logger',
            parameters=[{'use_sim_time': use_sim_time}]
        )
    ])
