from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 'odom': wheel speeds from /odom increments (IMU heading), 'joint_states': from the encoders
        DeclareLaunchArgument('input_source', default_value='odom'),
        DeclareLaunchArgument('wheel_separation', default_value='0.160'),
        Node(
            package='ekf_pkg',
            executable='ekf_node',
            name='ekf_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_source': LaunchConfiguration('input_source'),
                'wheel_separation': ParameterValue(LaunchConfiguration('wheel_separation'), value_type=float),
            }],
        ),
        Node(
            package='ekf_pkg',
            executable='logger',
            name='ekf_logger',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
