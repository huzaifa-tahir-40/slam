"""Localisation only (no APF) with the scan-vs-map EKF: LiDAR filter + map loader,
ekf_with_mapping.  No ICP node.

Drive the robot yourself (teleop, or `ros2 launch robot_bringup start_cmd.launch.py`).

  ros2 launch robot_bringup bringup_cmd_no_icp.launch.py [csv_path:=/path/to/map.csv]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def include(package, launch_file, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package), 'launch', launch_file)
        ),
        launch_arguments=arguments.items()
    )


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')

    lidar_launch = include('lidar_odom', 'lidar_pkg_no_icp.launch.py', {
        'use_sim_time': use_sim_time,
        'csv_path': LaunchConfiguration('csv_path'),
        'map_pose_topic': '/ekf_pred_map',
    })

    ekf_launch = include('ekf_pkg', 'ekf_pkg_map.launch.py', {
        'use_sim_time': use_sim_time,
        'input_source': LaunchConfiguration('input_source'),
        'wheel_separation': LaunchConfiguration('wheel_separation'),
    })

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('csv_path', default_value='',
                              description='saved map; empty = <workspace>/map.csv'),
        DeclareLaunchArgument('input_source', default_value='odom',
                              description="EKF prediction input: 'odom' or 'joint_states'"),
        DeclareLaunchArgument('wheel_separation', default_value='0.160'),
        lidar_launch,
        ekf_launch,
    ])
