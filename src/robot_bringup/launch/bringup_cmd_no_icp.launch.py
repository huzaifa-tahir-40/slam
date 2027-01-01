"""Localisation only (no APF) with the scan-vs-map EKF: LiDAR filter + map loader,
ekf_with_mapping.  No ICP node.

Drive the robot yourself (teleop, or `ros2 launch robot_bringup start_cmd.launch.py`).

  ros2 launch robot_bringup bringup_cmd_no_icp.launch.py [csv_path:=/path/to/map.csv] [robot:=<name>]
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
        'robot': LaunchConfiguration('robot'),
        'csv_path': LaunchConfiguration('csv_path'),
        'map_pose_topic': '/ekf_pred_map',
    })

    ekf_launch = include('ekf_pkg', 'ekf_pkg_map.launch.py', {
        'use_sim_time': use_sim_time,
        'robot': LaunchConfiguration('robot'),
        'input_source': LaunchConfiguration('input_source'),
        'wheel_separation': LaunchConfiguration('wheel_separation'),
    })

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('csv_path', default_value='',
                              description='saved map; empty = <workspace>/map.csv'),
        DeclareLaunchArgument('input_source', default_value='',
                              description="EKF prediction input: 'odom' (the MicroROS V2 case) or 'joint_states'"),
        DeclareLaunchArgument('wheel_separation', default_value='',
                              description='empty = robot file (MicroROS V2: 0.1714 m), else the node default'),
        DeclareLaunchArgument('robot', default_value='microros_v2',
                              description='robot parameter file: a name in robot_bringup/config '
                                          '(microros_v2 = Yahboom MicroROS V2) or a path; none = no file'),
        lidar_launch,
        ekf_launch,
    ])
