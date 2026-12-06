"""Full pipeline: LiDAR filter + ICP localisation + map loader, EKF (ICP pose), APF navigation.

  ros2 launch robot_bringup bringup.launch.py [csv_path:=/path/to/map.csv] [move:=false]

Then, in RViz2 (fixed frame "odom"): "2D Pose Estimate" where the robot is on the map, and
"2D Goal Pose" for the goal.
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

    lidar_launch = include('lidar_odom', 'lidar_pkg.launch.py', {
        'use_sim_time': use_sim_time,
        'csv_path': LaunchConfiguration('csv_path'),
        'ekf_topic': '/ekf_pred',
    })

    ekf_launch = include('ekf_pkg', 'ekf_pkg.launch.py', {
        'use_sim_time': use_sim_time,
        'input_source': LaunchConfiguration('input_source'),
        'wheel_separation': LaunchConfiguration('wheel_separation'),
    })

    apf_launch = include('apf_pkg', 'apf_launch.launch.py', {
        'use_sim_time': use_sim_time,
        'pose_source': 'ekf',
        'ekf_topic': '/ekf_pred',
        'move': LaunchConfiguration('move'),
    })

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('csv_path', default_value='',
                              description='saved map; empty = <workspace>/map.csv'),
        DeclareLaunchArgument('input_source', default_value='odom',
                              description="EKF prediction input: 'odom' or 'joint_states'"),
        DeclareLaunchArgument('wheel_separation', default_value='0.160'),
        DeclareLaunchArgument('move', default_value='true',
                              description='false: APF dry run, the robot is not commanded'),
        lidar_launch,
        ekf_launch,
        apf_launch,
    ])
