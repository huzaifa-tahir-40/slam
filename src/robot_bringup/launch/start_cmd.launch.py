"""Open-loop path driver + odometry logger (odom_cmd/odom_log.launch.py).

  ros2 launch robot_bringup start_cmd.launch.py [shape:=square] [num_loops:=3] [robot:=<name>]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    names = ('use_sim_time', 'shape', 'num_loops', 'robot')
    defaults = ('false', 'circle', '5', 'microros_v2')   # robot: the Yahboom MicroROS V2
    odom_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('odom_cmd'), 'launch', 'odom_log.launch.py')
        ),
        launch_arguments={n: LaunchConfiguration(n) for n in names}.items()
    )
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d) for n, d in zip(names, defaults)] + [odom_launch]
    )
