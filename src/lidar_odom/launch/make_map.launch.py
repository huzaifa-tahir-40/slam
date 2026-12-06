"""LiDAR filter + mapping node.

  ros2 launch lidar_odom make_map.launch.py [use_icp:=false] [maps_dir:=/path/to/maps]

Drive the robot around, then save the map with

  ros2 service call /save_map std_srvs/srv/Trigger

(the map is also saved when the node is stopped with Ctrl+C).  Copy the saved file to
<workspace>/map.csv, or pass it to the map loader with csv_path:=...
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    use_icp = LaunchConfiguration('use_icp').perform(context).lower() in ('true', '1')
    maps_dir = LaunchConfiguration('maps_dir').perform(context)
    common = {'use_sim_time': use_sim_time}

    map_params = dict(common)
    map_params['use_icp'] = use_icp
    if maps_dir:
        map_params['maps_dir'] = maps_dir

    return [
        Node(
            package='lidar_odom',
            executable='filter_lidar',
            name='filter_lidar',
            parameters=[common]
        ),
        Node(
            package='lidar_odom',
            executable='icp_mapping',
            name='icp_mapping',
            output='screen',
            parameters=[map_params]
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # true: every scan is registered against the map before it is inserted (odometry drift
        # is corrected); false: scans are placed with raw odometry (the original behaviour)
        DeclareLaunchArgument('use_icp', default_value='true'),
        DeclareLaunchArgument('maps_dir', default_value='',
                              description='where maps are saved; empty = <workspace>/maps'),
        OpaqueFunction(function=launch_setup),
    ])
