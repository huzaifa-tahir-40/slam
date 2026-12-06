"""LiDAR filter + map loader, WITHOUT the ICP node.

Used together with ekf_pkg's `ekf_with_mapping`, which compares the scan with the map itself.
The recursive map update (map drawn on top of the scan, TF map -> odom) is then driven by the
pose of that filter instead of the ICP pose.

  ros2 launch lidar_odom lidar_pkg_no_icp.launch.py [csv_path:=/path/to/map.csv]

(The original file of this name still started the ICP node; it only swapped the logger.)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1')
    csv_path = LaunchConfiguration('csv_path').perform(context)
    common = {'use_sim_time': use_sim_time}

    map_params = dict(common)
    map_params['pose_topic'] = LaunchConfiguration('map_pose_topic').perform(context)
    if csv_path:
        map_params['csv_path'] = csv_path

    return [
        Node(
            package='lidar_odom',
            executable='filter_lidar',
            name='filter_lidar',
            parameters=[common]
        ),
        Node(
            package='lidar_odom',
            executable='map_loader',
            name='map_loader',
            output='screen',
            parameters=[map_params]
        ),
        Node(
            package='lidar_odom',
            executable='logger_map',
            name='lidar_logger_map',
            parameters=[common]
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('csv_path', default_value='',
                              description='saved map (x,y CSV); empty = <workspace>/map.csv'),
        # map-frame pose that drives the map update
        DeclareLaunchArgument('map_pose_topic', default_value='/ekf_pred_map'),
        OpaqueFunction(function=launch_setup),
    ])
