"""LiDAR filter + ICP localisation + map loader (+ logger).

  ros2 launch lidar_odom lidar_pkg.launch.py [csv_path:=/path/to/map.csv] [use_sim_time:=true]

Without csv_path the map loader looks for <workspace>/map.csv (workspace = $SLAM_WS, else the
colcon workspace the package was built in, else the current directory).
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
            executable='icp_localization_node',
            name='icp_localization_node',
            output='screen',
            parameters=[common, {'ekf_topic': LaunchConfiguration('ekf_topic').perform(context)}]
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
            executable='logger',
            name='lidar_logger',
            parameters=[common]
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('csv_path', default_value='',
                              description='saved map (x,y CSV); empty = <workspace>/map.csv'),
        # EKF pose ICP may use as its initial guess (falls back to odometry when it is silent)
        DeclareLaunchArgument('ekf_topic', default_value='/ekf_pred'),
        OpaqueFunction(function=launch_setup),
    ])
