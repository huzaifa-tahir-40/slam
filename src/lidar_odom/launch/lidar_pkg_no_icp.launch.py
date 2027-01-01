"""LiDAR filter + map loader, WITHOUT the ICP node.

Used together with ekf_pkg's `ekf_with_mapping`, which compares the scan with the map itself.
The recursive map update (map drawn on top of the scan, TF map -> odom) is then driven by the
pose of that filter instead of the ICP pose.

  ros2 launch lidar_odom lidar_pkg_no_icp.launch.py [csv_path:=/path/to/map.csv] [robot:=<name>]

(The original file of this name still started the ICP node; it only swapped the logger.)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def robot_params(context):
    """
    Parameter file of the robot the nodes run on (launch argument `robot`).

    robot:=microros_v2 -> robot_bringup/config/microros_v2.yaml, the Yahboom MicroROS V2 car
    (the default)         (odometry on /odom_raw, plain Twist on /cmd_vel, its wheel and
                          LiDAR geometry)
    robot:=<name>      -> robot_bringup/config/<name>.yaml, for another robot
    robot:=<path>      -> that YAML file
    robot:=none        -> no robot file: the nodes keep their built-in defaults, which are
                          NOT the MicroROS V2 values
    """
    value = LaunchConfiguration('robot').perform(context).strip()
    if value.lower() in ('', 'none'):
        return []
    path = os.path.expanduser(value)
    if not os.path.isfile(path):
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('robot_bringup'), 'config', value + '.yaml')
    if not os.path.isfile(path):
        raise FileNotFoundError(f"robot:={value}: no such file, and no robot_bringup/config/{value}.yaml")
    return [path]


def flag(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1')


def launch_setup(context, *args, **kwargs):
    csv_path = LaunchConfiguration('csv_path').perform(context)
    robot = robot_params(context)
    common = {'use_sim_time': flag(context, 'use_sim_time')}

    map_params = dict(common)
    map_params['pose_topic'] = LaunchConfiguration('map_pose_topic').perform(context)
    if csv_path:
        map_params['csv_path'] = csv_path

    return [
        Node(
            package='lidar_odom',
            executable='filter_lidar',
            name='filter_lidar',
            parameters=robot + [common]
        ),
        Node(
            package='lidar_odom',
            executable='map_loader',
            name='map_loader',
            output='screen',
            parameters=robot + [map_params]
        ),
        Node(
            package='lidar_odom',
            executable='logger_map',
            name='lidar_logger_map',
            parameters=robot + [common]
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('csv_path', default_value='',
                              description='saved map (x,y CSV); empty = <workspace>/map.csv'),
        # map-frame pose that drives the map update
        DeclareLaunchArgument('map_pose_topic', default_value='/ekf_pred_map'),
        DeclareLaunchArgument('robot', default_value='microros_v2',
                              description='robot parameter file: a name in robot_bringup/config '
                                          '(microros_v2 = Yahboom MicroROS V2) or a path; none = no file'),
        OpaqueFunction(function=launch_setup),
    ])
