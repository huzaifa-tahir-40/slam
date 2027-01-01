"""LiDAR filter + mapping node.

  ros2 launch lidar_odom make_map.launch.py [use_icp:=false] [maps_dir:=/path/to/maps]
                                            [robot:=<name>]

Drive the robot around, then save the map with

  ros2 service call /save_map std_srvs/srv/Trigger

(the map is also saved when the node is stopped with Ctrl+C).  Copy the saved file to
<workspace>/map.csv, or pass it to the map loader with csv_path:=...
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
    maps_dir = LaunchConfiguration('maps_dir').perform(context)
    robot = robot_params(context)
    common = {'use_sim_time': flag(context, 'use_sim_time')}

    map_params = dict(common)
    map_params['use_icp'] = flag(context, 'use_icp')
    if maps_dir:
        map_params['maps_dir'] = maps_dir

    return [
        Node(
            package='lidar_odom',
            executable='filter_lidar',
            name='filter_lidar',
            parameters=robot + [common]
        ),
        Node(
            package='lidar_odom',
            executable='icp_mapping',
            name='icp_mapping',
            output='screen',
            parameters=robot + [map_params]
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
        DeclareLaunchArgument('robot', default_value='microros_v2',
                              description='robot parameter file: a name in robot_bringup/config '
                                          '(microros_v2 = Yahboom MicroROS V2) or a path; none = no file'),
        OpaqueFunction(function=launch_setup),
    ])
