"""EKF that compares the scan with the map itself, no ICP node (+ logger).

  ros2 launch ekf_pkg ekf_pkg_map.launch.py [use_sim_time:=true] [robot:=<name>]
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
    robot = robot_params(context)
    common = {'use_sim_time': flag(context, 'use_sim_time')}

    # explicit launch arguments win over the robot file; left empty they do not touch it
    ekf_params = dict(common)
    input_source = LaunchConfiguration('input_source').perform(context).strip()
    if input_source:
        ekf_params['input_source'] = input_source
    wheel_separation = LaunchConfiguration('wheel_separation').perform(context).strip()
    if wheel_separation:
        ekf_params['wheel_separation'] = float(wheel_separation)

    return [
        Node(
            package='ekf_pkg',
            executable='ekf_with_mapping',
            name='ekf_with_mapping',
            output='screen',
            parameters=robot + [ekf_params],
        ),
        Node(
            package='ekf_pkg',
            executable='logger_map',
            name='ekf_map_logger',
            parameters=robot + [common],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 'odom': wheel speeds from the increments of the odometry topic (MicroROS V2: /odom_raw).
        # 'joint_states': from wheel encoder angles, which the MicroROS V2 does not publish.
        # Empty = the robot file, else the node default ('odom').
        DeclareLaunchArgument('input_source', default_value=''),
        # Empty = the value of the robot file (MicroROS V2: 0.1714 m), else the node default.
        DeclareLaunchArgument('wheel_separation', default_value=''),
        DeclareLaunchArgument('robot', default_value='microros_v2',
                              description='robot parameter file: a name in robot_bringup/config '
                                          '(microros_v2 = Yahboom MicroROS V2) or a path; none = no file'),
        OpaqueFunction(function=launch_setup),
    ])
