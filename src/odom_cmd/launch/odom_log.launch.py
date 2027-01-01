"""Open-loop path driver + odometry logger.

  ros2 launch odom_cmd odom_log.launch.py [shape:=square] [num_loops:=3] [use_sim_time:=true]
                                          [robot:=<name>]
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
    return [
        Node(
            package='odom_cmd',
            executable='cmd_robot_path',
            name='cmd_robot_path',
            output='screen',
            parameters=robot + [common, {
                'shape': LaunchConfiguration('shape').perform(context),
                'num_loops': int(LaunchConfiguration('num_loops').perform(context)),
            }]
        ),
        Node(
            package='odom_cmd',
            executable='logger',
            name='odom_logger',
            parameters=robot + [common]
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('shape', default_value='circle'),      # 'circle' or 'square'
        DeclareLaunchArgument('num_loops', default_value='5'),
        DeclareLaunchArgument('robot', default_value='microros_v2',
                              description='robot parameter file: a name in robot_bringup/config '
                                          '(microros_v2 = Yahboom MicroROS V2) or a path; none = no file'),
        OpaqueFunction(function=launch_setup),
    ])
