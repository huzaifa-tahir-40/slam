"""APF planner + controller (+ logger).

  ros2 launch apf_pkg apf_launch.launch.py [move:=false] [pose_source:=odom] [robot:=<name>]
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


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
    config = os.path.join(get_package_share_directory('apf_pkg'), 'config', 'apf.yaml')
    robot = robot_params(context)
    # Later entries of `parameters` win: apf.yaml < robot file < launch arguments.
    # The planner and the controller MUST use the same pose: the force is expressed in the frame
    # of that pose and the controller compares its direction with the yaw of that pose.
    common = {
        'use_sim_time': flag(context, 'use_sim_time'),
        'pose_source': LaunchConfiguration('pose_source').perform(context),
        'ekf_topic': LaunchConfiguration('ekf_topic').perform(context),
    }
    return [
        Node(
            package='apf_pkg',
            executable='apf_node',
            name='apf_node',
            output='screen',
            parameters=[config] + robot + [common]
        ),
        Node(
            package='apf_pkg',
            executable='apf_controller',
            name='apf_controller',
            output='screen',
            parameters=[config] + robot + [common, {'move': flag(context, 'move')}]
        ),
        Node(
            package='apf_pkg',
            executable='logger',
            name='apf_logger',
            parameters=[config] + robot + [common]
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 'ekf': pose from the EKF (frame map) ; 'odom': raw wheel odometry (no localisation needed)
        DeclareLaunchArgument('pose_source', default_value='ekf'),
        # '/ekf_pred' (ICP based EKF) or '/ekf_pred_map' (scan-vs-map EKF)
        DeclareLaunchArgument('ekf_topic', default_value='/ekf_pred'),
        # false: dry run - forces are computed and logged, the robot is not commanded
        DeclareLaunchArgument('move', default_value='true'),
        DeclareLaunchArgument('robot', default_value='microros_v2',
                              description='robot parameter file: a name in robot_bringup/config '
                                          '(microros_v2 = Yahboom MicroROS V2) or a path; none = no file'),
        OpaqueFunction(function=launch_setup),
    ])
