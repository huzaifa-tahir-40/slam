from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('apf_pkg'),
        'config',
        'apf.yaml'
    )
    # Launch arguments override the YAML file (later entries of `parameters` win).
    # The planner and the controller MUST use the same pose: the force is expressed in the frame
    # of that pose and the controller compares its direction with the yaw of that pose.
    common = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        'pose_source': LaunchConfiguration('pose_source'),
        'ekf_topic': LaunchConfiguration('ekf_topic'),
    }
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # 'ekf': pose from the EKF (frame map) ; 'odom': raw wheel odometry (no localisation needed)
        DeclareLaunchArgument('pose_source', default_value='ekf'),
        # '/ekf_pred' (ICP based EKF) or '/ekf_pred_map' (scan-vs-map EKF)
        DeclareLaunchArgument('ekf_topic', default_value='/ekf_pred'),
        # false: dry run - forces are computed and logged, the robot is not commanded
        DeclareLaunchArgument('move', default_value='true'),
        Node(
            package='apf_pkg',
            executable='apf_node',
            name='apf_node',
            output='screen',
            parameters=[config, common]
        ),
        Node(
            package='apf_pkg',
            executable='apf_controller',
            name='apf_controller',
            output='screen',
            parameters=[config, common,
                        {'move': ParameterValue(LaunchConfiguration('move'), value_type=bool)}]
        ),
        Node(
            package='apf_pkg',
            executable='logger',
            name='apf_logger',
            parameters=[config, common]
        )
    ])
