"""Gazebo simulation of a stand-in for the Yahboom MicroROS V2 (gz sim 8 + ros_gz).

  ros2 launch robot_bringup sim_microros_v2.launch.py [gui:=false] [x:=-1.5] [y:=-1.0] [yaw:=0.0]
                                                      [lidar_x:=0.0] [track_error:=0.0]
                                                      [world:=/path/to/world.sdf]

It starts the test room (sim/arena.sdf), puts the robot model (sim/microros_v2_standin.sdf) in
it and bridges the robot's topics to ROS 2 with the names, types and rates of the real robot:

  /cmd_vel (Twist)   /odom_raw (10 Hz)   /scan (10 Hz, 360 rays)   /imu (20 Hz)   /tf   /clock
  /ground_truth      where the robot really is, in the world frame - simulation only

Then start the nodes in a second terminal, with the simulation clock:

  ros2 launch lidar_odom make_map.launch.py use_sim_time:=true            # build a map
  ros2 launch robot_bringup bringup.launch.py use_sim_time:=true          # localise and navigate

The body outline and the LiDAR position of the model are assumptions (the Yahboom documentation
does not give them).  lidar_x moves the LiDAR along the robot: the default 0.0 is the value in
config/microros_v2.yaml.

track_error makes the wheel odometry wrong on purpose: with 0.05 the wheels of the model stand
5 % further apart than the 0.1714 m the firmware computes /odom_raw with, so the odometry
over-reads every turn by 5 %.  With 0.0 the simulated odometry is nearly perfect, which a real
robot's is not.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    sim_dir = os.path.join(get_package_share_directory('robot_bringup'), 'sim')
    world = arg('world') or os.path.join(sim_dir, 'arena.sdf')
    gui = arg('gui').lower() in ('true', '1')
    lidar_x = float(arg('lidar_x'))
    wheel_y = 0.5 * 0.1714 * (1.0 + float(arg('track_error')))

    with open(os.path.join(sim_dir, 'microros_v2_standin.sdf')) as f:
        model_sdf = (f.read().replace('@LIDAR_X@', f'{lidar_x:.4f}')
                     .replace('@WHEEL_Y@', f'{wheel_y:.5f}'))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            # -r: run at once;  -s: server only (no window)
            'gz_args': ('-r ' if gui else '-r -s ') + world,
            'on_exit_shutdown': 'true',
        }.items())

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'microros_v2', '-string', model_sdf,
                   '-x', arg('x'), '-y', arg('y'), '-z', '0.01', '-Y', arg('yaw')])

    # the robot publishes its sensor topics best-effort; the bridge is told to do the same
    best_effort = {f'qos_overrides./{t}.publisher.reliability': 'best_effort'
                   for t in ('scan', 'odom_raw', 'imu')}
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': os.path.join(sim_dir, 'bridge.yaml')}, best_effort])

    # the part of the robot's TF tree that its URDF provides on the real robot
    sim_time = {'use_sim_time': True}
    tf_base = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_base_link',
        parameters=[sim_time],
        arguments=['--x', '0', '--y', '0', '--z', '0.02',
                   '--frame-id', 'base_footprint', '--child-frame-id', 'base_link'])
    tf_laser = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_laser_frame',
        parameters=[sim_time],
        arguments=['--x', f'{lidar_x:.4f}', '--y', '0', '--z', '0.07',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'])

    return [gazebo, spawn, bridge, tf_base, tf_laser]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='false: no Gazebo window (server only)'),
        DeclareLaunchArgument('world', default_value='',
                              description='world file; empty = the test room sim/arena.sdf'),
        DeclareLaunchArgument('x', default_value='-1.5', description='start position [m], world frame'),
        DeclareLaunchArgument('y', default_value='-1.0'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='start heading [rad]'),
        DeclareLaunchArgument('lidar_x', default_value='0.0',
                              description='LiDAR position in front of the wheel axis [m] (assumed; '
                                          '0.0 = the value in config/microros_v2.yaml)'),
        DeclareLaunchArgument('track_error', default_value='0.0',
                              description='wheels of the model further apart than the firmware '
                                          'assumes, as a fraction: 0.05 = odometry over-reads turns by 5 %'),
        OpaqueFunction(function=launch_setup),
    ])
