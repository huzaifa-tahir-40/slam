"""
CSV logger for the odometry experiments (process-noise estimation, report section 6.2).

One row every 50 ms, plain numeric columns:

  time, v, omega, x, y, yaw, wL, wR, phiL, phiR,
  imu_vx, imu_vy, imu_vz, imu_ax, imu_ay, imu_az, joint_stamp

  v, omega      commanded velocity (/cmd_vel)
  x, y, yaw     wheel odometry (/odom)
  wL, wR        /joint_states velocity of the wheel joints
  phiL, phiR    /joint_states position of the wheel joints [rad]
  joint_stamp   header stamp of that /joint_states message (robot clock)

About wL / wR: on the real TurtleBot3 the velocity field of /joint_states is the wheel's
*surface* speed in m/s, in Gazebo it is the joint speed in rad/s.  phiL / phiR are in rad in
both; the wheel speed that is the same in both worlds is  d(phi)/d(joint_stamp).

Changes with respect to the original logger
-------------------------------------------
* no tf_transformations dependency
* the 36-element covariance arrays are no longer written into single cells (their text
  contained line breaks, which broke line-oriented CSV readers)
* the file goes to <workspace>/my_logs/odom_logs/odom_log_<time>.csv (parameter `logs_dir`)
  instead of overwriting ./odom_log_sim.csv on every run
* joint names are looked up defensively
"""
import csv
import datetime
import math
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from sensor_msgs.msg import Imu


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def default_logs_dir() -> str:
    """<workspace>/my_logs/odom_logs ; workspace = $SLAM_WS or the directory the node runs in."""
    ws = os.environ.get('SLAM_WS')
    ws = os.path.expanduser(ws) if ws else os.getcwd()
    return os.path.join(ws, 'my_logs', 'odom_logs')


class Logger(Node):
    def __init__(self):
        super().__init__('odom_logger')

        self.declare_parameter('logs_dir', default_logs_dir())
        logs_dir = os.path.expanduser(self.get_parameter('logs_dir').value)

        self.q = [0.0, 0.0]
        self.yaw = 0.0
        self.left_wheel_vel = 0.0
        self.right_wheel_vel = 0.0
        self.left_wheel_pos = float('nan')
        self.right_wheel_pos = float('nan')
        self.joint_stamp = float('nan')
        self.imu_w = [0.0, 0.0, 0.0]
        self.imu_a = [0.0, 0.0, 0.0]

        self.cmd_vel = TwistStamped()
        self.cmd_vel_received = False
        self.robot_received = False

        self.cmd_vel_sub = self.create_subscription(TwistStamped, '/cmd_vel', self.cmd_vel_callback, 10)
        # Subscribe to Odometry to get current Pose
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 100)
        # Subscribe to joint_states
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_states_callback, 100)
        # Subscribe to imu
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 100)

        os.makedirs(logs_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        filepath = os.path.join(logs_dir, f'odom_log_{timestamp}.csv')
        self.file = open(filepath, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            'time',
            'v', 'omega', 'x', 'y', 'yaw', 'wL', 'wR', 'phiL', 'phiR',
            'imu_vx', 'imu_vy', 'imu_vz', 'imu_ax', 'imu_ay', 'imu_az',
            'joint_stamp',
        ])
        self.get_logger().info(f'Logging to {filepath}')

        self.timer = self.create_timer(0.05, self.log_data)   # 20 Hz

    def cmd_vel_callback(self, msg):
        self.cmd_vel = msg
        self.cmd_vel_received = True

    def odom_callback(self, msg):
        self.q = [msg.pose.pose.position.x, msg.pose.pose.position.y]
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.robot_received = True

    def joint_states_callback(self, msg):
        try:
            left_idx = msg.name.index('wheel_left_joint')
            right_idx = msg.name.index('wheel_right_joint')
        except ValueError:
            return
        hi = max(left_idx, right_idx)
        if len(msg.velocity) > hi:
            self.left_wheel_vel = msg.velocity[left_idx]
            self.right_wheel_vel = msg.velocity[right_idx]
        if len(msg.position) > hi:
            self.left_wheel_pos = msg.position[left_idx]
            self.right_wheel_pos = msg.position[right_idx]
        self.joint_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def imu_callback(self, msg):
        self.imu_w = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        self.imu_a = [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]

    def log_data(self):
        if not (self.cmd_vel_received and self.robot_received):
            self.get_logger().info(
                f'waiting on -> cmd_vel={self.cmd_vel_received}, odom={self.robot_received}',
                throttle_duration_sec=5.0)
            return

        time = self.get_clock().now().nanoseconds / 1e9
        self.writer.writerow([
            time,
            self.cmd_vel.twist.linear.x, self.cmd_vel.twist.angular.z,
            self.q[0], self.q[1], self.yaw,
            self.left_wheel_vel, self.right_wheel_vel,
            self.left_wheel_pos, self.right_wheel_pos,
            *self.imu_w, *self.imu_a,
            self.joint_stamp,
        ])
        self.file.flush()

    def destroy_node(self):
        if not self.file.closed:
            self.file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Logger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # while the context is being shut down rcl may raise RCLError from the wait set
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
