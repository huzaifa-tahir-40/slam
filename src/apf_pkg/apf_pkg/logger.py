"""
CSV logger for the APF planner / controller.

One row every 50 ms, plain numeric columns:

  time, U_att_x, U_att_y, U_rep_x, U_rep_y, err_x, err_y, dist,
  v, omega, x, y, yaw, x_odom, y_odom, yaw_odom, wL, wR,
  imu_wx, imu_wy, imu_wz, imu_ax, imu_ay, imu_az

  x, y, yaw           pose the planner and the controller use (pose_source: EKF or odometry)
  x_odom, ...         raw wheel odometry, for comparison
  v, omega            last commanded velocity (0 until the controller publishes)

Changes with respect to the original logger
-------------------------------------------
* no tf_transformations dependency (it is not installed with ROS 2 Jazzy by default)
* the log directory is a parameter (default <workspace>/my_logs/apf_pkg_logs)
* the 36-element covariance arrays are no longer dumped into single CSV cells
* logging starts as soon as the forces and a pose are available; it no longer waits for
  /cmd_vel, which is silent while the controller is stopped or in dry-run
* joint names are looked up defensively (a /joint_states message without the wheel joints
  used to raise ValueError inside the callback)
"""
import csv
import datetime
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Vector3
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from sensor_msgs.msg import Imu

from apf_pkg.utils import PoseSource, workspace_dir, yaw_from_quaternion


class Logger(Node):
    def __init__(self):
        super().__init__('apf_logger')

        self.declare_parameter('logs_dir', os.path.join(workspace_dir(), 'my_logs', 'apf_pkg_logs'))
        logs_dir = os.path.expanduser(self.get_parameter('logs_dir').value)

        self.u_att = Vector3()
        self.u_rep = Vector3()
        self.error = Vector3()
        self.q_odom = [0.0, 0.0]
        self.yaw_odom = 0.0
        self.left_wheel_vel = 0.0
        self.right_wheel_vel = 0.0
        self.imu_w = [0.0, 0.0, 0.0]
        self.imu_a = [0.0, 0.0, 0.0]

        self.cmd_vel = TwistStamped()
        self.u_att_received = False
        self.u_rep_received = False
        self.error_received = False

        # same pose the planner and the controller use (parameters pose_source / ekf_topic)
        self.pose = PoseSource(self)

        self.u_att_sub = self.create_subscription(Vector3, '/U_att', self.u_att_callback, 10)
        self.u_rep_sub = self.create_subscription(Vector3, '/U_rep', self.u_rep_callback, 10)
        self.error_sub = self.create_subscription(Vector3, '/err_msg', self.error_callback, 10)
        self.cmd_vel_sub = self.create_subscription(TwistStamped, '/cmd_vel', self.cmd_vel_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 100)
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_states_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu', self.imu_callback, 10)

        os.makedirs(logs_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        filepath = os.path.join(logs_dir, f'apf_pkg_log_{timestamp}.csv')

        self.file = open(filepath, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            'time',
            'U_att_x', 'U_att_y',
            'U_rep_x', 'U_rep_y',
            'err_x', 'err_y', 'dist',
            'v', 'omega', 'x', 'y', 'yaw',
            'x_odom', 'y_odom', 'yaw_odom', 'wL', 'wR',
            'imu_wx', 'imu_wy', 'imu_wz', 'imu_ax', 'imu_ay', 'imu_az',
        ])
        self.get_logger().info(f'Logging to {filepath}')

        self.timer = self.create_timer(0.05, self.log_data)   # 20 Hz

    def u_att_callback(self, msg):
        self.u_att = msg
        self.u_att_received = True

    def u_rep_callback(self, msg):
        self.u_rep = msg
        self.u_rep_received = True

    def error_callback(self, msg):
        self.error = msg
        self.error_received = True

    def cmd_vel_callback(self, msg):
        self.cmd_vel = msg

    def odom_callback(self, msg):
        self.q_odom = [msg.pose.pose.position.x, msg.pose.pose.position.y]
        self.yaw_odom = yaw_from_quaternion(msg.pose.pose.orientation)

    def joint_states_callback(self, msg):
        try:
            left_idx = msg.name.index('wheel_left_joint')
            right_idx = msg.name.index('wheel_right_joint')
        except ValueError:
            return
        if len(msg.velocity) > max(left_idx, right_idx):
            self.left_wheel_vel = msg.velocity[left_idx]
            self.right_wheel_vel = msg.velocity[right_idx]

    def imu_callback(self, msg):
        self.imu_w = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]
        self.imu_a = [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]

    def log_data(self):
        if not (self.u_att_received and self.u_rep_received and self.error_received
                and self.pose.received):
            self.get_logger().info(
                f'waiting on -> U_att={self.u_att_received}, U_rep={self.u_rep_received}, '
                f'err={self.error_received}, pose={self.pose.received}',
                throttle_duration_sec=5.0)
            return

        time = self.get_clock().now().nanoseconds / 1e9
        self.writer.writerow([
            time,
            self.u_att.x, self.u_att.y,
            self.u_rep.x, self.u_rep.y,
            self.error.x, self.error.y, self.error.z,
            self.cmd_vel.twist.linear.x, self.cmd_vel.twist.angular.z,
            self.pose.q[0], self.pose.q[1], self.pose.yaw,
            self.q_odom[0], self.q_odom[1], self.yaw_odom,
            self.left_wheel_vel, self.right_wheel_vel,
            *self.imu_w, *self.imu_a,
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
