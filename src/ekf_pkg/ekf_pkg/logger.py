"""
CSV logger for the EKF nodes.

One row per filter output, plain numeric columns (easy to load with numpy / MATLAB):

  time, stamp, x, y, yaw, P_xx, P_yy, P_tt, P_xy, P_xt, P_yt,
  K_11 .. K_33, innov_x, innov_y, innov_yaw, nis, accepted, v_ekf, omega_ekf, omega_wheel

  omega_ekf     turn rate the filter predicts with (the gyro's while /imu arrives)
  omega_wheel   turn rate the wheel odometry reports; the two apart = the wheels are slipping
"""
import csv
import datetime
import os

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3
from std_msgs.msg import Float64MultiArray

from ekf_pkg.utils import stamp_to_sec, workspace_dir, yaw_from_quaternion


class Logger(Node):

    NODE_NAME = 'ekf_logger'
    POSE_TOPIC = '/ekf_pred'

    def __init__(self):
        super().__init__(self.NODE_NAME)

        self.declare_parameter('pose_topic', self.POSE_TOPIC)
        self.declare_parameter('logs_dir', os.path.join(workspace_dir(), 'my_logs', 'ekf_logs'))
        pose_topic = self.get_parameter('pose_topic').value
        logs_dir = os.path.expanduser(self.get_parameter('logs_dir').value)

        self.K = np.full(9, np.nan)
        self.innovation = np.full(3, np.nan)
        self.nis = float('nan')
        self.accepted = float('nan')
        self.v = 0.0
        self.omega = 0.0
        self.omega_wheel = 0.0

        # Subscribe to ekf to get current Pose
        self.ekf_sub = self.create_subscription(
            PoseWithCovarianceStamped, pose_topic, self.ekf_callback, 100)
        # Subscribe to ekf parameters
        self.ekf_param_sub = self.create_subscription(
            Float64MultiArray, '/ekf_param', self.ekf_param_callback, 100)
        # Subscribe to velocities
        self.ekf_vel_sub = self.create_subscription(Vector3, '/ekf_vel', self.ekf_vel_callback, 100)

        os.makedirs(logs_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        filepath = os.path.join(logs_dir, f'ekf_log_{timestamp}.csv')

        self.file = open(filepath, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(
            ['time', 'stamp', 'x', 'y', 'yaw', 'P_xx', 'P_yy', 'P_tt', 'P_xy', 'P_xt', 'P_yt']
            + [f'K_{i}{j}' for i in (1, 2, 3) for j in (1, 2, 3)]
            + ['innov_x', 'innov_y', 'innov_yaw', 'nis', 'accepted', 'v_ekf', 'omega_ekf', 'omega_wheel'])
        self.rows = 0
        self.get_logger().info(f'Logging {pose_topic} to {filepath}')

    def ekf_callback(self, msg):
        cov = np.asarray(msg.pose.covariance).reshape(6, 6)
        self.writer.writerow([
            self.get_clock().now().nanoseconds / 1e9,
            stamp_to_sec(msg.header.stamp),
            msg.pose.pose.position.x, msg.pose.pose.position.y,
            yaw_from_quaternion(msg.pose.pose.orientation),
            cov[0, 0], cov[1, 1], cov[5, 5], cov[0, 1], cov[0, 5], cov[1, 5],
            *self.K, *self.innovation, self.nis, self.accepted, self.v, self.omega, self.omega_wheel,
        ])
        self.rows += 1
        if self.rows % 20 == 0:
            self.file.flush()

    def ekf_param_callback(self, msg):
        # layout published by the EKF nodes: K (3x3, row major), innovation (3), NIS, accepted.
        # (The original logger read K as data[:4].reshape(2, 2): a corner of the 3x3 gain.)
        data = np.asarray(msg.data, dtype=float)
        if data.size < 12:
            return
        self.K = data[:9]
        self.innovation = data[9:12]
        self.nis = float(data[12]) if data.size > 12 else float('nan')
        self.accepted = float(data[13]) if data.size > 13 else float('nan')

    def ekf_vel_callback(self, msg):
        self.v = msg.x
        self.omega = msg.y
        self.omega_wheel = msg.z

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
