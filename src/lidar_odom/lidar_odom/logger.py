"""
CSV logger for the LiDAR localisation: wheel odometry and ICP pose, 20 Hz.

  time, x_odom, y_odom, yaw_odom, x_icp, y_icp, yaw_icp, icp_stamp, icp_age

  icp_stamp   stamp of the scan the ICP pose was computed from (robot clock)
  icp_age     time since the last ICP pose arrived [s]; a growing value means ICP is
              rejecting scans (the pose columns then hold the last accepted pose)

Note that the two poses live in different frames: odometry in "odom", ICP in "map".
"""
import csv
import datetime
import os

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

from lidar_odom.se2 import odom_qos, stamp_to_sec, workspace_dir, yaw_from_quaternion


class Logger(Node):

    NODE_NAME = 'lidar_logger'
    LOG_ICP = True

    def __init__(self):
        super().__init__(self.NODE_NAME)

        self.declare_parameter('logs_dir', os.path.join(workspace_dir(), 'my_logs', 'lidar_odom_logs'))
        self.declare_parameter('icp_topic', '/icp/pose')
        logs_dir = os.path.expanduser(self.get_parameter('logs_dir').value)

        self.q_odom = [0.0, 0.0]
        self.yaw_odom = 0.0
        self.q_icp = [float('nan'), float('nan')]
        self.yaw_icp = float('nan')
        self.icp_stamp = float('nan')
        self.icp_time = None

        self.robot_received = False
        self.icp_received = False

        # Subscribe to Odometry to get current Pose
        self.declare_parameter('odom_topic', '/odom')
        self.odom_sub = self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self.odom_callback, odom_qos(100))
        columns = ['time', 'x_odom', 'y_odom', 'yaw_odom']
        if self.LOG_ICP:
            # Subscribe to ICP to get current Pose
            self.icp_sub = self.create_subscription(
                PoseWithCovarianceStamped, self.get_parameter('icp_topic').value, self.icp_callback, 100)
            columns += ['x_icp', 'y_icp', 'yaw_icp', 'icp_stamp', 'icp_age']

        os.makedirs(logs_dir, exist_ok=True)
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        filepath = os.path.join(logs_dir, f'lidar_odom_log_{timestamp}.csv')

        self.file = open(filepath, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(columns)
        self.get_logger().info(f'Logging to {filepath}')

        self.timer = self.create_timer(0.05, self.log_data)   # 20 Hz

    def odom_callback(self, msg):
        self.q_odom = [msg.pose.pose.position.x, msg.pose.pose.position.y]
        self.yaw_odom = yaw_from_quaternion(msg.pose.pose.orientation)
        self.robot_received = True

    def icp_callback(self, msg):
        self.q_icp = [msg.pose.pose.position.x, msg.pose.pose.position.y]
        self.yaw_icp = yaw_from_quaternion(msg.pose.pose.orientation)
        self.icp_stamp = stamp_to_sec(msg.header.stamp)
        self.icp_time = self.get_clock().now().nanoseconds / 1e9
        self.icp_received = True

    def log_data(self):
        # odometry is enough to start: waiting for ICP as well would lose the part of the run
        # in which ICP has not converged yet - exactly the part one wants to look at
        if not self.robot_received:
            return

        time = self.get_clock().now().nanoseconds / 1e9
        row = [time, self.q_odom[0], self.q_odom[1], self.yaw_odom]
        if self.LOG_ICP:
            age = time - self.icp_time if self.icp_time is not None else float('nan')
            row += [self.q_icp[0], self.q_icp[1], self.yaw_icp, self.icp_stamp, age]
        self.writer.writerow(row)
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
