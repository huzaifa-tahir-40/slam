"""
Mapping node: accumulates the filtered LiDAR scans into a 2D point map
(report section 4.1).

Each scan is placed with the wheel odometry and then registered against the map
built so far with ICP before it is inserted (section 4.1.1): the pose used for
scan k comes from the map made of scans 0..k-1.  Without that correction the
odometry drift is baked into the map and every wall is drawn several times next
to itself.

Topics
------
  in   /scan_filtered   sensor_msgs/LaserScan
  in   /odom_raw        nav_msgs/Odometry         (MicroROS V2 topic, parameter odom_topic)
  out  /map_points      sensor_msgs/PointCloud2   (frame "odom": the map frame is the
                                                   odometry frame at start-up)
  out  /mapping/pose    PoseWithCovarianceStamped (ICP-corrected pose used for insertion)
  srv  /save_map        std_srvs/Trigger          (the map is also saved on shutdown)
"""
import datetime
import math
import os

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Header
from std_srvs.srv import Trigger

from lidar_odom.icp import icp_2d, build_tree
from lidar_odom.se2 import (PoseBuffer, odom_qos, quaternion_from_yaw, scan_to_points, se2_apply,
                            se2_between, se2_compose, stamp_to_sec, sweep_twist,
                            workspace_dir, wrap_angle, yaw_from_quaternion)


class ICP(Node):

    def __init__(self):
        super().__init__('icp_mapping_node')

        self.declare_parameter('scan_topic', '/scan_filtered')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('maps_dir', os.path.join(workspace_dir(), 'maps'))
        self.declare_parameter('voxel_size', 0.025)            # map resolution [m]
        self.declare_parameter('use_icp', True)                # False = pure odometry (original behaviour)
        self.declare_parameter('keyframe_trans', 0.10)         # insert a scan after moving this far [m]
        self.declare_parameter('keyframe_rot', 0.15)           # ... or turning this much [rad]
        self.declare_parameter('min_map_points', 150)          # start ICP once the map has this many points
        self.declare_parameter('max_correspondence_distance', 0.10)
        self.declare_parameter('coarse_correspondence_distance', 0.30)
        self.declare_parameter('min_fitness', 0.55)
        self.declare_parameter('max_correction_trans', 0.25)   # sanity gate on one ICP correction [m]
        self.declare_parameter('max_correction_rot', 0.30)     # [rad]
        self.declare_parameter('min_range', 0.12)
        self.declare_parameter('max_range', 6.0)               # far returns are too noisy to map
        self.declare_parameter('lidar_offset_x', -0.032)
        self.declare_parameter('deskew', False)                # see se2.scan_to_points
        self.declare_parameter('publish_period', 1.0)

        gp = self.get_parameter
        self.frame_id = gp('frame_id').value
        self.maps_dir = os.path.expanduser(gp('maps_dir').value)
        self.voxel_size = float(gp('voxel_size').value)
        self.use_icp = bool(gp('use_icp').value)
        self.keyframe_trans = float(gp('keyframe_trans').value)
        self.keyframe_rot = float(gp('keyframe_rot').value)
        self.min_map_points = int(gp('min_map_points').value)
        self.max_corr = float(gp('max_correspondence_distance').value)
        self.coarse_corr = float(gp('coarse_correspondence_distance').value)
        self.min_fitness = float(gp('min_fitness').value)
        self.max_correction_trans = float(gp('max_correction_trans').value)
        self.max_correction_rot = float(gp('max_correction_rot').value)
        self.min_range = float(gp('min_range').value)
        self.max_range = float(gp('max_range').value)
        self.lidar_offset_x = float(gp('lidar_offset_x').value)
        self.deskew = bool(gp('deskew').value)

        # Robot pose
        self.odom_buf = PoseBuffer(max_age=5.0)
        self.odom_twist = (0.0, 0.0)
        self.robot_received = False
        self.pose = None              # ICP-corrected pose in the map frame
        self.pose_odom = None         # odometry pose at the stamp of the last scan
        self.keyframe_pose = None     # pose at which the last scan was inserted

        # deduped map storage (voxel-grid based)
        self.map_voxels = set()       # occupied voxel keys
        self.map_points_list = []     # deduped (x, y) points
        self.tree = None
        self.tree_size = 0
        self.rejected = 0
        self.saved = False

        self.lidar_data = self.create_subscription(
            LaserScan, gp('scan_topic').value, self.scan_callback, qos_profile_sensor_data)
        self.odom_data = self.create_subscription(
            Odometry, gp('odom_topic').value, self.odom_callback, odom_qos(50))

        self.map_pub = self.create_publisher(PointCloud2, '/map_points', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/mapping/pose', 10)
        self.save_srv = self.create_service(Trigger, 'save_map', self.save_map_service)
        self.pub_timer = self.create_timer(float(gp('publish_period').value), self.publish_map)

        self.get_logger().info(
            f"ICP mapping node started (use_icp={self.use_icp}, voxel={self.voxel_size} m). "
            f"Maps are saved to {self.maps_dir}")

    def odom_callback(self, msg):
        self.odom_buf.add(stamp_to_sec(msg.header.stamp),
                          msg.pose.pose.position.x, msg.pose.pose.position.y,
                          yaw_from_quaternion(msg.pose.pose.orientation))
        self.odom_twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.robot_received = True

    def add_points_deduped(self, pts):
        """Insert only the points that fall into a voxel that is still empty."""
        keys = np.round(pts / self.voxel_size).astype(np.int64)
        added = 0
        for (kx, ky), p in zip(map(tuple, keys), pts):
            if (kx, ky) not in self.map_voxels:
                self.map_voxels.add((kx, ky))
                self.map_points_list.append((float(p[0]), float(p[1])))
                added += 1
        return added

    def scan_callback(self, msg):
        if not self.robot_received:
            return

        stamp = stamp_to_sec(msg.header.stamp)
        # odometry AT THE SCAN STAMP; taking "the latest /odom" smears the walls while turning
        odom_now = self.odom_buf.lookup(stamp)
        if odom_now is None:
            self.get_logger().warn('No odometry at the scan stamp, skipping scan.', throttle_duration_sec=5.0)
            return

        twist = sweep_twist(self.odom_buf, msg, self.odom_twist) if self.deskew else None
        pts_robot = scan_to_points(msg, self.lidar_offset_x, twist, self.min_range, self.max_range)
        if len(pts_robot) < 20:
            return

        # ---- prediction: previous corrected pose + odometry increment ----
        if self.pose is None:
            guess = odom_now                      # map frame := odometry frame at start-up
        else:
            guess = se2_compose(self.pose, se2_between(self.pose_odom, odom_now))

        # ---- correction: register the scan against the map built so far ----
        pose = guess
        if self.use_icp and len(self.map_points_list) >= self.min_map_points:
            if self.tree is None or self.tree_size != len(self.map_points_list):
                self.tree = build_tree(np.asarray(self.map_points_list))
                self.tree_size = len(self.map_points_list)
            res = icp_2d(pts_robot, self.tree, init_xytheta=guess,
                         max_corr_dist=self.max_corr, coarse_corr_dist=self.coarse_corr,
                         min_inliers=30)
            d_trans = math.hypot(res.x - guess[0], res.y - guess[1])
            d_rot = abs(float(wrap_angle(res.theta - guess[2])))
            if (res.fitness >= self.min_fitness and d_trans <= self.max_correction_trans
                    and d_rot <= self.max_correction_rot):
                pose = (res.x, res.y, res.theta)
            else:
                self.rejected += 1
                self.get_logger().warn(
                    f'ICP correction rejected (fitness={res.fitness:.2f}, d={d_trans:.3f} m, '
                    f'{d_rot:.3f} rad); using odometry for this scan.', throttle_duration_sec=2.0)

        self.pose = pose
        self.pose_odom = odom_now
        self.publish_pose(msg.header.stamp, pose)

        # ---- map update: only key scans are inserted ----
        insert = self.keyframe_pose is None
        if not insert:
            d = se2_between(self.keyframe_pose, pose)
            insert = math.hypot(d[0], d[1]) >= self.keyframe_trans or abs(d[2]) >= self.keyframe_rot
        if insert:
            self.add_points_deduped(se2_apply(pose, pts_robot))
            self.keyframe_pose = pose

    def publish_pose(self, stamp, pose):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.pose.pose.position.x = float(pose[0])
        msg.pose.pose.position.y = float(pose[1])
        qx, qy, qz, qw = quaternion_from_yaw(pose[2])
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        self.pose_pub.publish(msg)

    def save_map_service(self, request, response):
        path = self.save_map()
        response.success = path is not None
        response.message = path if path else 'No map points to save.'
        return response

    def save_map(self, filename=None):
        if not self.map_points_list:
            self.get_logger().info('No map points to save.')
            return None

        os.makedirs(self.maps_dir, exist_ok=True)
        if filename is None:
            timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            filename = f'map_{timestamp}.csv'
        filepath = os.path.join(self.maps_dir, filename)

        all_points = np.array(self.map_points_list)
        # The file is written under another name and renamed when complete, and the write is
        # repeated when it is interrupted: the node saves on Ctrl+C, and a second Ctrl+C during
        # the write used to leave a map file with only part of the points in it.
        part = filepath + '.part'
        for attempt in range(3):
            try:
                np.savetxt(part, all_points, delimiter=',', header='x,y', comments='')
                os.replace(part, filepath)
                break
            except KeyboardInterrupt:
                if attempt == 2:
                    raise
        self.saved = True
        self.get_logger().info(f'Saved {len(all_points)} points to {filepath}')
        return filepath

    def publish_map(self):
        if not self.map_points_list:
            return
        all_points = np.asarray(self.map_points_list, dtype=np.float32)

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        # the points are expressed in the odometry frame of the mapping run
        header.frame_id = self.frame_id

        xyz = np.column_stack([all_points, np.zeros(len(all_points), dtype=np.float32)])
        self.map_pub.publish(point_cloud2.create_cloud_xyz32(header, xyz))
        self.get_logger().info(f"total map points: {all_points.shape[0]}", throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = ICP()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # while the context is being shut down rcl may raise RCLError from the wait set
        if rclpy.ok():
            raise
    finally:
        node.save_map()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
