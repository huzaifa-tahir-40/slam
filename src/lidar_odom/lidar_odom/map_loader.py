"""
Map loader: loads the saved point map and keeps it aligned with the robot.

Frames and what is published
----------------------------
  "map"   the saved map after it has been anchored with the initial pose
          (eq. 4.1):   p = R_i^T (p_csv - t_i)   composed with the odometry pose
          at that moment, so that at the instant of anchoring the "map" frame
          and the "odom" frame coincide.  This cloud never moves again; it is
          what ICP registers against.
              -> /map_reference   (latched)

  "odom"  the frame of the wheel odometry, in which RViz draws the laser scan.
          Odometry drifts, so the map has to be moved to stay on top of the
          scan ("transforming the map to match the scan", report 4.1.1).  With
          T_icp the pose of the robot in "map" and T_odom its odometry pose at
          the SAME stamp, the correction is

              C_k = T_odom(k) * T_icp(k)^-1 ,        p_odom = C_k p_map

          which is the closed form of the recursion  p+ = R^T (p- - t)  of the
          report with (R, t) = C_(k-1) * C_k^-1 the ICP increment of step k.
              -> /map_pointcloud  (display, frame "odom")
              -> TF  map -> odom  (= C_k^-1)

Why two topics: the original node re-published the moved map on the very topic
ICP used as its reference, and always re-derived it from the untouched CSV
points.  The pose ICP returned was then relative to the *moved* map but applied
to the *original* one, so the map flipped between two positions on every scan
and dragged ICP (and the EKF) with it.

  the scan, drawn where the localisation says the robot is (eq. 4.2):

              p_map = t + R p_scan                   (t, R) = pose on `pose_topic`
              -> /scan_transformed  (frame "map")

          It lies on /map_reference while the pose is right, and beside it when
          the localisation is off - the quickest check in RViz.  Published in
          both update modes.  (Until January 2027 it was only published with
          update_mode "scan", so with the default mode the topic stayed empty.)

update_mode
-----------
  "map"   (default) move the map onto the scan, as described above.
  "scan"  leave the map where it is: /map_pointcloud is then the map in its own
          frame and is not moved.
"""
import math
import os
from collections import deque

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, LaserScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry

from lidar_odom.se2 import (PoseBuffer, load_map_csv, odom_qos, scan_to_points, se2_apply, se2_between,
                            se2_compose, se2_inverse, stamp_to_sec, workspace_dir, wrap_angle,
                            yaw_from_quaternion)


class MapLoaderNode(Node):

    def __init__(self):
        super().__init__('map_loader_node')

        self.declare_parameter('csv_path', os.path.join(workspace_dir(), 'map.csv'))
        self.declare_parameter('frame_id', 'odom')            # frame of the display map
        self.declare_parameter('map_frame', 'map')            # frame of the reference map
        self.declare_parameter('has_header', True)
        self.declare_parameter('update_mode', 'map')          # 'map' or 'scan'
        self.declare_parameter('pose_topic', '/icp/pose')     # map-frame pose used for the update
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('scan_topic', '/scan_filtered')
        self.declare_parameter('require_initial_pose', False)  # True: stay silent until /initialpose
        self.declare_parameter('publish_tf', True)            # broadcast map -> odom
        self.declare_parameter('smoothing', 0.3)              # 1.0 = take every ICP result as is
        self.declare_parameter('min_update_trans', 0.003)     # republish only if the map moved [m]
        self.declare_parameter('min_update_rot', 0.002)       # ... or turned [rad]
        self.declare_parameter('max_update_rate', 5.0)        # [Hz]
        self.declare_parameter('lidar_offset_x', -0.032)

        gp = self.get_parameter
        csv_path = os.path.expanduser(gp('csv_path').value)
        self.frame_id = gp('frame_id').value
        self.map_frame = gp('map_frame').value
        self.update_mode = gp('update_mode').value
        self.require_initial_pose = bool(gp('require_initial_pose').value)
        self.publish_tf = bool(gp('publish_tf').value)
        self.smoothing = min(1.0, max(0.01, float(gp('smoothing').value)))
        self.min_update_trans = float(gp('min_update_trans').value)
        self.min_update_rot = float(gp('min_update_rot').value)
        self.min_update_period = 1.0 / max(1e-3, float(gp('max_update_rate').value))
        self.lidar_offset_x = float(gp('lidar_offset_x').value)
        if self.update_mode not in ('map', 'scan'):
            self.get_logger().warn(f"Unknown update_mode '{self.update_mode}', using 'map'.")
            self.update_mode = 'map'

        if not os.path.isfile(csv_path):
            raise FileNotFoundError(
                f"Map file '{csv_path}' not found. Pass it with "
                f"--ros-args -p csv_path:=/path/to/map.csv or set the SLAM_WS environment variable "
                f"to the workspace that contains map.csv.")
        self.csv_points = load_map_csv(csv_path, bool(gp('has_header').value))   # (N, 2), as saved
        self.get_logger().info(f'Loaded {len(self.csv_points)} points from {csv_path}')

        # T_map<-csv : anchors the saved map (identity until an initial pose arrives)
        self.anchor = (0.0, 0.0, 0.0)
        self.ref_points = self.csv_points.copy()      # reference map, "map" frame
        # C = T_odom<-map : odometry drift correction, updated recursively from ICP
        self.correction = (0.0, 0.0, 0.0)
        self.published_correction = None
        self.last_display_time = -1e9
        self.anchored = False
        self.init_received = False

        self.odom_buf = PoseBuffer(max_age=5.0)
        self.pose_buf = PoseBuffer(max_age=5.0)       # map-frame poses, for /scan_transformed
        self.scans = deque(maxlen=20)                 # recent scans, for /scan_transformed
        self.last_scan_shown = None                   # stamp of the last scan published there
        self.n_updates = 0

        latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.ref_pub = self.create_publisher(PointCloud2, '/map_reference', latched)
        self.pub = self.create_publisher(PointCloud2, '/map_pointcloud', latched)
        # reliable: RViz subscribes reliably by default and would receive nothing from a
        # best-effort publisher (a best-effort subscriber still receives from this one)
        self.scan_pub = self.create_publisher(
            PointCloud2, '/scan_transformed', QoSProfile(depth=5, reliability=QoSReliabilityPolicy.RELIABLE))

        self.odom_sub = self.create_subscription(
            Odometry, gp('odom_topic').value, self.odom_callback, odom_qos(50))
        self.init_pose = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.init_pose_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, gp('pose_topic').value, self.pose_callback, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, gp('scan_topic').value, self.scan_callback, qos_profile_sensor_data)

        self.tf_broadcaster = None
        if self.publish_tf:
            import tf2_ros
            self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
            self.tf_timer = self.create_timer(0.1, self.broadcast_tf)

        if self.require_initial_pose:
            self.get_logger().info('Waiting for /initialpose (RViz "2D Pose Estimate") before publishing the map.')
        else:
            # no initial pose yet: assume the robot starts where the map was recorded from
            self.anchored = True
            self.publish_reference()
            self.publish_display(force=True)
            self.get_logger().info('Map published (latched). Send /initialpose to re-anchor it.')

    # ------------------------------------------------------------------
    def odom_callback(self, msg):
        self.odom_buf.add(stamp_to_sec(msg.header.stamp),
                          msg.pose.pose.position.x, msg.pose.pose.position.y,
                          yaw_from_quaternion(msg.pose.pose.orientation))

    def init_pose_callback(self, msg):
        init = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                yaw_from_quaternion(msg.pose.pose.orientation))
        self.init_received = True
        self.get_logger().info(
            f'Initial pose received: x={init[0]:.3f}, y={init[1]:.3f}, yaw={init[2]:.3f}')

        # Eq. 4.1 moves the map into the robot frame:  p = R_i^T (p - t_i) = T_init^-1 p.
        # Two things the original node did not account for:
        #  * the robot is not necessarily at the odometry origin when the estimate is given, so
        #    the robot frame is carried on into the odometry frame:  T_odom * T_init^-1
        #  * the estimate is clicked on the map as it is displayed NOW (already anchored and
        #    drift corrected), not on the raw CSV, so the transform is applied on top of the
        #    current one instead of on the CSV points
        latest = self.odom_buf.latest()
        odom_now = latest[1] if latest is not None else (0.0, 0.0, 0.0)
        if latest is None:
            self.get_logger().warn('No odometry received yet: assuming the robot is at the odom origin.')
        shown = self.anchor                               # T_map<-csv (pose given in "map")
        if msg.header.frame_id.lstrip('/') != self.map_frame:
            shown = se2_compose(self.correction, self.anchor)   # T_odom<-csv (pose given in "odom")
        self.anchor = se2_compose(se2_compose(odom_now, se2_inverse(init)), shown)
        self.ref_points = se2_apply(self.anchor, self.csv_points)
        self.correction = (0.0, 0.0, 0.0)
        self.published_correction = None
        self.n_updates = 0
        self.anchored = True
        self.pose_buf.clear()                     # poses of the old anchoring do not apply any more

        self.publish_reference()
        self.publish_display(force=True)
        self.get_logger().info('Map transformed according to initial pose and republished')

    # ------------------------------------------------------------------
    def pose_callback(self, msg):
        """Recursive map update from a map-frame pose (ICP by default)."""
        if not self.anchored:
            return
        stamp = stamp_to_sec(msg.header.stamp)
        pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                yaw_from_quaternion(msg.pose.pose.orientation))
        if not all(math.isfinite(v) for v in pose):
            return

        # odometry at the stamp of the scan the pose was computed from - NOT "the latest odom"
        odom = self.odom_buf.lookup(stamp)
        if odom is None:
            self.get_logger().warn(
                'No odometry at the stamp of the map-frame pose; skipping map update.',
                throttle_duration_sec=5.0)
            return

        # C_k = T_odom(k) * T_icp(k)^-1
        measured = se2_compose(odom, se2_inverse(pose))

        # ICP increment of this step, (R, t) of  p+ = R^T (p- - t)   [report 4.1.1]
        inc = se2_compose(self.correction, se2_inverse(measured))

        # low-pass the correction: odometry drift changes slowly, ICP noise does not
        a = 1.0 if self.n_updates == 0 else self.smoothing
        self.correction = (
            self.correction[0] + a * (measured[0] - self.correction[0]),
            self.correction[1] + a * (measured[1] - self.correction[1]),
            float(wrap_angle(self.correction[2] + a * wrap_angle(measured[2] - self.correction[2]))),
        )
        self.n_updates += 1
        self.get_logger().debug(
            f'ICP increment: t=({inc[0]:.4f}, {inc[1]:.4f}) yaw={inc[2]:.4f} -> '
            f'map->odom correction ({self.correction[0]:.3f}, {self.correction[1]:.3f}, '
            f'{self.correction[2]:.3f})')

        if self.update_mode == 'map':
            self.publish_display()
        self.pose_buf.add(stamp, *pose)
        self.publish_transformed_scan()

    def scan_callback(self, msg):
        self.scans.append(msg)

    # ------------------------------------------------------------------
    def publish_transformed_scan(self):
        """
        The newest scan in the map frame, p_map = t + R p_scan (eq. 4.2), with (t, R) the
        map-frame pose at the stamp of that scan.
        """
        latest = self.pose_buf.latest()
        if latest is None or not self.scans:
            return
        t_pose = latest[0]
        scan, pose = None, None
        t_newest = stamp_to_sec(self.scans[-1].header.stamp)
        if abs(t_newest - t_pose) > 1.0:
            # scan and pose are stamped by clocks that cannot be compared: newest with newest
            scan, pose = self.scans[-1], latest[1]
        else:
            # the newest scan the pose is already known for (poses arrive ahead of the scans)
            for candidate in reversed(self.scans):
                if stamp_to_sec(candidate.header.stamp) <= t_pose + 0.02:
                    scan = candidate
                    break
            if scan is None:
                return
            pose = self.pose_buf.lookup(stamp_to_sec(scan.header.stamp), tolerance=0.1)
            if pose is None:
                return
        t_scan = stamp_to_sec(scan.header.stamp)
        if self.last_scan_shown is not None and 0.0 <= self.last_scan_shown - t_scan < 1.0:
            return                                              # already published
        self.last_scan_shown = t_scan

        pts = scan_to_points(scan, self.lidar_offset_x)         # base frame
        if len(pts) == 0:
            return
        pts = se2_apply(pose, pts)                              # map frame
        header = Header()
        header.stamp = scan.header.stamp
        header.frame_id = self.map_frame
        xyz = np.column_stack([pts, np.zeros(len(pts))]).astype(np.float32)
        self.scan_pub.publish(point_cloud2.create_cloud_xyz32(header, xyz))

    def _cloud(self, pts, frame):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame
        xyz = np.column_stack([pts, np.zeros(len(pts))]).astype(np.float32)
        return point_cloud2.create_cloud_xyz32(header, xyz)

    def publish_reference(self):
        self.ref_pub.publish(self._cloud(self.ref_points, self.map_frame))

    def publish_display(self, force=False):
        """Publish the map moved onto the scan (frame 'odom'); rate and change limited."""
        if self.update_mode == 'scan':
            # the map stays put; show it in its own frame
            if force:
                self.pub.publish(self._cloud(self.ref_points, self.map_frame))
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if not force:
            if now - self.last_display_time < self.min_update_period:
                return
            if self.published_correction is not None:
                d = se2_between(self.published_correction, self.correction)
                if math.hypot(d[0], d[1]) < self.min_update_trans and abs(d[2]) < self.min_update_rot:
                    return
        self.pub.publish(self._cloud(se2_apply(self.correction, self.ref_points), self.frame_id))
        self.published_correction = self.correction
        self.last_display_time = now

    def publish_map(self):
        """Kept for backwards compatibility with the original node."""
        self.publish_display(force=True)

    def broadcast_tf(self):
        """map -> odom, stamped with the robot's own clock (latest odometry stamp)."""
        if self.tf_broadcaster is None or not self.anchored:
            return
        latest = self.odom_buf.latest()
        if latest is None:
            return
        inv = se2_inverse(self.correction)              # T_map<-odom
        tf_msg = TransformStamped()
        sec = int(latest[0])
        tf_msg.header.stamp.sec = sec
        tf_msg.header.stamp.nanosec = int((latest[0] - sec) * 1e9)
        tf_msg.header.frame_id = self.map_frame
        tf_msg.child_frame_id = self.frame_id
        tf_msg.transform.translation.x = float(inv[0])
        tf_msg.transform.translation.y = float(inv[1])
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.z = math.sin(inv[2] / 2.0)
        tf_msg.transform.rotation.w = math.cos(inv[2] / 2.0)
        self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MapLoaderNode()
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
