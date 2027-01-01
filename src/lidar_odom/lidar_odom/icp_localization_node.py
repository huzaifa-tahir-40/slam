"""
ICP localisation: registers every (filtered) LiDAR scan against the reference
map and publishes the robot pose in the map frame (report section 4.1.3).

Topics
------
  in   /scan_filtered   sensor_msgs/LaserScan
  in   /odom_raw        nav_msgs/Odometry             (motion between scans -> initial guess;
                                                      MicroROS V2 topic, parameter odom_topic)
  in   /map_reference   sensor_msgs/PointCloud2       (static map from map_loader, latched)
  in   /ekf_pred        PoseWithCovarianceStamped     (optional initial guess)
  out  /icp/pose        PoseWithCovarianceStamped     (stamp = stamp of the scan)
  out  /icp/point       TransformStamped              (R, t with  p_map = R p_scan + t,  eq. 4.2)

Frames
------
The map published by map_loader is expressed in the frame "map", which by
construction coincides with the odometry frame at the moment the map was
(re)anchored by /initialpose.  Whenever a new reference map arrives the pose is
therefore re-initialised from the current odometry pose.
"""
import math

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped

from lidar_odom.icp import icp_2d, build_tree
from lidar_odom.se2 import (PoseBuffer, odom_qos, scan_to_points, se2_between, se2_compose, stamp_to_sec,
                            sweep_twist, wrap_angle, yaw_from_quaternion, quaternion_from_yaw)


class ICPLocalizationNode(Node):
    def __init__(self):
        super().__init__('icp_localization_node')

        # ---- parameters ----
        self.declare_parameter('scan_topic', '/scan_filtered')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('map_topic', '/map_reference')
        self.declare_parameter('pose_topic', '/icp/pose')
        self.declare_parameter('corres_point_topic', '/icp/point')
        self.declare_parameter('ekf_topic', '/ekf_pred')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_footprint')
        self.declare_parameter('use_ekf_guess', True)
        self.declare_parameter('downsample_step', 1)
        self.declare_parameter('max_iterations', 30)
        self.declare_parameter('tolerance', 1e-5)
        self.declare_parameter('max_correspondence_distance', 0.10)     # final gate [m]
        self.declare_parameter('coarse_correspondence_distance', 0.40)  # first gate [m]
        self.declare_parameter('robust_delta', 0.05)
        self.declare_parameter('min_inliers', 30)
        self.declare_parameter('min_fitness', 0.50)
        self.declare_parameter('max_jump_trans', 0.50)    # reject a result this far from the guess [m]
        self.declare_parameter('max_jump_rot', 0.60)      # ... or this far in heading [rad]
        self.declare_parameter('cov_inflation', 25.0)
        # Published covariance = cov_inflation * (Gauss-Newton covariance) + floor.  On the
        # recorded lab run the scan-to-scan scatter of the ICP pose is 6 mm / 4 mrad (1 sigma);
        # these values make the reported sigma about 9 mm / 4 mrad.
        self.declare_parameter('cov_floor_xy', 2.5e-5)    # (5 mm)^2
        self.declare_parameter('cov_floor_theta', 1.0e-5)   # (3.2 mrad)^2
        # base -> LiDAR along x [m].  MicroROS V2: from its robot file (read with probe_robot)
        self.declare_parameter('lidar_offset_x', -0.032)
        self.declare_parameter('deskew', False)           # see se2.scan_to_points
        self.declare_parameter('min_range', 0.12)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('publish_tf', False)

        gp = self.get_parameter
        self.scan_topic = gp('scan_topic').value
        self.odom_topic = gp('odom_topic').value
        self.map_topic = gp('map_topic').value
        self.pose_topic = gp('pose_topic').value
        self.corres_point_topic = gp('corres_point_topic').value
        self.ekf_topic = gp('ekf_topic').value
        self.frame_id = gp('frame_id').value
        self.child_frame_id = gp('child_frame_id').value
        self.use_ekf_guess = bool(gp('use_ekf_guess').value)
        self.downsample_step = max(1, int(gp('downsample_step').value))
        self.max_iterations = int(gp('max_iterations').value)
        self.tolerance = float(gp('tolerance').value)
        self.max_corr_dist = float(gp('max_correspondence_distance').value)
        self.coarse_corr_dist = float(gp('coarse_correspondence_distance').value)
        self.robust_delta = float(gp('robust_delta').value)
        self.min_inliers = int(gp('min_inliers').value)
        self.min_fitness = float(gp('min_fitness').value)
        self.max_jump_trans = float(gp('max_jump_trans').value)
        self.max_jump_rot = float(gp('max_jump_rot').value)
        self.cov_inflation = float(gp('cov_inflation').value)
        self.cov_floor_xy = float(gp('cov_floor_xy').value)
        self.cov_floor_theta = float(gp('cov_floor_theta').value)
        self.lidar_offset_x = float(gp('lidar_offset_x').value)
        self.deskew = bool(gp('deskew').value)
        self.min_range = float(gp('min_range').value)
        self.max_range = float(gp('max_range').value)
        self.publish_tf = bool(gp('publish_tf').value)

        # ---- state ----
        self.ref_points = None          # map points, map frame
        self.ref_tree = None            # KD-tree of the map (built once per map)
        self.pose = None                # last accepted pose (x, y, theta) in the map frame
        self.pose_odom = None           # odometry pose at the stamp of that scan
        self.odom_buf = PoseBuffer(max_age=5.0)
        self.odom_twist = (0.0, 0.0)
        self.ekf_pose = None            # (stamp, (x, y, theta))
        self.bad_count = 0
        self.R = None                   # last scan -> map rotation / translation (for /icp/point)
        self.t = None

        # ---- pub/sub ----
        # The map is published once with TRANSIENT_LOCAL durability.  A default (volatile)
        # subscription never receives a latched message that was published before it
        # connected, so the node could sit there forever without a map.
        map_qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.create_subscription(PointCloud2, self.map_topic, self.map_callback, map_qos)
        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self.scan_callback, qos_profile_sensor_data)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, odom_qos(50))
        self.ekf_sub = self.create_subscription(
            PoseWithCovarianceStamped, self.ekf_topic, self.ekf_callback, 10)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, self.pose_topic, 10)
        self.point_pub = self.create_publisher(TransformStamped, self.corres_point_topic, 10)

        if self.publish_tf:
            import tf2_ros
            self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.get_logger().info(
            f'ICP localization node up. scan={self.scan_topic} map={self.map_topic} '
            f'-> pose={self.pose_topic} (frame={self.frame_id}). Waiting for the map.')

    # ------------------------------------------------------------------
    def odom_callback(self, msg: Odometry):
        self.odom_buf.add(stamp_to_sec(msg.header.stamp),
                          msg.pose.pose.position.x, msg.pose.pose.position.y,
                          yaw_from_quaternion(msg.pose.pose.orientation))
        self.odom_twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def ekf_callback(self, msg: PoseWithCovarianceStamped):
        self.ekf_pose = (stamp_to_sec(msg.header.stamp),
                         (msg.pose.pose.position.x, msg.pose.pose.position.y,
                          yaw_from_quaternion(msg.pose.pose.orientation)))

    def map_callback(self, msg: PointCloud2):
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y'), skip_nans=True)
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        if len(pts) < self.min_inliers:
            self.get_logger().error(f'Reference map has only {len(pts)} points - ignored.')
            return
        self.ref_points = pts
        self.ref_tree = build_tree(pts)
        # a new reference map means the map frame was (re)anchored: start again from odometry
        self.pose = None
        self.pose_odom = None
        self.ekf_pose = None
        self.bad_count = 0
        self.get_logger().info(f'Map received: {len(pts)} points loaded as ICP reference.')

    # ------------------------------------------------------------------
    def _run_icp(self, points, guess):
        return icp_2d(
            points, self.ref_tree, self.ref_points,
            init_xytheta=guess,
            max_iterations=self.max_iterations,
            tolerance=self.tolerance,
            max_corr_dist=self.max_corr_dist,
            coarse_corr_dist=self.coarse_corr_dist,
            robust_delta=self.robust_delta,
            min_inliers=self.min_inliers,
        )

    def _good(self, res, guess):
        if res.fitness < self.min_fitness or res.n_inliers < self.min_inliers:
            return False
        if not np.isfinite(res.rmse):
            return False
        jump = math.hypot(res.x - guess[0], res.y - guess[1])
        rot = abs(float(wrap_angle(res.theta - guess[2])))
        return jump <= self.max_jump_trans and rot <= self.max_jump_rot

    def scan_callback(self, msg: LaserScan):
        if self.ref_tree is None:
            self.get_logger().warn('Waiting for the reference map...', throttle_duration_sec=5.0)
            return

        stamp = stamp_to_sec(msg.header.stamp)
        odom_now = self.odom_buf.lookup(stamp)
        if odom_now is None and self.pose is None:
            self.get_logger().warn('Waiting for odometry...', throttle_duration_sec=5.0)
            return

        twist = sweep_twist(self.odom_buf, msg, self.odom_twist) if self.deskew else None
        points = scan_to_points(msg, self.lidar_offset_x, twist, self.min_range, self.max_range)
        if self.downsample_step > 1:
            points = points[::self.downsample_step]
        if len(points) < self.min_inliers:
            self.get_logger().warn('Too few valid scan points, skipping.', throttle_duration_sec=5.0)
            return

        # ---- initial guesses, all expressed in the map frame AT THE SCAN STAMP ----
        guesses = []
        if self.pose is None:
            # freshly anchored map: map frame == odom frame at this instant
            guesses.append(odom_now)
        else:
            # previous ICP pose moved by the odometry increment between the two scans
            chain = self.pose
            if odom_now is not None and self.pose_odom is not None:
                chain = se2_compose(self.pose, se2_between(self.pose_odom, odom_now))
            if self.use_ekf_guess and self.ekf_pose is not None and odom_now is not None:
                t_e, p_e = self.ekf_pose
                odom_e = self.odom_buf.lookup(t_e)
                if odom_e is not None and abs(stamp - t_e) < 1.0:
                    # the EKF pose belongs to another instant: carry it to the scan stamp
                    guesses.append(se2_compose(p_e, se2_between(odom_e, odom_now)))
            guesses.append(chain)

        best, best_guess = None, None
        for g in guesses:
            res = self._run_icp(points, g)
            if best is None or (res.fitness, -res.rmse) > (best.fitness, -best.rmse):
                best, best_guess = res, g
            if self._good(res, g):
                break                       # first guess was fine, no need to try the other

        if not self._good(best, best_guess):
            self.bad_count += 1
            self.get_logger().warn(
                f'ICP rejected (fitness={best.fitness:.2f}, inliers={best.n_inliers}, '
                f'converged={best.converged}); keeping the odometry-propagated pose.',
                throttle_duration_sec=2.0)
            # do NOT publish a pose that did not match the map: dead-reckon instead so the
            # next scan still starts from a sensible guess
            if self.pose is not None:
                self.pose = guesses[-1]
                self.pose_odom = odom_now if odom_now is not None else self.pose_odom
            return

        self.bad_count = 0
        self.pose = (best.x, best.y, best.theta)
        self.pose_odom = odom_now

        cov = best.cov * self.cov_inflation
        if not best.converged:
            cov = cov * 4.0                 # usable but the iteration limit was hit
        cov = cov + np.diag([self.cov_floor_xy, self.cov_floor_xy, self.cov_floor_theta])

        # scan -> map transform (eq. 4.2): compose the base pose with the LiDAR mounting offset
        scan_pose = se2_compose(self.pose, (self.lidar_offset_x, 0.0, 0.0))
        c, s = math.cos(scan_pose[2]), math.sin(scan_pose[2])
        self.R = np.array([[c, -s], [s, c]])
        self.t = np.array([scan_pose[0], scan_pose[1]])

        self.get_logger().debug(
            f'ICP fitness={best.fitness:.2f} inliers={best.n_inliers} rmse={best.rmse:.3f} '
            f'iterations={best.iterations} converged={best.converged}')
        self._publish_pose(msg.header.stamp, self.pose, cov, msg.header.frame_id)
        if self.publish_tf:
            self._broadcast_tf(msg.header.stamp, self.pose)

    # ------------------------------------------------------------------
    def _publish_pose(self, stamp, xytheta, cov3x3, scan_frame):
        x, y, theta = xytheta
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id

        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(theta)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        # 6x6 row-major covariance: [x y z rot_x rot_y rot_z]
        C = np.zeros((6, 6))
        LARGE = 1e6  # convention for "not observed" dims in a 2D pose source
        C[2, 2] = LARGE   # z
        C[3, 3] = LARGE   # roll
        C[4, 4] = LARGE   # pitch
        C[0, 0] = cov3x3[0, 0]
        C[0, 1] = C[1, 0] = cov3x3[0, 1]
        C[1, 1] = cov3x3[1, 1]
        C[0, 5] = C[5, 0] = cov3x3[0, 2]
        C[1, 5] = C[5, 1] = cov3x3[1, 2]
        C[5, 5] = cov3x3[2, 2]
        msg.pose.covariance = C.flatten().tolist()
        self.pose_pub.publish(msg)

        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.frame_id
        tf_msg.child_frame_id = scan_frame if scan_frame else 'base_scan'
        tf_msg.transform.translation.x = float(self.t[0])
        tf_msg.transform.translation.y = float(self.t[1])
        tf_msg.transform.translation.z = 0.0
        yaw = math.atan2(self.R[1, 0], self.R[0, 0])
        tf_msg.transform.rotation.x = 0.0
        tf_msg.transform.rotation.y = 0.0
        tf_msg.transform.rotation.z = math.sin(yaw / 2.0)
        tf_msg.transform.rotation.w = math.cos(yaw / 2.0)
        self.point_pub.publish(tf_msg)

    # ------------------------------------------------------------------
    def _broadcast_tf(self, stamp, xytheta):
        x, y, theta = xytheta
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.frame_id
        tf_msg.child_frame_id = self.child_frame_id
        tf_msg.transform.translation.x = float(x)
        tf_msg.transform.translation.y = float(y)
        tf_msg.transform.translation.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(theta)
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ICPLocalizationNode()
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
