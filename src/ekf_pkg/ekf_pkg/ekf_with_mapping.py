"""
EKF localisation that uses the map directly as measurement (second filter of the project).

Prediction is the odometry model of ekf_node (section 6.1.4.1).  The correction does not take
the ICP pose: every LiDAR return is compared, in polar coordinates, with the map.

Measurement model
-----------------
A ray leaves the sensor at  s = [x + d cos(theta), y + d sin(theta)]  (d = LiDAR offset) in the
direction  u = [cos(theta + phi_i), sin(theta + phi_i)],  phi_i being the bearing of the ray.
Every return is associated with the nearest map point l_i ("landmark").

(a) l_i lies on a wall (its neighbours form a line with normal n_i).  The range the sensor
    should measure is the distance to that wall along the ray:

        h_i(x) = n_i . (l_i - s) / (n_i . u)                     (ray / wall intersection)
        z_i = r_i
        H_i = dh_i/dx = [ -n_x/c,  -n_y/c,  -d (n . ds/dtheta)/c - h_i (n . u')/c ],   c = n . u
        R_i = sigma_r^2 + (dh_i/dphi)^2 sigma_phi^2              range noise + bearing noise seen
                                                                  through the incidence angle

(b) l_i is an isolated object (table leg, clutter): range and bearing of the point itself,

        h_i(x) = [ |l_i - s| ,  atan2(l_y - s_y, l_x - s_x) - theta ],     z_i = [r_i, phi_i]

Two things were wrong with the original correction:

  * It used model (b) for everything.  The nearest point of a wall is (almost) never the point
    the ray actually hit - it just slides along the wall with the robot - so most of the
    innovation was association error, the bearing residual (weighted 30 times stronger than
    the range) said "do not move", and the filter corrected only a few percent of its error
    per scan.  The association gate of 1 m did the rest.
  * All innovations were computed at the prior state and then applied one after the other,
    one Kalman update per ray: every ray "corrected" the same error again and the covariance
    shrank as if 200 independent sensors had been read.

Here all returns of one scan are fused in ONE update (information form of the iterated EKF):

    P+^-1 = P-^-1 + sum_i H_i^T H_i / R_i
    x+    = x-    + P+ sum_i H_i^T (z_i - h_i(x-)) / R_i

Topics
------
  in   /scan_filtered   sensor_msgs/LaserScan
  in   /map_reference   sensor_msgs/PointCloud2   (anchored map from map_loader, latched)
  in   /odom, /joint_states, /initialpose          as ekf_node
  out  /ekf_pred_map    PoseWithCovarianceStamped  (frame "map")
  out  /ekf_param       Float64MultiArray  [K (9), innovation (3), NIS, accepted] where K and the
                        innovation are those of the pose measurement the scan is equivalent to
  out  /ekf_vel         Vector3
"""
import math

import numpy as np
from scipy.spatial import cKDTree

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2

from ekf_pkg.ekf_node import EKF
from ekf_pkg.utils import se2_between, se2_compose, se2_inverse, stamp_to_sec, symmetrize, wrap_angle


def estimate_normals(points, tree, radius=0.12, max_neighbors=30, min_neighbors=4):
    """
    Wall direction around every map point: principal axes of its neighbours within `radius`.

    Returns (normals (N, 2), ok (N,)); ok is False where the neighbourhood is not a line
    (corners, clutter, isolated points) - those points are not used as landmarks.
    """
    n = len(points)
    k = min(max_neighbors, n)
    dist, idx = tree.query(points, k=k, distance_upper_bound=radius)
    if k == 1:
        dist, idx = dist[:, None], idx[:, None]
    valid = np.isfinite(dist)                                   # missing neighbours have dist = inf
    safe = np.where(valid, idx, 0)
    nb = points[safe]                                           # (N, k, 2)
    w = valid.astype(float)
    cnt = np.maximum(w.sum(axis=1), 1.0)
    mean = (nb * w[:, :, None]).sum(axis=1) / cnt[:, None]
    dlt = (nb - mean[:, None, :]) * w[:, :, None]
    cxx = (dlt[:, :, 0] ** 2).sum(axis=1) / cnt
    cyy = (dlt[:, :, 1] ** 2).sum(axis=1) / cnt
    cxy = (dlt[:, :, 0] * dlt[:, :, 1]).sum(axis=1) / cnt
    # eigen-decomposition of the 2x2 covariance in closed form
    half_tr = 0.5 * (cxx + cyy)
    disc = np.sqrt(np.maximum(half_tr ** 2 - (cxx * cyy - cxy ** 2), 0.0))
    lam_max, lam_min = half_tr + disc, half_tr - disc
    ang = 0.5 * np.arctan2(2.0 * cxy, cxx - cyy)                # direction of the wall
    normals = np.column_stack([-np.sin(ang), np.cos(ang)])
    ok = (cnt >= min_neighbors) & (lam_max > 1e-8) & (lam_min < 0.15 * lam_max)
    return normals, ok


class EKFMap(EKF):

    NODE_NAME = 'ekf_map_node'
    OUTPUT_TOPIC = '/ekf_pred_map'

    def setup_measurement(self):
        self.declare_parameter('scan_topic', '/scan_filtered')
        self.declare_parameter('map_topic', '/map_reference')
        self.declare_parameter('lidar_offset_x', -0.032)       # d [m]
        # Measurement noise: variance of the range [m^2] and of the bearing [rad^2] of one return.
        # The range value is larger than the sensor noise (1-2 cm) on purpose: the errors of
        # neighbouring rays are not independent (same map error).  (5 cm)^2 makes the ~120
        # returns of one scan carry about the information of one ICP pose (6 mm, measured on
        # the recorded lab run); with the true 1-2 cm the filter would trust a scan 10x too much.
        self.declare_parameter('r_range', 2.5e-3)              # (5 cm)^2
        self.declare_parameter('r_bearing', 0.0006046)         # (1.4 deg)^2
        # A return is only used if a map point lies this close to where the filter expects it.
        # (The original gate of 1 m paired every return with *some* map point.)
        self.declare_parameter('max_association_distance', 0.12)
        self.declare_parameter('max_incidence_deg', 75.0)      # grazing rays are dropped
        self.declare_parameter('normal_radius', 0.12)          # neighbourhood for the wall direction [m]
        self.declare_parameter('max_points', 120)              # returns used per scan
        self.declare_parameter('min_points', 20)
        self.declare_parameter('min_matched_fraction', 0.30)
        self.declare_parameter('iterations', 3)                # re-linearisations per scan (IEKF)
        self.declare_parameter('huber_k', 2.0)                 # robust weight threshold [sigma]
        self.declare_parameter('max_jump_trans', 0.30)         # sanity bound on one correction [m]
        self.declare_parameter('max_jump_rot', 0.35)           # [rad]
        self.declare_parameter('min_range', 0.12)
        self.declare_parameter('max_range', 8.0)

        gp = self.get_parameter
        self.d = float(gp('lidar_offset_x').value)
        self.r_range = float(gp('r_range').value)
        self.r_bearing = float(gp('r_bearing').value)
        self.max_association_distance = float(gp('max_association_distance').value)
        self.min_cos_incidence = math.cos(math.radians(float(gp('max_incidence_deg').value)))
        self.normal_radius = float(gp('normal_radius').value)
        self.max_points = max(10, int(gp('max_points').value))
        self.min_points = int(gp('min_points').value)
        self.min_matched_fraction = float(gp('min_matched_fraction').value)
        self.iterations = max(1, int(gp('iterations').value))
        self.huber_k = float(gp('huber_k').value)
        self.max_jump_trans = float(gp('max_jump_trans').value)
        self.max_jump_rot = float(gp('max_jump_rot').value)
        self.min_range = float(gp('min_range').value)
        self.max_range = float(gp('max_range').value)

        self.landmarks = None           # (N, 2) map points, map frame
        self.normals = None             # (N, 2) wall normal at every map point
        self.is_wall = None             # (N,)  True where the map is locally a line
        self.tree = None
        self.last_scan_stamp = None

        map_qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.create_subscription(PointCloud2, gp('map_topic').value, self.map_callback, map_qos)
        self.lidar_sub = self.create_subscription(
            LaserScan, gp('scan_topic').value, self.lidar_callback, qos_profile_sensor_data)

    def _reset(self, pose, stamp):
        super()._reset(pose, stamp)
        self.last_scan_stamp = None

    def map_callback(self, msg):
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y'), skip_nans=True)
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        if len(pts) < self.min_points:
            self.get_logger().error(f'Map has only {len(pts)} points - ignored.')
            return
        self.tree = cKDTree(pts)        # nearest neighbour in O(log N) instead of O(N) per ray
        self.landmarks = pts
        self.normals, self.is_wall = estimate_normals(pts, self.tree, self.normal_radius)
        self.get_logger().info(
            f'Loaded {len(pts)} map landmarks ({int(self.is_wall.sum())} on walls, '
            f'{int((~self.is_wall).sum())} on isolated objects).')

    # ======================
    # Correction
    # ======================

    def lidar_callback(self, msg):
        if not self.initialized:
            return
        if self.tree is None:
            self.get_logger().warn('Waiting for the map...', throttle_duration_sec=5.0)
            return
        stamp = stamp_to_sec(msg.header.stamp)
        if self.last_scan_stamp is not None and stamp <= self.last_scan_stamp:
            return
        self.last_scan_stamp = stamp

        ranges = np.asarray(msg.ranges, dtype=np.float64)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges > self.min_range) & (ranges < self.max_range)
        ranges, angles = ranges[valid], angles[valid]
        if len(ranges) < self.min_points:
            return
        step = int(math.ceil(len(ranges) / self.max_points))
        ranges, angles = ranges[::step], angles[::step]

        # The scan belongs to the instant of its stamp.  Correct the pose the filter had THEN and
        # carry the corrected pose forward with the motion integrated since.
        delta = None
        x_prior = self.f_est.copy()
        if self.compensate_latency:
            dr_then = self.dr_buf.lookup(stamp)
            if dr_then is not None:
                delta = se2_between(dr_then, self.dr_pose)
                x_prior = np.array(se2_compose(tuple(self.f_est), se2_inverse(delta)))

        result = self.ekf_correction(x_prior, self.sigma, ranges, angles)
        if result is None:
            self.accepted = 0.0
            self.reject_count += 1
            self.get_logger().warn(
                'Scan could not be matched with the map; keeping the odometry prediction.',
                throttle_duration_sec=2.0)
            if self.reject_count > 10 * self.max_rejects:
                # lost: let the next scans pull harder
                self.sigma = self.sigma + self.P0
                self.reject_count = 0
            return
        x_post, P_post = result
        if delta is not None:
            x_post = np.array(se2_compose(tuple(x_post), delta))
        self.f_est = x_post
        self.f_est[2] = wrap_angle(self.f_est[2])
        self.sigma = P_post
        self.reject_count = 0
        self.accepted = 1.0
        self.publish_pose()

    def ekf_correction(self, x_prior, P_prior, r, phi):
        """Iterated EKF update with all returns of one scan.  Returns (x+, P+) or None."""
        d = self.d
        P_inv = np.linalg.inv(P_prior)
        x = np.array(x_prior, dtype=float)

        Rr, Rb = self.r_range, self.r_bearing
        k_h = self.huber_k

        for _ in range(self.iterations):
            c, s = math.cos(x[2]), math.sin(x[2])
            sx, sy = x[0] + d * c, x[1] + d * s                 # sensor position
            a = phi + x[2]
            ux, uy = np.cos(a), np.sin(a)                       # ray directions
            pts = np.column_stack([sx + r * ux, sy + r * uy])   # where the returns are, map frame

            # data association: map point closest to every return
            dist, idx = self.tree.query(pts)
            ok = dist < self.max_association_distance
            idx = np.where(ok, idx, 0)
            lm_all = self.landmarks[idx]
            n_all = self.normals[idx]
            wall = ok & self.is_wall[idx]
            point = ok & ~self.is_wall[idx]
            cos_all = n_all[:, 0] * ux + n_all[:, 1] * uy       # n . u
            wall &= np.abs(cos_all) > self.min_cos_incidence    # grazing rays are dropped
            n_used = int(wall.sum() + point.sum())
            if n_used < self.min_points or n_used < self.min_matched_fraction * len(r):
                return None

            Lam_z = np.zeros((3, 3))                            # sum H^T R^-1 H
            g = np.zeros(3)                                     # sum H^T R^-1 nu
            nis_sum, nis_cnt = 0.0, 0

            # ---- returns from walls: expected range along the ray (1 measurement per return) ----
            if wall.any():
                lm, n, cos_inc = lm_all[wall], n_all[wall], cos_all[wall]
                uxw, uyw = ux[wall], uy[wall]
                h = (n[:, 0] * (lm[:, 0] - sx) + n[:, 1] * (lm[:, 1] - sy)) / cos_inc
                nu = r[wall] - h                                # innovation  z - h(x)
                n_du = -n[:, 0] * uyw + n[:, 1] * uxw           # n . du/dtheta
                dh_dphi = -h * n_du / cos_inc
                H = np.column_stack([
                    -n[:, 0] / cos_inc,
                    -n[:, 1] / cos_inc,
                    -d * (-n[:, 0] * s + n[:, 1] * c) / cos_inc + dh_dphi,
                ])
                R = Rr + dh_dphi ** 2 * Rb
                # robust (Huber) weights: returns from objects that are not in the map count less
                e = np.abs(nu) / np.sqrt(R)
                w = np.where(e <= k_h, 1.0, k_h / np.maximum(e, 1e-12)) / R
                Lam_z += (H.T * w) @ H
                g += H.T @ (w * nu)
                S = np.einsum('ij,jk,ik->i', H, P_prior, H) + R
                nis_sum += float(np.sum(nu ** 2 / S))
                nis_cnt += len(nu)

            # ---- returns from isolated objects: range and bearing of the map point itself ----
            if point.any():
                lm = lm_all[point]
                dx, dy = lm[:, 0] - sx, lm[:, 1] - sy
                rh = np.maximum(np.hypot(dx, dy), 1e-3)
                nu_r = r[point] - rh
                nu_b = wrap_angle(phi[point] - (np.arctan2(dy, dx) - x[2]))
                Hr = np.column_stack([-dx / rh, -dy / rh, d * (dx * s - dy * c) / rh])
                Hb = np.column_stack([dy / rh ** 2, -dx / rh ** 2,
                                      -1.0 - d * (dx * c + dy * s) / rh ** 2])
                # bearing noise seen at the landmark: at least the association error of a point map
                Rbp = Rb + Rr / rh ** 2
                e = np.sqrt(nu_r ** 2 / Rr + nu_b ** 2 / Rbp)
                w = np.where(e <= k_h, 1.0, k_h / np.maximum(e, 1e-12))
                Lam_z += (Hr.T * (w / Rr)) @ Hr + (Hb.T * (w / Rbp)) @ Hb
                g += Hr.T @ (w * nu_r / Rr) + Hb.T @ (w * nu_b / Rbp)
                Sr = np.einsum('ij,jk,ik->i', Hr, P_prior, Hr) + Rr
                Sb = np.einsum('ij,jk,ik->i', Hb, P_prior, Hb) + Rbp
                nis_sum += float(np.sum(nu_r ** 2 / Sr + nu_b ** 2 / Sb))
                nis_cnt += 2 * len(nu_r)

            # the innovations were evaluated at x, the prior mean is x_prior (iterated EKF)
            lin = x - x_prior
            lin[2] = wrap_angle(lin[2])
            b = g + Lam_z @ lin
            Lam = P_inv + Lam_z
            x_new = x_prior + np.linalg.solve(Lam, b)
            x_new[2] = wrap_angle(x_new[2])
            x = x_new

        corr = x - x_prior
        corr[2] = wrap_angle(corr[2])
        if math.hypot(corr[0], corr[1]) > self.max_jump_trans or abs(corr[2]) > self.max_jump_rot:
            return None

        P_post = symmetrize(np.linalg.inv(Lam))

        # ---- diagnostics (same layout as ekf_node) ----
        # mean normalised innovation squared per scalar measurement, S = H P H^T + R  (about 1)
        self.nis = nis_sum / max(nis_cnt, 1)
        # the scan acts like one pose measurement with information Lam_z:
        #   x+ = x- + K (pose innovation),  K = P+ Lam_z
        self.K = P_post @ Lam_z
        self.innovation = np.linalg.lstsq(Lam_z, b, rcond=None)[0]
        return x, P_post


def main(args=None):
    rclpy.init(args=args)
    node = EKFMap()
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
