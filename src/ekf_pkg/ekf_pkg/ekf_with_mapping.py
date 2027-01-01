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

Finding the map again
---------------------
A return is only compared with the map when a map point lies within max_association_distance
(12 cm) of where the filter expects it.  That keeps wrong pairings out, but it also means that
a pose which is wrong by more than a few degrees or centimetres cannot be corrected any more:
nothing pairs, the scan is dropped and the filter repeats the odometry for good (MicroROS V2
run of 2027-01-01, after the wheels had slipped against an obstacle).  A start pose that is a
little off is corrected only very slowly for the same reason.

So when the scans have not fitted the map for `recover_after` scans in a row, the node searches
for a pose nearby at which they do (relocalise): the pairing distance is opened to 2, 4 and 8
times the normal one and closed again step by step, and if that is not enough the same is tried
from other headings.  The pose found is only taken when clearly more of the scan lies on the
map there than at the present pose; otherwise nothing changes.

Topics
------
  in   /scan_filtered   sensor_msgs/LaserScan
  in   /map_reference   sensor_msgs/PointCloud2   (anchored map from map_loader, latched)
  in   /odom_raw (MicroROS V2 odometry), /imu, /joint_states, /initialpose    as ekf_node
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
        # ---- finding the map again (see the module text) ----
        self.declare_parameter('recover', True)
        self.declare_parameter('recover_after', 10)            # scans in a row that do not fit
        self.declare_parameter('recover_period', 1.0)          # at most one search per this time [s]
        # a scan "does not fit" when less than this fraction of it lies on the map
        self.declare_parameter('poor_matched_fraction', 0.5)
        # a new pose is only taken if at least this fraction of the scan lies on the map there ...
        self.declare_parameter('recover_min_fraction', 0.65)
        # ... and this much more than at the present pose
        self.declare_parameter('recover_min_gain', 0.15)
        self.declare_parameter('recover_gate_steps', [2.0, 4.0, 8.0])   # x max_association_distance
        # the search stays this close to the present pose: further away another part of the
        # room can look the same (a rectangular room fits itself turned by 180 degrees)
        self.declare_parameter('recover_max_trans', 0.75)      # [m]
        self.declare_parameter('recover_max_rot_deg', 90.0)    # [deg]
        self.declare_parameter('recover_heading_step_deg', 15.0)        # 0: do not try other headings
        # two different poses that fit within this of each other: undecided, nothing is changed
        self.declare_parameter('recover_ambiguity', 0.08)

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
        self.recover = bool(gp('recover').value)
        self.recover_after = max(1, int(gp('recover_after').value))
        self.recover_period = float(gp('recover_period').value)
        self.poor_fraction = float(gp('poor_matched_fraction').value)
        self.recover_min_fraction = float(gp('recover_min_fraction').value)
        self.recover_min_gain = float(gp('recover_min_gain').value)
        self.recover_gate_steps = sorted(float(s) for s in gp('recover_gate_steps').value if float(s) > 1.0)
        self.recover_max_trans = float(gp('recover_max_trans').value)
        self.recover_max_rot = math.radians(float(gp('recover_max_rot_deg').value))
        self.recover_heading_step = math.radians(float(gp('recover_heading_step_deg').value))
        self.recover_ambiguity = float(gp('recover_ambiguity').value)
        self.recover_wait = self.recover_period     # grows while searches find nothing
        self.poor_count = 0             # scans in a row that did not fit the map
        self.last_recover_try = None    # stamp of the last search
        self.last_fraction = float('nan')   # part of the last scan that lay on the map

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
        self.poor_count = 0
        self.last_recover_try = None
        self.recover_wait = self.recover_period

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

        # Does the scan fit the map where the filter believes the robot is?
        poor = result is None or self.last_fraction < self.poor_fraction
        if poor:
            self.poor_count += 1
        else:
            self.poor_count = 0
            self.recover_wait = self.recover_period
        if (self.recover and self.poor_count >= self.recover_after
                and (self.last_recover_try is None
                     or abs(stamp - self.last_recover_try) >= self.recover_wait)):
            self.last_recover_try = stamp
            found = self.relocalise(x_prior, ranges, angles)
            if found is None:
                # nothing better nearby: look again, but less and less often
                self.recover_wait = min(2.0 * self.recover_wait, 8.0 * self.recover_period)
            else:
                self.recover_wait = self.recover_period
                x_new, f_old, f_new = found
                moved = x_new - x_prior
                self.get_logger().warn(
                    f'Found the map again: pose corrected by {math.hypot(moved[0], moved[1]):.2f} m and '
                    f'{math.degrees(wrap_angle(moved[2])):+.0f} deg ({100 * f_old:.0f} % of the scan lay '
                    f'on the map before, {100 * f_new:.0f} % now).')
                # a fresh guess: start again from the initial uncertainty
                self.K = np.eye(3)
                self.innovation = np.array([moved[0], moved[1], wrap_angle(moved[2])])
                self.nis = float('nan')
                self.poor_count = 0
                result = (x_new, self.P0.copy())
                self.last_fraction = f_new

        if result is None:
            self.accepted = 0.0
            self.reject_count += 1
            self.get_logger().warn(
                'Scan could not be matched with the map; keeping the odometry prediction.',
                throttle_duration_sec=2.0)
            if not self.recover and self.reject_count > 10 * self.max_rejects:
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

    def linearise(self, x, r, phi, gate, P_prior=None):
        """
        Compare the returns (r, phi) with the map at pose x, pairing within `gate` metres.

        Returns (Lam_z, g, nis_sum, nis_cnt, fraction): the information sum H^T R^-1 H, the
        gradient sum H^T R^-1 (z - h(x)), the sums for the NIS (only with P_prior) and the part
        of the returns that has a map point within the gate.  Lam_z is None when too few
        returns pair for an update.
        """
        d = self.d
        Rr, Rb = self.r_range, self.r_bearing
        k_h = self.huber_k

        c, s = math.cos(x[2]), math.sin(x[2])
        sx, sy = x[0] + d * c, x[1] + d * s                 # sensor position
        a = phi + x[2]
        ux, uy = np.cos(a), np.sin(a)                       # ray directions
        pts = np.column_stack([sx + r * ux, sy + r * uy])   # where the returns are, map frame

        # data association: map point closest to every return
        dist, idx = self.tree.query(pts)
        ok = dist < gate
        fraction = float(ok.mean())
        idx = np.where(ok, idx, 0)
        lm_all = self.landmarks[idx]
        n_all = self.normals[idx]
        wall = ok & self.is_wall[idx]
        point = ok & ~self.is_wall[idx]
        cos_all = n_all[:, 0] * ux + n_all[:, 1] * uy       # n . u
        wall &= np.abs(cos_all) > self.min_cos_incidence    # grazing rays are dropped
        n_used = int(wall.sum() + point.sum())
        if n_used < self.min_points or n_used < self.min_matched_fraction * len(r):
            return None, None, 0.0, 0, fraction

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
            if P_prior is not None:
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
            if P_prior is not None:
                Sr = np.einsum('ij,jk,ik->i', Hr, P_prior, Hr) + Rr
                Sb = np.einsum('ij,jk,ik->i', Hb, P_prior, Hb) + Rbp
                nis_sum += float(np.sum(nu_r ** 2 / Sr + nu_b ** 2 / Sb))
                nis_cnt += 2 * len(nu_r)

        return Lam_z, g, nis_sum, nis_cnt, fraction

    def ekf_correction(self, x_prior, P_prior, r, phi):
        """Iterated EKF update with all returns of one scan.  Returns (x+, P+) or None."""
        P_inv = np.linalg.inv(P_prior)
        x = np.array(x_prior, dtype=float)
        gate = self.max_association_distance

        for it in range(self.iterations):
            Lam_z, g, nis_sum, nis_cnt, fraction = self.linearise(x, r, phi, gate, P_prior)
            if it == 0:
                self.last_fraction = fraction       # how well the scan fits at the predicted pose
            if Lam_z is None:
                return None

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

    # ======================
    # Finding the map again
    # ======================

    def fraction_on_map(self, x, r, phi, gate):
        """Part of the returns that has a map point within `gate` metres when the robot is at x."""
        c, s = math.cos(x[2]), math.sin(x[2])
        a = phi + x[2]
        pts = np.column_stack([x[0] + self.d * c + r * np.cos(a), x[1] + self.d * s + r * np.sin(a)])
        dist, _ = self.tree.query(pts)
        return float((dist < gate).mean())

    def align(self, x0, r, phi, gates, iterations=5):
        """
        Fit the scan to the map starting from x0, without a prior (Gauss-Newton on the same
        residuals as the filter update), with the pairing distance closing from gates[0] to
        gates[-1].  Returns the pose.
        """
        x = np.array(x0, dtype=float)
        # light damping: keeps the step finite where the scan does not fix a direction
        # (a single wall says nothing about the position along it)
        damping = np.diag([1.0 / 0.5 ** 2, 1.0 / 0.5 ** 2, 1.0 / 1.0 ** 2])
        for gate in gates:
            for _ in range(iterations):
                Lam_z, g, _, _, _ = self.linearise(x, r, phi, gate)
                if Lam_z is None:
                    break
                step = np.linalg.solve(Lam_z + damping, g)
                x = x + step
                x[2] = wrap_angle(x[2])
                if math.hypot(step[0], step[1]) < 1e-4 and abs(step[2]) < 1e-4:
                    break
        return x

    def relocalise(self, x0, r, phi):
        """
        Search near x0 for a pose at which the scan lies on the map.

        Returns (pose, fraction at x0, fraction at the pose) or None when no pose is clearly
        better than x0, or when two different poses fit equally well - the caller then leaves
        the filter as it is.
        """
        base = self.max_association_distance
        f_old = self.fraction_on_map(x0, r, phi, base)
        found = []                              # (fraction, pose), in the order tried

        def consider(x):
            if math.hypot(x[0] - x0[0], x[1] - x0[1]) > self.recover_max_trans \
                    or abs(wrap_angle(x[2] - x0[2])) > self.recover_max_rot:
                return -1.0
            f = self.fraction_on_map(x, r, phi, base)
            found.append((f, x))
            return f

        def good(f):
            return f >= self.recover_min_fraction and f >= f_old + self.recover_min_gain

        # 1. from the present pose, pairing distance opened step by step: the nearest fit
        for k in range(len(self.recover_gate_steps)):
            gates = [base * s for s in reversed(self.recover_gate_steps[:k + 1])] + [base]
            x = self.align(x0, r, phi, gates)
            if good(consider(x)):
                return x, f_old, found[-1][0]

        # 2. other headings: the few that put most of the scan near the map, each fitted
        if self.recover_heading_step > 1e-3 and self.recover_gate_steps:
            n = int(self.recover_max_rot / self.recover_heading_step + 1e-6)
            offsets = [k * self.recover_heading_step * sgn for k in range(1, n + 1) for sgn in (1.0, -1.0)]
            wide = base * self.recover_gate_steps[min(1, len(self.recover_gate_steps) - 1)]
            seeds = [np.array([x0[0], x0[1], wrap_angle(x0[2] + off)]) for off in offsets]
            score = [self.fraction_on_map(seed, r, phi, wide) for seed in seeds]
            gates = [base * s for s in reversed(self.recover_gate_steps[:2])] + [base]
            for i in sorted(range(len(seeds)), key=lambda i: -score[i])[:5]:
                consider(self.align(seeds[i], r, phi, gates))

        if not found:
            return None
        best_f, best_x = max(found, key=lambda c: c[0])
        if not good(best_f):
            return None
        for f, x in found:
            different = math.hypot(x[0] - best_x[0], x[1] - best_x[1]) > 0.15 \
                or abs(wrap_angle(x[2] - best_x[2])) > math.radians(10.0)
            if different and f > best_f - self.recover_ambiguity:
                self.get_logger().warn(
                    'The scan fits the map equally well at two different poses nearby; the pose is '
                    'left as it is. Give the initial pose again (2D Pose Estimate in RViz).',
                    throttle_duration_sec=10.0)
                return None
        return best_x, f_old, best_f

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
