"""
Extended Kalman Filter localisation (report section 6).

  state        x = [x, y, theta]                      robot pose in the "map" frame
  input        u = [phi_dot_R, phi_dot_L]             wheel angular velocities [rad/s]
  prediction   x+ = f(x, u)            P+ = F P F^T + G Q G^T (+ Q_slip)        (6.1.4.1)
  measurement  z = [x, y, theta]_ICP,  C = I                                    (6.1.4.2)
  correction   K = P C^T (C P C^T + R)^-1
               x = x + K (z - C x)     P = (I - K C) P (I - K C)^T + K R K^T

Topics
------
  in   /odom            nav_msgs/Odometry             input (default) + start pose
  in   /joint_states    sensor_msgs/JointState        input when input_source == 'joint_states'
  in   /icp/pose        PoseWithCovarianceStamped     measurement, stamped with the scan stamp
  in   /initialpose     PoseWithCovarianceStamped     re-anchors the map -> filter restarts
  out  /ekf_pred        PoseWithCovarianceStamped
  out  /ekf_param       Float64MultiArray   [K (9, row major), innovation (3), NIS, accepted]
  out  /ekf_vel         Vector3             (v, omega, 0) of the motion model
"""
import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray

from ekf_pkg.utils import (PoseBuffer, quaternion_from_yaw, sec_to_stamp, se2_between,
                           se2_compose, stamp_to_sec, symmetrize, wrap_angle,
                           yaw_from_quaternion)


class EKF(Node):

    NODE_NAME = 'ekf_node'
    OUTPUT_TOPIC = '/ekf_pred'

    def __init__(self):
        super().__init__(self.NODE_NAME)

        # ---- parameters ----
        self.declare_parameter('output_topic', self.OUTPUT_TOPIC)
        self.declare_parameter('wheel_radius', 0.033)          # r_R = r_L  [m]
        # Distance between the wheels (= 2b in the report's notation, w = r (phi_R - phi_L) / 2b).
        # 0.160 m is the TurtleBot3 Burger data-sheet value.  On the recorded lab runs the
        # robot turned 9 % less than the encoders predict with it (effective value ~0.175 m);
        # that only matters with input_source == 'joint_states'.
        self.declare_parameter('wheel_separation', 0.160)
        # 'odom'         : wheel speeds reconstructed from the pose increments of /odom
        #                  (TurtleBot3 odometry: distance from the encoders, heading from the IMU)
        # 'joint_states' : wheel speeds from the encoder positions in /joint_states
        self.declare_parameter('input_source', 'odom')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('joint_topic', '/joint_states')
        self.declare_parameter('icp_topic', '/icp/pose')
        self.declare_parameter('frame_id', 'map')
        # Process noise of the wheel speeds, order [phi_R, phi_L], (rad/s)^2 - the covariance of
        # the wheel-velocity residuals measured in section 6.2 (figure 31).
        self.declare_parameter('q_wheel', [0.4150e-3, 0.1600e-3, 0.1600e-3, 0.6417e-3])
        self.declare_parameter('q_scale', 1.0)
        # Odometry error that the wheel-speed noise above does not describe (slip, tile joints,
        # wheel radius / separation calibration): variance added per metre driven / radian turned
        # / second elapsed.  Without it G Q G^T is ~1e-10 per step, P collapses, the Kalman gain
        # goes to zero and the filter simply repeats the odometry.
        # Tuned on the recorded lab run by making the innovations white (lag-1 autocorrelation
        # ~0): 4e-4 for the translation; for the heading 2e-5 suits the IMU heading of /odom and
        # 4e-4 the encoder heading of /joint_states - 2e-4 is the compromise used for both.
        self.declare_parameter('slip_noise_trans', 4.0e-4)     # [m^2 / m]
        self.declare_parameter('slip_noise_rot', 2.0e-4)       # [rad^2 / rad]
        self.declare_parameter('slip_noise_rot_per_m', 1.0e-4)  # [rad^2 / m]
        self.declare_parameter('noise_floor_xy', 1.0e-6)       # [m^2 / s]
        self.declare_parameter('noise_floor_theta', 1.0e-6)    # [rad^2 / s]
        self.declare_parameter('p0_xy', 1.0e-2)                # initial variances
        self.declare_parameter('p0_theta', 1.0e-2)
        self.declare_parameter('r_floor_xy', 4.0e-6)           # never trust a pose beyond (2 mm)^2
        self.declare_parameter('r_floor_theta', 1.0e-6)        # ... (1 mrad)^2
        # chi-square gate on the normalised innovation (3 dof): 16.27 = 99.9 %.  0 disables it.
        self.declare_parameter('gate_chi2', 16.27)
        self.declare_parameter('max_consecutive_rejects', 3)
        self.declare_parameter('compensate_latency', True)

        gp = self.get_parameter
        self.rR = self.rL = float(gp('wheel_radius').value)
        self.b = float(gp('wheel_separation').value)
        self.input_source = gp('input_source').value
        if self.input_source not in ('odom', 'joint_states'):
            self.get_logger().warn(f"Unknown input_source '{self.input_source}', using 'odom'.")
            self.input_source = 'odom'
        self.frame_id = gp('frame_id').value
        self.Q = float(gp('q_scale').value) * np.array(gp('q_wheel').value, dtype=float).reshape(2, 2)
        self.slip_trans = float(gp('slip_noise_trans').value)
        self.slip_rot = float(gp('slip_noise_rot').value)
        self.slip_rot_per_m = float(gp('slip_noise_rot_per_m').value)
        self.floor_xy = float(gp('noise_floor_xy').value)
        self.floor_theta = float(gp('noise_floor_theta').value)
        self.P0 = np.diag([float(gp('p0_xy').value), float(gp('p0_xy').value), float(gp('p0_theta').value)])
        self.r_floor = np.diag([float(gp('r_floor_xy').value), float(gp('r_floor_xy').value),
                                float(gp('r_floor_theta').value)])
        self.gate_chi2 = float(gp('gate_chi2').value)
        self.max_rejects = int(gp('max_consecutive_rejects').value)
        self.compensate_latency = bool(gp('compensate_latency').value)

        # ---- filter state ----
        self.f_est = np.zeros(3)            # [x, y, theta]
        self.sigma = self.P0.copy()         # P
        self.initialized = False
        self.state_stamp = None             # robot-clock time the state refers to

        self.phi_L = 0.0                    # wheel angular velocities used by the last prediction
        self.phi_R = 0.0
        self.v = 0.0
        self.omega = 0.0

        self.odom_pose = None               # latest /odom pose
        self.prev_odom = None               # (stamp, pose) of the previous /odom message
        self.prev_joint = None              # (stamp, pos_L, pos_R) of the previous /joint_states
        # the filter's own dead reckoning, used to carry a (late) ICP pose to "now"
        self.dr_pose = (0.0, 0.0, 0.0)
        self.dr_buf = PoseBuffer(max_age=5.0)

        self.innovation = np.zeros(3)
        self.K = np.zeros((3, 3))
        self.nis = float('nan')
        self.accepted = 0.0
        self.reject_count = 0
        self.last_icp_stamp = None

        # ---- pub/sub ----
        self.odom_sub = self.create_subscription(Odometry, gp('odom_topic').value, self.odom_callback, 50)
        self.joint_sub = self.create_subscription(
            JointState, gp('joint_topic').value, self.joints_callback, 50)
        self.init_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.init_pose_callback, 10)

        self.ekf_pose_pub = self.create_publisher(PoseWithCovarianceStamped, gp('output_topic').value, 10)
        self.ekf_param_pub = self.create_publisher(Float64MultiArray, '/ekf_param', 10)
        self.ekf_vel_pub = self.create_publisher(Vector3, '/ekf_vel', 10)

        self.setup_measurement()

        self.get_logger().info(
            f"{self.get_name()} started (input_source={self.input_source}, wheel_separation={self.b} m, "
            f"output {gp('output_topic').value}).")

    def setup_measurement(self):
        """Measurement of this filter: the ICP pose (section 6.1.4.2).  Overridden by ekf_with_mapping."""
        self.icp_sub = self.create_subscription(
            PoseWithCovarianceStamped, self.get_parameter('icp_topic').value, self.icp_callback, 10)

    # ======================
    # Inputs
    # ======================

    def _reset(self, pose, stamp):
        self.f_est = np.array(pose, dtype=float)
        self.sigma = self.P0.copy()
        self.dr_pose = tuple(pose)
        self.dr_buf.clear()
        self.dr_buf.add(stamp, *self.dr_pose)
        self.state_stamp = stamp
        self.reject_count = 0
        self.last_icp_stamp = None
        self.initialized = True

    def odom_callback(self, msg):
        stamp = stamp_to_sec(msg.header.stamp)
        pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                yaw_from_quaternion(msg.pose.pose.orientation))
        self.odom_pose = pose

        if not self.initialized:
            # The map frame coincides with the odometry frame when the map is anchored
            # (see map_loader), so the filter starts from the odometry pose.
            self._reset(pose, stamp)
            self.prev_odom = (stamp, pose)
            return

        if self.input_source == 'odom':
            if self.prev_odom is not None:
                dt = stamp - self.prev_odom[0]
                if 0.0 < dt < 1.0:
                    # increment measured by the robot's odometry, expressed in the previous
                    # robot frame, turned back into wheel speeds (inverse of eq. 3.x):
                    #   v = (r_R phi_R + r_L phi_L) / 2 ,  w = (r_R phi_R - r_L phi_L) / b
                    # (b is the wheel separation, as in ekf_prediction below)
                    d = se2_between(self.prev_odom[1], pose)
                    ds = np.hypot(d[0], d[1]) * (1.0 if d[0] >= 0.0 else -1.0)
                    v, w = ds / dt, d[2] / dt
                    self.phi_R = (v + 0.5 * self.b * w) / self.rR
                    self.phi_L = (v - 0.5 * self.b * w) / self.rL
                    self.step(dt, stamp)
            self.prev_odom = (stamp, pose)

    def joints_callback(self, msg):
        if self.input_source != 'joint_states' or not self.initialized:
            return
        try:
            left_idx = msg.name.index("wheel_left_joint")
            right_idx = msg.name.index("wheel_right_joint")
        except ValueError:
            return
        if len(msg.position) <= max(left_idx, right_idx):
            return
        stamp = stamp_to_sec(msg.header.stamp)
        pos_L, pos_R = msg.position[left_idx], msg.position[right_idx]

        if self.prev_joint is not None:
            dt = stamp - self.prev_joint[0]
            if 0.0 < dt < 1.0:
                # Wheel speed from the encoder POSITION (always rad).  The `velocity` field is
                # not used: turtlebot3_node fills it with the wheel rim speed in m/s on the real
                # robot while Gazebo publishes rad/s, a factor 1/r = 30 apart.
                self.phi_L = (pos_L - self.prev_joint[1]) / dt
                self.phi_R = (pos_R - self.prev_joint[2]) / dt
                self.step(dt, stamp)
        self.prev_joint = (stamp, pos_L, pos_R)

    def init_pose_callback(self, msg):
        # /initialpose re-anchors the map so that, at this instant, map frame == odom frame
        if self.odom_pose is None:
            return
        stamp = self.state_stamp if self.state_stamp is not None else 0.0
        self._reset(self.odom_pose, stamp)
        self.get_logger().info('Initial pose received: filter restarted from the odometry pose.')

    # ======================
    # Prediction (6.1.4.1)
    # ======================

    def ekf_prediction(self, dt):
        x, y, yaw = self.f_est

        # wheel speeds -> body velocities
        self.v = (self.phi_R * self.rR + self.phi_L * self.rL) / 2.0
        self.omega = (self.phi_R * self.rR - self.phi_L * self.rL) / self.b

        # state prediction; the heading is taken at the middle of the step (section 3.1)
        yaw_m = yaw + 0.5 * self.omega * dt
        c, s = np.cos(yaw_m), np.sin(yaw_m)
        self.f_est = np.array([
            x + self.v * dt * c,
            y + self.v * dt * s,
            wrap_angle(yaw + self.omega * dt),
        ])

        # Jacobians
        Fk = np.array([
            [1.0, 0.0, -dt * self.v * s],
            [0.0, 1.0,  dt * self.v * c],
            [0.0, 0.0,  1.0],
        ])
        Gk = np.array([
            [dt * self.rR * c / 2.0, dt * self.rL * c / 2.0],
            [dt * self.rR * s / 2.0, dt * self.rL * s / 2.0],
            [dt * self.rR / self.b, -dt * self.rL / self.b],
        ])

        # odometry error not captured by the wheel-speed noise: grows with the motion itself
        ds, dth = abs(self.v) * dt, abs(self.omega) * dt
        q_xy = self.slip_trans * ds + self.floor_xy * dt
        q_th = self.slip_rot * dth + self.slip_rot_per_m * ds + self.floor_theta * dt
        Q_slip = np.diag([q_xy, q_xy, q_th])

        # covariance prediction
        self.sigma = symmetrize(Fk @ self.sigma @ Fk.T + Gk @ self.Q @ Gk.T + Q_slip)

        # dead reckoning track (same motion model, never corrected)
        dr_m = self.dr_pose[2] + 0.5 * self.omega * dt
        self.dr_pose = (self.dr_pose[0] + self.v * dt * np.cos(dr_m),
                        self.dr_pose[1] + self.v * dt * np.sin(dr_m),
                        float(wrap_angle(self.dr_pose[2] + self.omega * dt)))

    def step(self, dt, stamp):
        self.ekf_prediction(dt)
        self.state_stamp = stamp
        self.dr_buf.add(stamp, *self.dr_pose)
        self.publish_pose()

    # ======================
    # Correction (6.1.4.2)
    # ======================

    def icp_callback(self, msg):
        if not self.initialized:
            return
        stamp = stamp_to_sec(msg.header.stamp)
        # one correction per ICP result: re-using the last pose on every filter tick (the
        # original 50 Hz loop did) counts the same measurement many times, shrinks P far
        # below the real uncertainty and pulls the state back towards an old pose
        if self.last_icp_stamp is not None and stamp <= self.last_icp_stamp:
            return
        self.last_icp_stamp = stamp

        z = np.array([msg.pose.pose.position.x, msg.pose.pose.position.y,
                      yaw_from_quaternion(msg.pose.pose.orientation)])
        C6 = np.array(msg.pose.covariance).reshape(6, 6)
        idx = [0, 1, 5]
        R = symmetrize(C6[np.ix_(idx, idx)])
        if not (np.all(np.isfinite(z)) and np.all(np.isfinite(R))):
            return
        if np.any(np.linalg.eigvalsh(R) <= 0.0):
            R = np.diag(np.abs(np.diag(R)))
        R = R + self.r_floor

        # The pose belongs to the instant the scan was taken; the state has moved on since.
        # Carry the measurement forward with the motion the filter itself integrated meanwhile.
        if self.compensate_latency:
            dr_then = self.dr_buf.lookup(stamp)
            if dr_then is not None:
                z = np.array(se2_compose(tuple(z), se2_between(dr_then, self.dr_pose)))
            else:
                self.get_logger().warn(
                    'ICP stamp is outside the odometry history (clock mismatch?): '
                    'measurement used without latency compensation.', throttle_duration_sec=5.0)

        self.ekf_correction(z, R)
        self.publish_pose()

    def ekf_correction(self, z, R):
        C = np.eye(3)               # jacobian of measurement w.r.t state

        # innovation term; the heading difference MUST be wrapped: a robot facing +179 deg
        # measured at -179 deg is 2 deg off, not 358
        innovation = z - C @ self.f_est
        innovation[2] = wrap_angle(innovation[2])

        S = C @ self.sigma @ C.T + R
        nis = float(innovation @ np.linalg.solve(S, innovation))
        self.innovation = innovation
        self.nis = nis

        # outlier gate: a wrong ICP match must not drag the state away
        if self.gate_chi2 > 0.0 and nis > self.gate_chi2:
            self.reject_count += 1
            self.accepted = 0.0
            if self.reject_count <= self.max_rejects:
                self.get_logger().warn(
                    f'ICP pose rejected by the innovation gate (NIS={nis:.1f}).',
                    throttle_duration_sec=2.0)
                return
            # ICP keeps disagreeing: it is the filter that is lost.  Open the covariance so
            # the measurements are taken again.
            self.get_logger().warn('Filter and ICP keep disagreeing: re-converging onto ICP.')
            self.sigma = self.sigma + 4.0 * np.diag(innovation ** 2) + self.P0
            S = C @ self.sigma @ C.T + R
        self.reject_count = 0
        self.accepted = 1.0

        # Kalman gain  K = P C^T S^-1   (solve instead of forming the inverse)
        self.K = np.linalg.solve(S.T, (self.sigma @ C.T).T).T

        # Update the state
        self.f_est = self.f_est + self.K @ innovation
        self.f_est[2] = wrap_angle(self.f_est[2])

        # Update the covariance.  Joseph form: algebraically equal to (I - K C) P but stays
        # symmetric and positive definite in floating point.
        I_KC = np.eye(3) - self.K @ C
        self.sigma = symmetrize(I_KC @ self.sigma @ I_KC.T + self.K @ R @ self.K.T)

    # ======================
    # Output
    # ======================

    def publish_pose(self):
        msg = PoseWithCovarianceStamped()
        sec_to_stamp(self.state_stamp, msg.header.stamp)      # robot clock, like /odom and /scan
        msg.header.frame_id = self.frame_id

        msg.pose.pose.position.x = float(self.f_est[0])
        msg.pose.pose.position.y = float(self.f_est[1])
        msg.pose.pose.position.z = 0.0

        qx, qy, qz, qw = quaternion_from_yaw(float(self.f_est[2]))
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        cov = np.zeros((6, 6))
        idx = [0, 1, 5]                       # x, y, yaw in the 6x6 ROS covariance
        cov[np.ix_(idx, idx)] = self.sigma
        msg.pose.covariance = cov.flatten().tolist()
        self.ekf_pose_pub.publish(msg)

        msg = Float64MultiArray()
        msg.data = np.concatenate([
            self.K.flatten(),
            self.innovation,
            [self.nis, self.accepted],
        ]).tolist()
        self.ekf_param_pub.publish(msg)

        msg = Vector3()
        msg.x = float(self.v)
        msg.y = float(self.omega)
        msg.z = 0.0
        self.ekf_vel_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = EKF()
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
