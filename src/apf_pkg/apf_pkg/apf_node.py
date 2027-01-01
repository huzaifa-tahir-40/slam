"""
Artificial potential field planner (report section 5.1).

    F(q) = -grad U_att(q) - grad U_rep(q)

  attractive (5.1.1)   grad U_att = k_att (q - q_goal)                  |q - q_goal| <= d
                                    d k_att (q - q_goal) / |q - q_goal|   |q - q_goal| >  d

  repulsive (5.1.2)    grad U_rep = -k_rep (1/rho_b - 1/rho_0) / rho_b^2 * grad rho_b    rho_b <= rho_0
                                    0                                                    rho_b >  rho_0
                       grad rho_b = (q - b) / |q - b|,   b = closest point of the obstacle

The node publishes the two GRADIENTS (as the original did); the controller forms
F = -(U_att + U_rep).

Topics
------
  in   /scan_filtered   sensor_msgs/LaserScan
  in   /ekf_pred or the odometry topic (parameter pose_source)   robot pose; the odometry
       topic is /odom_raw on the MicroROS V2 (parameter odom_topic)
  in   /goal_pose       geometry_msgs/PoseStamped       (RViz "2D Goal Pose")
  out  /U_att, /U_rep   geometry_msgs/Vector3           gradients, frame of the pose
  out  /err_msg         geometry_msgs/Vector3           q - q_goal   (z = distance to the goal)
  out  /apf_clearance   geometry_msgs/Vector3           free space around the robot's body [m]:
                                                        x = to the nearest return all around,
                                                        y = straight ahead (how far the robot can
                                                        still drive on).  The controller limits
                                                        the speed with it.
"""
import math

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Vector3, PoseStamped

from apf_pkg.utils import PoseSource, yaw_from_quaternion


class APFNode(Node):

    def __init__(self):
        super().__init__('apf_node')

        # ---- APF parameters ----
        self.declare_parameter('K_att', 2.0)
        # K_rep and Rho_knot decide where the robot starts to give way and where it stops
        # approaching.  With K_att 2, d 0.15 (attraction 0.3), K_rep 0.002 and rho_0 0.35 the
        # repulsion is 12 % of the attraction 25 cm from the body, 36 % at 20 cm and equal to it
        # at 15.5 cm.  (With the earlier 0.001 / 0.30 it was still only 4 % at 20 cm and equal
        # at 12.5 cm: the robot arrived at full speed and had 5 cm to react in.)
        self.declare_parameter('K_rep', 0.002)
        self.declare_parameter('Rho_knot', 0.35)       # rho_0: region of influence [m], from the robot's surface
        self.declare_parameter('d_goal', 0.15)         # d: quadratic field inside, conic field outside [m]
        # Distances are measured from the robot's body, not from the LiDAR axis: with rho taken
        # at the sensor the robot touches an obstacle while rho is still 0.1 m.
        # Both are robot geometry and come from the robot file.  MicroROS V2
        # (robot_bringup/config/microros_v2.yaml): robot_radius has to be measured on the car,
        # lidar_offset_x is read from its TF tree with `ros2 run robot_bringup probe_robot`.
        # The numbers here are only the fallback when no robot file is loaded.
        self.declare_parameter('robot_radius', 0.105)      # [m]
        self.declare_parameter('lidar_offset_x', -0.032)   # [m], + = in front of the wheel axis
        self.declare_parameter('rho_min', 0.02)        # rho is clamped here: 1/rho^3 must stay finite
        # Bound on |grad U_rep|.  About three times the attraction: enough to turn the robot
        # away, not so much that it flees (with 3.0, ten times the attraction, the robot
        # turned right round at full turn rate, drove off, came back and did it again).
        self.declare_parameter('max_rep', 1.0)
        self.declare_parameter('min_range', 0.12)      # ignore returns from the robot itself
        self.declare_parameter('cluster_gap', 0.12)    # rays further apart belong to different obstacles [m]
        self.declare_parameter('min_cluster_points', 2)
        # Tangential ("vortex") component, as a fraction of the repulsive one, applied only by
        # obstacles that lie between the robot and the goal.  A pure potential field has a
        # local minimum in front of an obstacle that is straight ahead; this slides the robot
        # around it.  0 = the plain field of the report.
        self.declare_parameter('K_tan', 1.0)
        # The side on which an obstacle is passed is kept for this long after the way is free
        # again, so that a robot that had to back off does not try the other side next time.
        self.declare_parameter('side_hold', 4.0)       # [s]
        self.declare_parameter('rate', 20.0)           # [Hz]
        self.declare_parameter('scan_topic', '/scan_filtered')
        self.declare_parameter('scan_timeout', 1.0)    # forget obstacles when the LiDAR goes silent [s]

        gp = self.get_parameter
        self.k_att = float(gp('K_att').value)
        self.k_rep = float(gp('K_rep').value)
        self.rho_knot = float(gp('Rho_knot').value)
        self.d_goal = float(gp('d_goal').value)
        self.robot_radius = float(gp('robot_radius').value)
        self.lidar_offset_x = float(gp('lidar_offset_x').value)
        self.rho_min = float(gp('rho_min').value)
        self.max_rep = float(gp('max_rep').value)
        self.min_range = float(gp('min_range').value)
        self.cluster_gap = float(gp('cluster_gap').value)
        self.min_cluster_points = int(gp('min_cluster_points').value)
        self.k_tan = float(gp('K_tan').value)
        self.side_hold = float(gp('side_hold').value)
        self.scan_timeout = float(gp('scan_timeout').value)

        # Set parameters on run-time
        self.add_on_set_parameters_callback(self.parameter_callback)

        # ---- state ----
        self.pose = PoseSource(self)              # same source as the controller
        self.q_goal = np.zeros(2)
        self.goal_yaw = 0.0
        self.goal_received = False
        self.scan_points = None                   # (N, 2) obstacle points, robot frame, ordered by angle
        self.scan_time = None
        self.tan_side = 0.0                       # side on which the current obstacle is passed
        self.tan_side_time = None                 # node clock when the way was last blocked

        # ---- TF (only used to bring a goal given in another frame into the pose frame) ----
        self.tf_buffer = None
        try:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        except Exception as e:                    # noqa: BLE001
            self.get_logger().warn(f'TF not available ({e}); goals are used in the frame they come in.')

        # ---- pub/sub ----
        self.scan_sub = self.create_subscription(
            LaserScan, gp('scan_topic').value, self.scan_callback, qos_profile_sensor_data)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

        self.u_att_pub = self.create_publisher(Vector3, '/U_att', 10)     # attractive potential gradient
        self.u_rep_pub = self.create_publisher(Vector3, '/U_rep', 10)     # repulsive potential gradient
        self.err_pub = self.create_publisher(Vector3, '/err_msg', 10)
        self.clear_pub = self.create_publisher(Vector3, '/apf_clearance', 10)

        self.timer = self.create_timer(1.0 / max(1.0, float(gp('rate').value)), self.calculate_apf)
        self.get_logger().info(
            f'APF node started: K_att={self.k_att}, K_rep={self.k_rep}, rho_0={self.rho_knot} m, '
            f'd={self.d_goal} m. Waiting for a goal on /goal_pose.')

    def parameter_callback(self, params):
        for param in params:
            if param.name == 'K_att':
                self.k_att = float(param.value)
            elif param.name == 'K_rep':
                self.k_rep = float(param.value)
            elif param.name == 'Rho_knot':
                self.rho_knot = float(param.value)
            elif param.name == 'd_goal':
                self.d_goal = float(param.value)
            elif param.name == 'K_tan':
                self.k_tan = float(param.value)
            elif param.name == 'max_rep':
                self.max_rep = float(param.value)
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------
    def scan_callback(self, msg):
        """Keep the valid returns of the scan as points in the robot frame."""
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        angles = msg.angle_min + np.arange(ranges.shape[0]) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges > self.min_range)
        if msg.range_max > 0.0:
            valid &= ranges < msg.range_max
        ranges, angles = ranges[valid], angles[valid]
        self.scan_points = np.column_stack([ranges * np.cos(angles) + self.lidar_offset_x,
                                            ranges * np.sin(angles)])
        self.scan_time = self.get_clock().now().nanoseconds * 1e-9

    def goal_callback(self, msg):
        gx, gy = msg.pose.position.x, msg.pose.position.y
        gyaw = yaw_from_quaternion(msg.pose.orientation)
        goal_frame = msg.header.frame_id.lstrip('/')
        pose_frame = self.pose.frame_id

        # RViz publishes the goal in its fixed frame.  The potential field lives in the frame
        # of the robot pose (map for the EKF, odom for the odometry): convert if they differ.
        if goal_frame and pose_frame and goal_frame != pose_frame:
            converted = False
            if self.tf_buffer is not None:
                try:
                    tf = self.tf_buffer.lookup_transform(pose_frame, goal_frame, Time())
                    yaw_t = yaw_from_quaternion(tf.transform.rotation)
                    c, s = math.cos(yaw_t), math.sin(yaw_t)
                    gx, gy = (tf.transform.translation.x + c * gx - s * gy,
                              tf.transform.translation.y + s * gx + c * gy)
                    gyaw += yaw_t
                    converted = True
                except Exception:                 # noqa: BLE001
                    pass
            if not converted:
                self.get_logger().warn(
                    f"Goal is given in '{goal_frame}' but the robot pose is in '{pose_frame}' and "
                    f"no transform between them is available: using the goal coordinates as they are.")

        self.q_goal = np.array([gx, gy])
        self.goal_yaw = gyaw
        self.goal_received = True
        self.tan_side = 0.0
        self.get_logger().info(f'New goal: ({gx:.3f}, {gy:.3f}) in frame "{pose_frame or goal_frame}"')

    # ------------------------------------------------------------------
    def attractive_potential(self):
        """Gradient of U_att: linear in the distance up to d, constant magnitude beyond."""
        diff = self.pose.q - self.q_goal
        rho = float(np.linalg.norm(diff))
        if rho <= self.d_goal:
            return self.k_att * diff
        return self.d_goal * self.k_att * diff / rho

    def closest_obstacle_points(self):
        """
        Closest point b of every obstacle inside the region of influence, robot frame.

        The potential of the report is defined per obstacle through its closest point.  The
        original implementation summed the gradient over EVERY ray closer than rho_0: a wall
        seen by 60 rays pushed 60 times harder than a chair leg seen by 2, and the sum was
        hundreds of times larger than the attraction.
        """
        pts = self.scan_points
        if pts is None or len(pts) == 0:
            return np.zeros((0, 2)), np.zeros(0)
        if self.scan_time is not None and \
                self.get_clock().now().nanoseconds * 1e-9 - self.scan_time > self.scan_timeout:
            return np.zeros((0, 2)), np.zeros(0)

        rho = np.hypot(pts[:, 0], pts[:, 1]) - self.robot_radius
        near = np.flatnonzero(rho <= self.rho_knot)
        if near.size == 0:
            return np.zeros((0, 2)), np.zeros(0)

        p, r = pts[near], rho[near]
        # consecutive near returns that are close to each other belong to the same obstacle
        gap = np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1])) > self.cluster_gap
        labels = np.concatenate([[0], np.cumsum(gap)])
        n_clusters = int(labels[-1]) + 1
        # the scan is circular: the last cluster may continue into the first one
        if n_clusters > 1 and np.hypot(*(p[0] - p[-1])) <= self.cluster_gap:
            labels[labels == n_clusters - 1] = 0
            n_clusters -= 1

        b, rho_b = [], []
        for k in range(n_clusters):
            idx = np.flatnonzero(labels == k)
            if idx.size < self.min_cluster_points:
                continue                          # a single stray return is not an obstacle
            i = idx[np.argmin(r[idx])]
            b.append(p[i])
            rho_b.append(r[i])
        if not b:
            return np.zeros((0, 2)), np.zeros(0)
        return np.asarray(b), np.asarray(rho_b)

    def repulsive_potential(self):
        """Gradient of U_rep in the frame of the pose (points TOWARDS the obstacles)."""
        b, rho_b = self.closest_obstacle_points()
        now = self.get_clock().now().nanoseconds * 1e-9
        if len(b) == 0:
            self._release_side(now)
            return np.zeros(2)

        yaw = self.pose.yaw
        c, s = math.cos(yaw), math.sin(yaw)
        # direction of the goal in the robot frame
        to_goal_w = self.q_goal - self.pose.q
        dist_goal = float(np.linalg.norm(to_goal_w))
        goal_dir = np.zeros(2)
        if dist_goal > 1e-6:
            goal_dir = np.array([c * to_goal_w[0] + s * to_goal_w[1],
                                 -s * to_goal_w[0] + c * to_goal_w[1]]) / dist_goal

        grad = np.zeros(2)                        # robot frame
        blocking = []                             # (u, magnitude * ahead) of obstacles on the way
        for bk, rk in zip(b, rho_b):
            rho = max(float(rk), self.rho_min)
            norm_b = float(np.hypot(bk[0], bk[1]))
            if rho >= self.rho_knot or norm_b < 1e-6:
                continue
            u = bk / norm_b                       # robot -> obstacle  ( = -grad rho_b )
            magnitude = self.k_rep * (1.0 / rho - 1.0 / self.rho_knot) / (rho * rho)
            # an obstacle that is further away than the goal must not push the robot off a
            # goal it is about to reach ("goal non-reachable with obstacles nearby")
            if dist_goal < rho + self.robot_radius:
                magnitude *= (dist_goal / (rho + self.robot_radius)) ** 2
            grad += magnitude * u

            ahead = float(u @ goal_dir)           # > 0: the obstacle is on the way to the goal
            if ahead > 0.0:
                blocking.append((u, magnitude * ahead))

        if self.k_tan > 0.0 and blocking:
            # Choose the passing side once and keep it while the way is blocked, so the robot
            # does not flip from one side to the other in front of a symmetric obstacle.
            if self.tan_side == 0.0:
                # z of (u x goal_dir) > 0: the goal is to the left of the obstacle
                vote = sum(m * float(u[0] * goal_dir[1] - u[1] * goal_dir[0]) for u, m in blocking)
                total = sum(m for _, m in blocking)
                self.tan_side = 1.0 if vote >= -0.05 * total else -1.0
            self.tan_side_time = now
            for u, m in blocking:
                t = self.tan_side * np.array([-u[1], u[0]])      # u rotated by +-90 deg
                grad -= self.k_tan * m * t                       # force = -gradient
        elif not blocking:
            self._release_side(now)

        n = float(np.linalg.norm(grad))
        if n > self.max_rep:
            grad *= self.max_rep / n

        # robot frame -> frame of the pose
        return np.array([c * grad[0] - s * grad[1], s * grad[0] + c * grad[1]])

    def _release_side(self, now):
        """Forget the passing side once the way has been free for side_hold seconds."""
        if self.tan_side != 0.0 and (self.tan_side_time is None
                                     or abs(now - self.tan_side_time) > self.side_hold):
            self.tan_side = 0.0

    NO_OBSTACLE = 10.0          # clearance reported when nothing is in sight [m]

    def clearance(self):
        """
        Free space around the robot's body (the circle robot_radius), from the latest scan:

          nearest   to the closest return, all around
          ahead     how far the robot can drive straight on before the circle touches a return

        Returns None without a fresh scan.  The second closest return is used, so that one
        stray reading does not stop the robot.
        """
        pts = self.scan_points
        if pts is None:
            return None
        if self.scan_time is not None and \
                self.get_clock().now().nanoseconds * 1e-9 - self.scan_time > self.scan_timeout:
            return None
        if len(pts) < 2:
            return self.NO_OBSTACLE, self.NO_OBSTACLE
        R = self.robot_radius
        dist = np.hypot(pts[:, 0], pts[:, 1])
        nearest = max(0.0, float(np.partition(dist, 1)[1]) - R)
        lane = (pts[:, 0] > 0.0) & (np.abs(pts[:, 1]) < R)
        ahead = self.NO_OBSTACLE
        if int(lane.sum()) >= 2:
            p = pts[lane]
            free = p[:, 0] - np.sqrt(R * R - p[:, 1] ** 2)
            ahead = max(0.0, float(np.partition(free, 1)[1]))
        return nearest, ahead

    def calculate_apf(self):
        clear = self.clearance()
        if clear is not None:
            msg = Vector3()
            msg.x, msg.y, msg.z = float(clear[0]), float(clear[1]), 0.0
            self.clear_pub.publish(msg)

        if not self.goal_received:
            return
        if not self.pose.received:
            self.get_logger().warn(
                f'Waiting for the robot pose (pose_source={self.pose.source}) before running APF',
                throttle_duration_sec=5.0)
            return

        U_att = self.attractive_potential()
        U_rep = self.repulsive_potential()

        # Publish attractive gradient
        att_msg = Vector3()
        att_msg.x = float(U_att[0])
        att_msg.y = float(U_att[1])
        att_msg.z = 0.0
        self.u_att_pub.publish(att_msg)

        # Publish repulsive gradient
        rep_msg = Vector3()
        rep_msg.x = float(U_rep[0])
        rep_msg.y = float(U_rep[1])
        rep_msg.z = 0.0
        self.u_rep_pub.publish(rep_msg)

        err = self.pose.q - self.q_goal
        err_msg = Vector3()
        err_msg.x = float(err[0])
        err_msg.y = float(err[1])
        err_msg.z = float(np.linalg.norm(err))
        self.err_pub.publish(err_msg)

        self.get_logger().info(
            f"Attractive: ({U_att[0]:.2f},{U_att[1]:.2f}) "
            f"Repulsive: ({U_rep[0]:.2f},{U_rep[1]:.2f}) "
            f"Goal: ({self.q_goal[0]:.2f}, {self.q_goal[1]:.2f}) "
            f"Robot: ({self.pose.q[0]:.3f}, {self.pose.q[1]:.3f}) dist {err_msg.z:.3f}",
            throttle_duration_sec=1.0)


def main(args=None):
    rclpy.init(args=args)
    node = APFNode()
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
