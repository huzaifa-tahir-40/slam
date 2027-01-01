"""
Turns the potential-field force into velocity commands (report section 5.1.3).

    F       = -(grad U_att + grad U_rep)
    theta_d = atan2(F_y, F_x)                   desired heading
    e_theta = wrap(theta_d - theta)
    v       = min(Kv |F|, v_max) * max(0, cos e_theta)
    omega   = clip(Kw e_theta, +-w_max)

and, from the free space the planner reports on /apf_clearance:

    v      <= (free distance straight ahead - stop_distance) / time_to_obstacle
    |omega| is reduced next to an obstacle

The force alone brakes too late: it only turns against the robot a few centimetres before the
obstacle, and a robot that arrives at full speed is already past that point when it stops.

Topics
------
  in   /U_att, /U_rep   geometry_msgs/Vector3     gradients from apf_node
  in   /err_msg         geometry_msgs/Vector3     q - q_goal (z = distance to the goal)
  in   /apf_clearance   geometry_msgs/Vector3     x = free space to the nearest obstacle,
                                                  y = free distance straight ahead [m]
  in   /ekf_pred or the odometry topic (parameter pose_source; the odometry topic is
       /odom_raw on the MicroROS V2)                robot pose - MUST be the source apf_node uses
  out  /cmd_vel         geometry_msgs/Twist on the MicroROS V2 (cmd_vel_stamped:=false, set by
                        its robot file); geometry_msgs/TwistStamped with cmd_vel_stamped:=true
"""
import math
import signal
import time

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Vector3, Twist, TwistStamped

from apf_pkg.utils import PoseSource, wrap_angle


class ForceToCmdVel(Node):

    def __init__(self):
        super().__init__('force_to_cmd_vel')

        # Controller parameters
        self.declare_parameter('Kv', 0.5)
        self.declare_parameter('Kw', 1.5)
        # Low-pass factor for the force, per control step (1.0 = no filtering).  Where attraction
        # and repulsion nearly cancel, the direction of the resultant flips with every new scan;
        # without smoothing that goes straight into omega.
        self.declare_parameter('alpha', 0.25)
        self.declare_parameter('move', False)              # False: compute but command zero velocity
        # Speed limits.  MicroROS V2: 0.15 m/s and 1.2 rad/s from its robot file.  Its firmware
        # accepts up to 1.0 m/s and 6.0 rad/s and stops the motors by itself when no command
        # has arrived for 1.5 - 2 s.
        self.declare_parameter('v_max', 0.18)              # [m/s]
        self.declare_parameter('w_max', 1.5)               # [rad/s]
        self.declare_parameter('goal_tolerance', 0.04)     # stop inside this distance [m]
        self.declare_parameter('resume_tolerance', 0.08)   # move again only beyond this distance [m]
        self.declare_parameter('timeout', 0.5)             # stop when force / pose are older [s]
        self.declare_parameter('max_lin_acc', 0.5)         # [m/s^2]
        # Speed limit before obstacles: never faster than would reach the obstacle straight
        # ahead in time_to_obstacle seconds, and no forward motion at all inside stop_distance
        # (both measured from the robot's body, the circle robot_radius).
        self.declare_parameter('time_to_obstacle', 1.5)    # [s]
        self.declare_parameter('stop_distance', 0.03)      # [m]
        # Turning next to an obstacle: the turn rate limit falls from w_max at
        # slow_turn_distance to min_turn_fraction * w_max at contact.
        self.declare_parameter('slow_turn_distance', 0.15)  # [m]
        self.declare_parameter('min_turn_fraction', 0.4)
        self.declare_parameter('cmd_frame_id', 'base_link')
        self.declare_parameter('rate', 20.0)               # [Hz]
        # Type of /cmd_vel.  The MicroROS V2 firmware subscribes to a plain geometry_msgs/Twist,
        # so its robot file sets cmd_vel_stamped: false.  With true (the default) the node
        # publishes TwistStamped, which that robot does not receive.
        self.declare_parameter('cmd_vel_stamped', True)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        gp = self.get_parameter
        self.cmd_vel_stamped = bool(gp('cmd_vel_stamped').value)
        self.Kv = float(gp('Kv').value)
        self.Kw = float(gp('Kw').value)
        self.alpha = min(1.0, max(0.01, float(gp('alpha').value)))
        self.move = bool(gp('move').value)
        self.v_max = float(gp('v_max').value)
        self.w_max = float(gp('w_max').value)
        self.goal_tolerance = float(gp('goal_tolerance').value)
        self.resume_tolerance = max(float(gp('resume_tolerance').value), self.goal_tolerance)
        self.timeout = float(gp('timeout').value)
        self.max_lin_acc = float(gp('max_lin_acc').value)
        self.time_to_obstacle = max(0.1, float(gp('time_to_obstacle').value))
        self.stop_distance = float(gp('stop_distance').value)
        self.slow_turn_distance = max(1e-3, float(gp('slow_turn_distance').value))
        self.min_turn_fraction = min(1.0, max(0.05, float(gp('min_turn_fraction').value)))
        self.cmd_frame_id = gp('cmd_frame_id').value
        self.dt = 1.0 / max(1.0, float(gp('rate').value))
        self.add_on_set_parameters_callback(self.parameter_callback)

        # APF gradients
        self.U_att = np.array([0.0, 0.0])
        self.U_rep = np.array([0.0, 0.0])
        self.att_time = None
        self.rep_time = None
        self.goal_dist = None
        self.err_time = None
        self.clear_near = None              # free space to the nearest obstacle [m]
        self.clear_ahead = None             # free distance straight ahead [m]
        self.clear_time = None

        # Robot pose (same source as apf_node)
        self.pose = PoseSource(self)

        self.stopped = False
        self.v_prev = 0.0
        self.was_moving = False
        self.zero_burst = 0
        self.F_filt = None

        self.att_sub = self.create_subscription(Vector3, '/U_att', self.att_callback, 10)
        self.rep_sub = self.create_subscription(Vector3, '/U_rep', self.rep_callback, 10)
        self.err_sub = self.create_subscription(Vector3, '/err_msg', self.err_callback, 10)
        self.clear_sub = self.create_subscription(Vector3, '/apf_clearance', self.clear_callback, 10)

        # Publish the required robot velocity
        self.cmd_pub = self.create_publisher(
            TwistStamped if self.cmd_vel_stamped else Twist, gp('cmd_vel_topic').value, 10)
        self.timer = self.create_timer(self.dt, self.publish_cmd_vel)

        self.get_logger().info(
            f'APF controller started: Kv={self.Kv}, Kw={self.Kw}, move={self.move}, '
            f'goal tolerance {self.goal_tolerance} m.')

    def parameter_callback(self, params):
        for param in params:
            if param.name == 'Kv':
                self.Kv = float(param.value)
            elif param.name == 'Kw':
                self.Kw = float(param.value)
            elif param.name == 'alpha':
                self.alpha = min(1.0, max(0.01, float(param.value)))
            elif param.name == 'move':
                self.move = bool(param.value)
            elif param.name == 'v_max':
                self.v_max = float(param.value)
            elif param.name == 'w_max':
                self.w_max = float(param.value)
            elif param.name == 'goal_tolerance':
                self.goal_tolerance = float(param.value)
        return SetParametersResult(successful=True)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def att_callback(self, msg):
        self.U_att = np.array([msg.x, msg.y])
        self.att_time = self._now()

    def rep_callback(self, msg):
        self.U_rep = np.array([msg.x, msg.y])
        self.rep_time = self._now()

    def err_callback(self, msg):
        self.goal_dist = math.hypot(msg.x, msg.y)
        self.err_time = self._now()

    def clear_callback(self, msg):
        self.clear_near = float(msg.x)
        self.clear_ahead = float(msg.y)
        self.clear_time = self._now()

    def _publish(self, v, omega):
        if self.cmd_vel_stamped:
            cmd = TwistStamped()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.header.frame_id = self.cmd_frame_id
            twist = cmd.twist
        else:
            cmd = twist = Twist()
        twist.linear.x = float(v)
        twist.linear.y = 0.0
        twist.angular.z = float(omega)
        self.cmd_pub.publish(cmd)
        self.v_prev = float(v)

    def _stop(self):
        # Send the zero command for half a second and then keep quiet, so that the node does
        # not fight a teleop / path node while it has nothing to do.
        self.F_filt = None
        if self.was_moving or self.v_prev != 0.0:
            self.zero_burst = 10
            self.was_moving = False
        if self.zero_burst > 0:
            self.zero_burst -= 1
            self._publish(0.0, 0.0)

    def publish_cmd_vel(self):
        now = self._now()

        # ---- safety: no fresh force or pose -> do not drive blind ----
        fresh = (self.att_time is not None and now - self.att_time < self.timeout
                 and self.rep_time is not None and now - self.rep_time < self.timeout
                 and self.err_time is not None and now - self.err_time < self.timeout
                 and self.pose.received and self.pose.age() < self.timeout)
        if not fresh:
            if self.was_moving:
                self.get_logger().warn('APF force or robot pose is stale: stopping.')
            self._stop()
            return

        # ---- goal reached?  (decided on the distance, with hysteresis) ----
        # The force magnitude is not a usable stop criterion: it only vanishes exactly at the
        # goal, and close to it atan2(F) swings wildly with a few millimetres of pose noise,
        # which made the robot spin around the goal.
        if self.stopped:
            if self.goal_dist > self.resume_tolerance:
                self.stopped = False
            else:
                self._stop()
                return
        elif self.goal_dist < self.goal_tolerance:
            self.stopped = True
            self.get_logger().info(f'Goal reached (distance {self.goal_dist:.3f} m).')
            self.was_moving = True            # -> zero burst
            self._stop()
            return

        # ---- resultant APF force (smoothed) -> heading error ----
        F_raw = -(self.U_att + self.U_rep)
        if self.F_filt is None:
            self.F_filt = F_raw
        else:
            self.F_filt = self.F_filt + self.alpha * (F_raw - self.F_filt)
        F = self.F_filt
        force_mag = float(np.linalg.norm(F))
        if force_mag < 1e-9 or not self.move:
            # move == False: dry run, the forces can be watched while the robot is driven by hand
            self._stop()
            return
        theta_goal = math.atan2(F[1], F[0])
        err_theta = float(wrap_angle(theta_goal - self.pose.yaw))

        # ---- proportional controller ----
        # forward speed only as far as the robot points along the force: with a large heading
        # error a differential drive must turn first, not drive away in the wrong direction
        v = min(self.Kv * force_mag, self.v_max) * max(0.0, math.cos(err_theta))
        w_limit = self.w_max

        # ---- free space: slow down before an obstacle, turn more slowly next to one ----
        if self.clear_time is not None:
            if now - self.clear_time > 2.0 * self.timeout:
                # the planner reported free space before and does not any more: the LiDAR is silent
                if self.was_moving:
                    self.get_logger().warn('No LiDAR data (no /apf_clearance): stopping.')
                self._stop()
                return
            v = min(v, max(0.0, self.clear_ahead - self.stop_distance) / self.time_to_obstacle)
            w_limit *= float(np.clip(self.clear_near / self.slow_turn_distance,
                                     self.min_turn_fraction, 1.0))

        v = min(v, self.v_prev + self.max_lin_acc * self.dt)          # gentle start
        omega = float(np.clip(self.Kw * err_theta, -w_limit, w_limit))

        self._publish(v, omega)
        self.was_moving = True


def _raise_keyboard_interrupt(signum, frame):
    raise KeyboardInterrupt


def main(args=None):
    # rclpy's own SIGINT handler shuts the context down before the node can react, and a
    # publisher of a dead context cannot send anything: the robot would keep driving with the
    # last command after Ctrl+C.  The signals are therefore handled here, so that the stop
    # command below still goes out.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # explicit: a process started in the background of a script inherits SIGINT = ignored
    signal.signal(signal.SIGINT, _raise_keyboard_interrupt)
    signal.signal(signal.SIGTERM, _raise_keyboard_interrupt)
    node = ForceToCmdVel()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        # while the context is being shut down rcl may raise RCLError from the wait set
        if rclpy.ok():
            raise
    finally:
        # leave the robot standing
        try:
            for _ in range(3):
                node._publish(0.0, 0.0)
                time.sleep(0.02)
        except Exception:                     # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
