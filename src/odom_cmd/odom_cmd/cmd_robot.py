import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.duration import Duration
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from geometry_msgs.msg import Twist, TwistStamped


def yaw_from_quaternion(q) -> float:
    """Yaw of a geometry_msgs Quaternion (replaces tf_transformations, which is not installed by default)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SquareController(Node):

    def __init__(self):
        super().__init__("cmd_robot")
        
        self.num_squares = 20

        self.Kv = 0.5
        self.Kw = 0.7

        self.max_linear = 0.2
        self.max_angular = 0.7

        self.goal_tol = 0.02
        self.heading_tol = math.radians(1.5)

        # Publishers/Subscribers 
        # Robot specific, set by the robot file.  MicroROS V2 (robot_bringup/config/
        # microros_v2.yaml): plain Twist on /cmd_vel (cmd_vel_stamped: false) and odometry on
        # /odom_raw.  The values here are only the fallback when no robot file is loaded.
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('cmd_vel_stamped', True)
        self.declare_parameter('odom_topic', '/odom')
        self.cmd_vel_stamped = bool(self.get_parameter('cmd_vel_stamped').value)

        self.cmd_pub = self.create_publisher(
            TwistStamped if self.cmd_vel_stamped else Twist,
            self.get_parameter('cmd_vel_topic').value,
            10
        )

        # best-effort: receives from reliable and from best-effort (micro-ROS) publishers
        self.odom_sub = self.create_subscription(
            Odometry,
            self.get_parameter('odom_topic').value,
            self.odom_callback,
            QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        )

        self.timer = self.create_timer(
            0.02,
            self.control_loop
        )

        # Robot State

        self.pose_received = False
        self.initialized = False

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # Mission

        self.current_corner = 0
        self.completed_squares = 0

        self.state = "ROTATE"

    @staticmethod
    def wrap(angle):
        """Wrap angle to [-pi, pi]"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        
        self.pose_received = True
        
        if not self.initialized:
            # Use absolute coordinates for the square
            self.goals = [
                (0.5, 0.0),    # Corner 1
                (0.5, 0.5),    # Corner 2
                (0.0, 0.5),    # Corner 3
                (0.0, 0.0)     # Corner 4 (back to start)
            ]
            
            self.initialized = True
            self.get_logger().info("Square initialized with absolute coordinates.")

    def publish_cmd(self, v, w):

        if self.cmd_vel_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            twist = msg.twist
        else:
            msg = twist = Twist()

        twist.linear.x = float(v)
        twist.angular.z = float(w)

        self.cmd_pub.publish(msg)

    def stop_robot(self):
        self.publish_cmd(0.0, 0.0)

    def control_loop(self):

        if not self.pose_received or not self.initialized:
            return

        if self.completed_squares >= self.num_squares:
            self.stop_robot()
            return
        

        goal_x, goal_y = self.goals[self.current_corner]

        dx = goal_x - self.x
        dy = goal_y - self.y

        rho = math.hypot(dx, dy)
        desired_heading = math.atan2(dy, dx)
        alpha = self.wrap(desired_heading - self.yaw)

        # ---------------- ROTATE ----------------
        if self.state == "ROTATE":

            if abs(alpha) > self.heading_tol:

                w = self.Kw * alpha
                w = max(-self.max_angular, min(self.max_angular, w))

                self.publish_cmd(0.0, w)

            else:

                self.stop_robot()
                self.state = "MOVE"

                self.get_logger().info(
                    f"Moving to corner {self.current_corner + 1}"
                )

        elif self.state == "MOVE":

            # If heading error becomes too large, rotate first
            if abs(alpha) > math.radians(10.0):
                self.stop_robot()
                self.state = "ROTATE"
                return

            if rho > self.goal_tol:

                v = self.Kv * rho
                v = min(v, self.max_linear)

                # Proportional heading correction
                w = self.Kw * alpha
                w = max(-self.max_angular, min(self.max_angular, w))

                self.publish_cmd(v, w)

            else:

                self.stop_robot()

                self.current_corner += 1

                if self.current_corner >= len(self.goals):

                    self.current_corner = 0
                    self.completed_squares += 1

                    self.get_logger().info(
                        f"Completed square "
                        f"{self.completed_squares}/{self.num_squares}"
                    )

                    if self.completed_squares >= self.num_squares:
                        self.stop_robot()
                        self.get_logger().info("Mission Complete.")
                        return

                self.state = "ROTATE"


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
    node = SquareController()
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
                node.stop_robot()
                time.sleep(0.02)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
