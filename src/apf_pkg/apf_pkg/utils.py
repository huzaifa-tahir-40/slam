"""Small helpers shared by the APF nodes (no tf_transformations dependency)."""
import math
import os

import numpy as np


def wrap_angle(angle):
    """Wrap an angle (scalar or array) to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def odom_qos(depth: int = 50):
    """
    QoS for odometry subscriptions.

    The MicroROS V2 firmware publishes /odom_raw best-effort (10 Hz).  A reliable subscription
    - the rclpy default - silently receives nothing from a best-effort publisher, so the
    odometry subscriptions are best-effort.  They still receive from reliable publishers
    (bag replay, simulation).
    """
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy
    return QoSProfile(depth=depth, reliability=QoSReliabilityPolicy.BEST_EFFORT)


def cmd_vel_twist(msg):
    """The Twist of a /cmd_vel message, whether it is a Twist or a TwistStamped."""
    return msg.twist if hasattr(msg, 'twist') else msg


def _walk_up(start):
    d = os.path.abspath(start)
    while True:
        yield d
        parent = os.path.dirname(d)
        if parent == d:
            return
        d = parent


def workspace_dir() -> str:
    """Workspace that holds map.csv / maps/ / my_logs/ ($SLAM_WS, the colcon workspace, cwd, ~/apf_ws)."""
    candidates = []
    env = os.environ.get('SLAM_WS')
    if env:
        candidates.append(os.path.expanduser(env))
    candidates += list(_walk_up(os.path.dirname(os.path.realpath(__file__))))
    candidates += list(_walk_up(os.getcwd()))
    candidates.append(os.path.expanduser('~/apf_ws'))
    for d in candidates:
        if os.path.isfile(os.path.join(d, 'map.csv')) or os.path.isdir(os.path.join(d, 'maps')):
            return d
    return os.path.expanduser(env) if env else os.getcwd()


class PoseSource:
    """
    Robot pose (x, y, yaw) from either the EKF or the wheel odometry.

    pose_source == 'ekf'   -> geometry_msgs/PoseWithCovarianceStamped on `ekf_topic`
    pose_source == 'odom'  -> nav_msgs/Odometry on `odom_topic`

    The planner and the controller must use the SAME source: the force is computed in the
    frame of the pose and the controller compares its direction with the yaw of the pose.
    (Originally the planner used /odom while the controller subscribed to /ekf_pred with the
    wrong message type, so the controller never received a pose and steered with yaw = 0.)
    """

    def __init__(self, node, on_update=None):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import Odometry

        node.declare_parameter('pose_source', 'ekf')
        node.declare_parameter('ekf_topic', '/ekf_pred')
        node.declare_parameter('odom_topic', '/odom')
        self.source = node.get_parameter('pose_source').value
        if self.source not in ('ekf', 'odom'):
            node.get_logger().warn(f"Unknown pose_source '{self.source}', using 'ekf'.")
            self.source = 'ekf'

        self.node = node
        self.on_update = on_update
        self.q = np.zeros(2)
        self.yaw = 0.0
        self.frame_id = ''
        self.received = False
        self.last_time = None            # node clock time of the last pose [s]

        if self.source == 'ekf':
            topic = node.get_parameter('ekf_topic').value
            self.sub = node.create_subscription(PoseWithCovarianceStamped, topic, self._callback, 20)
        else:
            topic = node.get_parameter('odom_topic').value
            self.sub = node.create_subscription(Odometry, topic, self._callback, odom_qos(20))
        node.get_logger().info(f"Robot pose is taken from {topic} (pose_source={self.source}).")

    def _callback(self, msg):
        p = msg.pose.pose
        if not (math.isfinite(p.position.x) and math.isfinite(p.position.y)):
            return
        self.q = np.array([p.position.x, p.position.y])
        self.yaw = yaw_from_quaternion(p.orientation)
        self.frame_id = msg.header.frame_id.lstrip('/')
        self.received = True
        self.last_time = self.node.get_clock().now().nanoseconds * 1e-9
        if self.on_update is not None:
            self.on_update()

    def age(self) -> float:
        if self.last_time is None:
            return float('inf')
        return self.node.get_clock().now().nanoseconds * 1e-9 - self.last_time
