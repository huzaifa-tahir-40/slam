"""
Small SE(2) / bookkeeping helpers shared by the nodes of this package.

Nothing in here depends on tf_transformations (which needs the extra
`transforms3d` pip package and is a frequent source of import errors); a planar
robot only ever needs the yaw angle of a quaternion.
"""
import math
import os
from collections import deque

import numpy as np


# --------------------------------------------------------------------------
# angles / quaternions
# --------------------------------------------------------------------------

def wrap_angle(angle):
    """Wrap an angle (scalar or array) to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def yaw_from_quaternion(q) -> float:
    """Yaw of a geometry_msgs/Quaternion (rotation about z)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_yaw(yaw: float):
    """(x, y, z, w) of a pure rotation about z."""
    return 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


# --------------------------------------------------------------------------
# SE(2):  a pose is the tuple (x, y, theta), i.e. the transform  p_parent = R(theta) p_child + [x, y]
# --------------------------------------------------------------------------

def rot2d(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def se2_compose(a, b):
    """T_a * T_b  (apply b first, then a)."""
    ca, sa = math.cos(a[2]), math.sin(a[2])
    return (a[0] + ca * b[0] - sa * b[1],
            a[1] + sa * b[0] + ca * b[1],
            float(wrap_angle(a[2] + b[2])))


def se2_inverse(a):
    ca, sa = math.cos(a[2]), math.sin(a[2])
    return (-(ca * a[0] + sa * a[1]),
            -(-sa * a[0] + ca * a[1]),
            float(wrap_angle(-a[2])))


def se2_between(a, b):
    """inv(T_a) * T_b : pose b expressed in the frame of pose a."""
    return se2_compose(se2_inverse(a), b)


def se2_apply(a, pts: np.ndarray) -> np.ndarray:
    """Transform an (N, 2) array of points:  p' = R(theta) p + t."""
    return pts @ rot2d(a[2]).T + np.array([a[0], a[1]])


# --------------------------------------------------------------------------
# time-indexed pose buffer (odometry history)
# --------------------------------------------------------------------------

class PoseBuffer:
    """
    Short history of stamped poses with linear interpolation.

    A LiDAR scan is processed (and its ICP result published) some time after
    the instant it was taken.  Pairing it with "the latest odometry" therefore
    mixes two different instants; at 0.3 rad/s every 0.1 s of delay is 1.7 deg.
    Every node that combines a scan with odometry looks the odometry up at the
    scan's own header stamp through this buffer instead.  (On the recorded lab
    run the pose of a scan agrees with the /odom pose of the same stamp to
    about 1 mrad, so no extra time offset is needed.)
    """

    def __init__(self, max_age: float = 10.0):
        self.max_age = max_age
        self.buf = deque()            # (t, x, y, unwrapped yaw)

    def __len__(self):
        return len(self.buf)

    def clear(self):
        self.buf.clear()

    def add(self, t: float, x: float, y: float, yaw: float):
        if self.buf:
            t_last, _, _, yaw_last = self.buf[-1]
            if t <= t_last:
                if t < t_last - 1.0:      # clock jumped backwards (bag restarted): start over
                    self.buf.clear()
                else:
                    return
            else:
                yaw = yaw_last + float(wrap_angle(yaw - yaw_last))     # keep yaw continuous
        self.buf.append((t, x, y, yaw))
        while self.buf and t - self.buf[0][0] > self.max_age:
            self.buf.popleft()

    def latest(self):
        if not self.buf:
            return None
        t, x, y, yaw = self.buf[-1]
        return t, (x, y, float(wrap_angle(yaw)))

    def lookup(self, t: float, tolerance: float = 0.5):
        """Pose at time t, or None when t is further than `tolerance` outside the buffer."""
        if not self.buf:
            return None
        if t <= self.buf[0][0]:
            if self.buf[0][0] - t > tolerance:
                return None
            _, x, y, yaw = self.buf[0]
            return x, y, float(wrap_angle(yaw))
        if t >= self.buf[-1][0]:
            if t - self.buf[-1][0] > tolerance:
                return None
            _, x, y, yaw = self.buf[-1]
            return x, y, float(wrap_angle(yaw))
        # newest samples are the ones normally asked for: search from the back
        for i in range(len(self.buf) - 1, 0, -1):
            t0, x0, y0, th0 = self.buf[i - 1]
            if t0 <= t:
                t1, x1, y1, th1 = self.buf[i]
                a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
                return (x0 + a * (x1 - x0), y0 + a * (y1 - y0),
                        float(wrap_angle(th0 + a * (th1 - th0))))
        return None


def sweep_twist(odom_buf: 'PoseBuffer', msg, fallback=None):
    """
    Mean (v, omega) of the robot while the scan `msg` was being swept, taken from
    the odometry poses at the start and at the end of the sweep (on the MicroROS V2:
    interpolated /odom_raw poses).  The twist field of the odometry message is only
    used as a fallback, because on some robots it is a noisy finite difference.
    Returns None for instantaneous (simulated) scans.
    """
    sweep = len(msg.ranges) * msg.time_increment
    if sweep <= 0.0:
        return None
    t0 = stamp_to_sec(msg.header.stamp)
    a = odom_buf.lookup(t0)
    b = odom_buf.lookup(t0 + sweep)
    if a is None or b is None:
        return fallback
    d = se2_between(a, b)
    return d[0] / sweep, d[2] / sweep


# --------------------------------------------------------------------------
# QoS
# --------------------------------------------------------------------------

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


# --------------------------------------------------------------------------
# LaserScan -> points
# --------------------------------------------------------------------------

def scan_to_points(msg, lidar_offset_x: float = 0.0, deskew_twist=None,
                   min_range: float = 0.0, max_range: float = float('inf')) -> np.ndarray:
    """
    Convert a LaserScan to an (N, 2) array of points in the robot (base) frame.

    lidar_offset_x : x position of the LiDAR in the base frame [m], + = in front
                     of the wheel axis.  MicroROS V2: read it from the robot's TF
                     tree with probe_robot and put it into microros_v2.yaml.
                     Ignoring an offset d makes the estimated pose trace a circle
                     of radius d whenever the robot turns on the spot.
    deskew_twist   : optional (v, omega) of the robot during the sweep.  The rays
                     of one scan are not taken at the same instant; with this
                     argument ray i is assumed to be taken i * time_increment
                     after the header stamp (the sensor_msgs/LaserScan
                     convention) and is moved back to where the robot was at
                     the header stamp.  Off by default in the nodes: on the
                     earlier recordings it did not improve the registration
                     (rmse 0.022 m without, 0.023 m with).  Not yet evaluated on
                     the MicroROS V2's T-mini Plus.  Scans with
                     time_increment == 0 (simulation) are never touched.
    """
    ranges = np.asarray(msg.ranges, dtype=np.float64)
    n = ranges.shape[0]
    idx = np.arange(n)
    angles = msg.angle_min + idx * msg.angle_increment

    lo = max(min_range, 0.0)
    valid = np.isfinite(ranges) & (ranges > lo) & (ranges < max_range)
    ranges, angles, idx = ranges[valid], angles[valid], idx[valid]

    x = ranges * np.cos(angles) + lidar_offset_x
    y = ranges * np.sin(angles)

    if deskew_twist is not None and msg.time_increment > 0.0:
        v, w = deskew_twist
        dt = idx * msg.time_increment                 # time of each ray after the header stamp
        # pose of the robot at ray time, expressed in the robot frame at the header stamp
        th = w * dt
        px = v * dt * np.cos(0.5 * th)
        py = v * dt * np.sin(0.5 * th)
        c, s = np.cos(th), np.sin(th)
        x, y = px + c * x - s * y, py + s * x + c * y

    return np.column_stack([x, y])


# --------------------------------------------------------------------------
# workspace paths
# --------------------------------------------------------------------------

def _walk_up(start):
    d = os.path.abspath(start)
    while True:
        yield d
        parent = os.path.dirname(d)
        if parent == d:
            return
        d = parent


def workspace_dir() -> str:
    """
    Directory that holds map.csv / maps/ / my_logs/.

    The original code hard-coded ~/apf_ws, so the nodes crashed with
    FileNotFoundError as soon as the repository was cloned under another name.
    Search order:
      1. $SLAM_WS
      2. the colcon workspace this package is installed in (found from __file__)
      3. the current directory and its parents
      4. ~/apf_ws  (the original location)
    The first candidate that contains map.csv or maps/ wins; otherwise the
    current directory is used.
    """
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


def load_map_csv(path: str, has_header: bool = True) -> np.ndarray:
    """Load an 'x,y' CSV point map as an (N, 2) float64 array (non-finite rows dropped)."""
    pts = np.loadtxt(path, delimiter=',', skiprows=1 if has_header else 0, usecols=(0, 1), ndmin=2)
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
    return pts[np.all(np.isfinite(pts), axis=1)]
