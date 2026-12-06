"""Small helpers shared by the EKF nodes (no tf_transformations dependency)."""
import math
import os
from collections import deque

import numpy as np


def wrap_angle(angle):
    """Wrap an angle (scalar or array) to [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_yaw(yaw: float):
    return 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def sec_to_stamp(t: float, stamp):
    sec = int(math.floor(t))
    stamp.sec = sec
    stamp.nanosec = int(round((t - sec) * 1e9)) % 1000000000
    return stamp


def se2_compose(a, b):
    """T_a * T_b for poses (x, y, theta)."""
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
    """inv(T_a) * T_b."""
    return se2_compose(se2_inverse(a), b)


class PoseBuffer:
    """Short history of stamped poses with linear interpolation (yaw kept continuous)."""

    def __init__(self, max_age: float = 5.0):
        self.max_age = max_age
        self.buf = deque()

    def __len__(self):
        return len(self.buf)

    def clear(self):
        self.buf.clear()

    def add(self, t, x, y, yaw):
        if self.buf:
            t_last, _, _, yaw_last = self.buf[-1]
            if t <= t_last:
                if t < t_last - 1.0:
                    self.buf.clear()
                else:
                    return
            else:
                yaw = yaw_last + float(wrap_angle(yaw - yaw_last))
        self.buf.append((t, x, y, yaw))
        while self.buf and t - self.buf[0][0] > self.max_age:
            self.buf.popleft()

    def latest(self):
        if not self.buf:
            return None
        t, x, y, yaw = self.buf[-1]
        return t, (x, y, float(wrap_angle(yaw)))

    def lookup(self, t, tolerance: float = 0.5):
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
        for i in range(len(self.buf) - 1, 0, -1):
            t0, x0, y0, th0 = self.buf[i - 1]
            if t0 <= t:
                t1, x1, y1, th1 = self.buf[i]
                a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
                return (x0 + a * (x1 - x0), y0 + a * (y1 - y0),
                        float(wrap_angle(th0 + a * (th1 - th0))))
        return None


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


def symmetrize(P: np.ndarray) -> np.ndarray:
    return 0.5 * (P + P.T)
