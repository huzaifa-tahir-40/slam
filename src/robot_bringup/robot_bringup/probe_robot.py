"""
Looks at a running robot and prints what the localisation nodes need to know about it.

    ros2 run robot_bringup probe_robot            # listens for 8 s
    ros2 run robot_bringup probe_robot --ros-args -p duration:=15.0 -p scan_topic:=/scan

It only listens: it publishes nothing and does not move the robot.  Start the robot's own
bringup first (for the Yahboom MicroROS car: `ros2 launch microros_v2_bringup car_base.launch.py`).

Reported
  * which odometry / scan / IMU topics exist, their type, rate, QoS and frame ids
  * the type the robot expects on /cmd_vel (Twist or TwistStamped)
  * where the LiDAR is mounted (from TF: base frame -> scan frame)
  * the offset between the message stamps and this computer's clock
  * a block of YAML to paste into robot_bringup/config/<robot>.yaml
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Stream:
    """Counts the messages of one topic and remembers the first / last one."""

    def __init__(self, node, msg_type, topic):
        self.node = node
        self.topic = topic
        self.count = 0
        self.first_time = None
        self.last_time = None
        self.first = None
        self.last = None
        self.offsets = []           # local clock - header stamp [s]
        qos = QoSProfile(depth=50, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.sub = node.create_subscription(msg_type, topic, self._callback, qos)

    def _callback(self, msg):
        now = time.time()
        self.count += 1
        if self.first is None:
            self.first, self.first_time = msg, now
        self.last, self.last_time = msg, now
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0.0:
            self.offsets.append(now - stamp)

    @property
    def rate(self):
        if self.count < 2 or self.last_time <= self.first_time:
            return 0.0
        return (self.count - 1) / (self.last_time - self.first_time)

    def offset(self):
        if not self.offsets:
            return None
        s = sorted(self.offsets)
        return s[len(s) // 2]

    def qos_text(self):
        infos = self.node.get_publishers_info_by_topic(self.topic)
        if not infos:
            return 'no publisher'
        rel = {getattr(i.qos_profile.reliability, 'name', str(i.qos_profile.reliability)).lower()
               for i in infos}
        return f"{len(infos)} publisher(s), {'/'.join(sorted(rel))}"


class Probe(Node):

    def __init__(self):
        super().__init__('probe_robot')
        self.declare_parameter('duration', 8.0)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topics', ['/odom_raw', '/odom'])
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('base_frames', ['base_footprint', 'base_link'])

        gp = self.get_parameter
        self.duration = float(gp('duration').value)
        self.cmd_vel_topic = gp('cmd_vel_topic').value
        self.base_frames = list(gp('base_frames').value)

        self.scan = Stream(self, LaserScan, gp('scan_topic').value)
        self.odoms = [Stream(self, Odometry, t) for t in gp('odom_topics').value]
        self.imu = Stream(self, Imu, gp('imu_topic').value)

        self.tf_buffer = None
        try:
            import tf2_ros
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        except Exception as exc:                                    # tf2_ros missing
            self.get_logger().warn(f'TF is not available ({exc}); the LiDAR mounting is not read.')

        self.get_logger().info(f'Listening for {self.duration:.0f} s - leave the robot standing still.')

    # ------------------------------------------------------------------
    def lidar_mounting(self):
        """(base_frame, x, y, yaw) of the scan frame in the base frame, or None."""
        if self.tf_buffer is None or self.scan.last is None:
            return None
        scan_frame = self.scan.last.header.frame_id.lstrip('/')
        for base in self.base_frames:
            try:
                t = self.tf_buffer.lookup_transform(base, scan_frame, rclpy.time.Time())
            except Exception:
                continue
            tr = t.transform
            return base, tr.translation.x, tr.translation.y, yaw_from_quaternion(tr.rotation)
        return None

    def cmd_vel_type(self):
        infos = self.get_subscriptions_info_by_topic(self.cmd_vel_topic)
        types = sorted({i.topic_type for i in infos if i.node_name != self.get_name()})
        return types

    # ------------------------------------------------------------------
    def report(self):
        out = []
        p = out.append
        p('')
        p('=' * 78)
        p('ROBOT PROBE')
        p('=' * 78)

        # ---- odometry
        p('\nOdometry')
        best_odom = None
        for s in self.odoms:
            if s.count == 0:
                p(f'  {s.topic:<12} nothing received   ({s.qos_text()})')
                continue
            m = s.last
            d = math.hypot(m.pose.pose.position.x - s.first.pose.pose.position.x,
                           m.pose.pose.position.y - s.first.pose.pose.position.y)
            p(f'  {s.topic:<12} {s.rate:5.1f} Hz   {s.qos_text()}')
            p(f"  {'':<12} frame '{m.header.frame_id}' -> child '{m.child_frame_id}'   "
              f'pose ({m.pose.pose.position.x:.3f}, {m.pose.pose.position.y:.3f}, '
              f'{yaw_from_quaternion(m.pose.pose.orientation):.3f} rad)   moved {d * 1000:.0f} mm')
            if best_odom is None:
                best_odom = s
        if best_odom is None:
            p('  !! no odometry received on any of the topics above')

        # ---- scan
        p('\nLiDAR')
        s = self.scan
        scan = s.last
        if scan is None:
            p(f'  {s.topic:<12} nothing received   ({s.qos_text()})')
        else:
            n = len(scan.ranges)
            valid = [r for r in scan.ranges if math.isfinite(r) and r > 0.0]
            span = n * scan.angle_increment
            p(f'  {s.topic:<12} {s.rate:5.1f} Hz   {s.qos_text()}')
            p(f"  {'':<12} frame '{scan.header.frame_id}'   {n} rays, {len(valid)} valid")
            p(f"  {'':<12} angles {scan.angle_min:+.3f} .. {scan.angle_max:+.3f} rad, "
              f'step {math.degrees(scan.angle_increment):.3f} deg, covers {math.degrees(span):.0f} deg')
            p(f"  {'':<12} range limits {scan.range_min:.2f} .. {scan.range_max:.2f} m"
              + (f', measured {min(valid):.2f} .. {max(valid):.2f} m' if valid else ''))
            p(f"  {'':<12} time_increment {scan.time_increment:.2e} s, scan_time {scan.scan_time:.3f} s")
            if scan.angle_increment < 0.0:
                p('  !! angle_increment is negative (clockwise scan) - tell the developer, the')
                p('     nodes assume counter-clockwise scans')
            if valid and min(valid) < 0.15:
                p(f'  note: closest return {min(valid):.2f} m - if nothing is that close, the LiDAR')
                p('        sees the robot itself; keep min_range above that distance')

        # ---- IMU
        p('\nIMU')
        s = self.imu
        if s.count == 0:
            p(f'  {s.topic:<12} nothing received   ({s.qos_text()})')
        else:
            m = s.last
            p(f"  {s.topic:<12} {s.rate:5.1f} Hz   {s.qos_text()}   frame '{m.header.frame_id}'")
            p(f"  {'':<12} gyro z {m.angular_velocity.z:+.4f} rad/s (should be ~0 at rest)")

        # ---- cmd_vel
        p('\nVelocity command')
        types = self.cmd_vel_type()
        stamped = None
        if not types:
            p(f'  {self.cmd_vel_topic}: nobody subscribes - is the robot connected?')
        else:
            p(f"  {self.cmd_vel_topic}: the robot expects {', '.join(types)}")
            if len(types) == 1:
                stamped = types[0].endswith('TwistStamped')

        # ---- clock
        p('\nClock (this computer minus message stamp)')
        offs = [(x.topic, x.offset()) for x in [self.scan, self.imu] + self.odoms if x.offset() is not None]
        for topic, off in offs:
            p(f'  {topic:<12} {off:+.3f} s')
        if offs and max(abs(o) for _, o in offs) > 0.5:
            p('  !! more than 0.5 s: the robot clock and this computer disagree.  The filter still')
            p('     works (it only compares robot stamps with each other), but RViz may drop the')
            p('     data as too old / too new.')
        if len(offs) >= 2 and max(o for _, o in offs) - min(o for _, o in offs) > 0.2:
            p('  !! the topics disagree with each other by more than 0.2 s: scans and odometry')
            p('     cannot be matched by time stamp reliably.')

        # ---- TF
        p('\nLiDAR mounting (TF)')
        mount = self.lidar_mounting()
        if mount is None:
            p('  not available: no TF between ' + ' / '.join(self.base_frames) + ' and the scan frame.')
            p('  Measure by hand: distance of the LiDAR centre in front of the wheel axis, and')
            p("  whether the LiDAR's zero direction points forwards (0) or backwards (3.14159).")
        else:
            base, x, y, yaw = mount
            p(f"  '{base}' -> '{scan.header.frame_id}':  x {x:+.4f} m, y {y:+.4f} m, yaw {yaw:+.4f} rad")
            if abs(y) > 0.005:
                p('  !! the LiDAR is off the centre line (y != 0); the nodes only model x and yaw')

        # ---- YAML
        p('\n' + '-' * 78)
        p('Paste into robot_bringup/config/<robot>.yaml  (section  /**: ros__parameters:)')
        p('-' * 78)
        if best_odom is not None:
            raw = next((x for x in self.odoms if x.count and x.topic.endswith('_raw')), best_odom)
            p(f'    odom_topic: {raw.topic}')
        p(f'    cmd_vel_topic: {self.cmd_vel_topic}')
        if stamped is not None:
            p(f"    cmd_vel_stamped: {'true' if stamped else 'false'}")
        if mount is not None:
            p(f'    lidar_offset_x: {mount[1]:.4f}')
            p(f'    lidar_yaw: {mount[3]:.4f}')
        p('')
        p('Not readable from topics (take them from the robot documentation / its own parameter')
        p('files, or measure): wheel_radius, wheel_separation, robot_radius.')
        p('=' * 78)
        print('\n'.join(out), flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = Probe()
    try:
        end = time.time() + node.duration
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.report()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
