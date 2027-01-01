"""
Open-loop (dead-reckoning) closed-path driver for a differential-drive robot.

Drives the robot around a repeatable closed path (square or circle) using purely time-based
velocity commands, so the same excitation can be logged and replayed for the odometry /
process-noise experiments.  Publishes geometry_msgs/TwistStamped on `cmd_vel_topic`.

Timing
------
The original node advanced through the segments by counting timer ticks
(`seg_elapsed += dt`).  A ROS timer that fires late does not catch up, so every late tick made
the segment longer than planned, and each segment was additionally rounded up to a whole
number of ticks; over 5 loops of a square that is 40 segments of accumulated error.  The plan
is now a list of absolute switching times measured on the node's clock from the first tick:
a late tick shortens the next one instead of shifting the whole trajectory.

`num_loops` circles used to last twice as long as planned (the duration of one revolution was
multiplied by 2, i.e. two revolutions per "loop").  One loop is now one revolution; set
`num_loops` accordingly.

Usage
-----
    ros2 run odom_cmd cmd_robot_path --ros-args -p shape:=square -p num_loops:=3 \
        -p linear_speed:=0.15 -p angular_speed:=0.5 -p side_length:=1.0

    ros2 run odom_cmd cmd_robot_path --ros-args -p shape:=circle -p num_loops:=5 \
        -p linear_speed:=0.15 -p radius:=0.5
"""
import math
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, TwistStamped


class ClosedLoopDriver(Node):

    DEFAULT_NUM_LOOPS = 5

    def __init__(self):
        super().__init__('closed_loop_driver')
        # Parameters
        self.declare_parameter('shape', 'circle')            # 'square' or 'circle'
        self.declare_parameter('num_loops', self.DEFAULT_NUM_LOOPS)
        self.declare_parameter('linear_speed', 0.15)          # m/s
        self.declare_parameter('angular_speed', 0.5)          # rad/s, used for square corner turns
        self.declare_parameter('side_length', 1.0)            # m, square only
        self.declare_parameter('radius', 0.5)                 # m, circle only
        self.declare_parameter('control_rate', 20.0)          # Hz
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        # MicroROS V2: false, set by its robot file - the firmware takes a plain
        # geometry_msgs/Twist.  true publishes TwistStamped.
        self.declare_parameter('cmd_vel_stamped', True)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('pause_between_segments', 0.0) # s, optional dwell (e.g. to let wheel jerk settle)
        self.declare_parameter('start_delay', 1.0)            # s, zero command before the path starts
        self.declare_parameter('shutdown_when_done', False)

        self.shape = self.get_parameter('shape').value
        self.num_loops = int(self.get_parameter('num_loops').value)
        self.v = float(self.get_parameter('linear_speed').value)
        self.w_turn = float(self.get_parameter('angular_speed').value)
        self.side_length = float(self.get_parameter('side_length').value)
        self.radius = float(self.get_parameter('radius').value)
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.cmd_vel_stamped = bool(self.get_parameter('cmd_vel_stamped').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.pause_between = float(self.get_parameter('pause_between_segments').value)
        self.start_delay = max(0.0, float(self.get_parameter('start_delay').value))
        self.shutdown_when_done = bool(self.get_parameter('shutdown_when_done').value)

        if self.shape not in ('square', 'circle'):
            self.get_logger().warn(
                f"Unknown shape '{self.shape}', defaulting to 'square'."
            )
            self.shape = 'square'
        if self.v <= 0.0 or self.w_turn <= 0.0 or self.radius <= 0.0 or self.control_rate <= 0.0:
            raise ValueError('linear_speed, angular_speed, radius and control_rate must be positive.')

        # Publisher
        self.pub = self.create_publisher(
            TwistStamped if self.cmd_vel_stamped else Twist, self.cmd_vel_topic, 10)

        # Build the segment plan
        # Each segment: (linear_x, angular_z, duration_seconds)
        self.segments = self._build_segments()
        # absolute end time of every segment, measured from the start of the path
        self.end_times = []
        t = 0.0
        for seg in self.segments:
            t += seg[2]
            self.end_times.append(t)
        self.total_time = t
        self.get_logger().info(
            f"Planned {len(self.segments)} segments, shape='{self.shape}', "
            f"num_loops={self.num_loops}, total commanded time={self.total_time:.2f}s"
        )

        # Timer bookkeeping
        self.dt = 1.0 / self.control_rate
        self.seg_index = 0
        self.t_start = None                 # node clock time of the first tick [s]
        self.done = False
        self.timer = self.create_timer(self.dt, self._tick)

    # ------------------------------------------------------------------
    def _build_segments(self):
        segments = []

        if self.shape == 'square':
            straight_duration = self.side_length / self.v
            turn_duration = (math.pi / 2.0) / self.w_turn
            for _ in range(self.num_loops):
                for _ in range(4):
                    segments.append((self.v, 0.0, straight_duration))
                    if self.pause_between > 0.0:
                        segments.append((0.0, 0.0, self.pause_between))
                    segments.append((0.0, self.w_turn, turn_duration))
                    if self.pause_between > 0.0:
                        segments.append((0.0, 0.0, self.pause_between))

        elif self.shape == 'circle':
            w_circle = self.v / self.radius
            loop_duration = (2.0 * math.pi * self.radius) / self.v      # one revolution
            for _ in range(self.num_loops):
                segments.append((self.v, w_circle, loop_duration))
                if self.pause_between > 0.0:
                    segments.append((0.0, 0.0, self.pause_between))

        return segments

    # ------------------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self):
        if self.done:
            return

        now = self._now()
        if self.t_start is None:
            if now == 0.0:
                return                      # use_sim_time and /clock has not started yet
            self.t_start = now + self.start_delay
        elapsed = now - self.t_start
        if elapsed < 0.0:
            self._publish(0.0, 0.0)         # also lets the subscriber connect before the path starts
            return

        while self.seg_index < len(self.segments) and elapsed >= self.end_times[self.seg_index]:
            self.seg_index += 1

        if self.seg_index >= len(self.segments):
            self._publish(0.0, 0.0)
            self.get_logger().info("Closed-path trajectory complete. Robot stopped.")
            self.done = True
            if self.shutdown_when_done:
                self.timer.cancel()
                # leave the spin loop: main() repeats the stop command while the context
                # is still valid, then shuts down
                raise SystemExit
            return

        v, w, _ = self.segments[self.seg_index]
        self._publish(v, w)

    # ------------------------------------------------------------------
    def _publish(self, v, w):
        if self.cmd_vel_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            twist = msg.twist
        else:
            msg = twist = Twist()
        twist.linear.x = float(v)
        twist.angular.z = float(w)
        self.pub.publish(msg)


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
    node = ClosedLoopDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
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
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
