"""CSV logger used when ICP is not running: wheel odometry only (time, x_odom, y_odom, yaw_odom)."""
import rclpy
from rclpy.executors import ExternalShutdownException

from lidar_odom.logger import Logger as _Logger


class Logger(_Logger):

    NODE_NAME = 'lidar_logger_map'
    LOG_ICP = False


def main(args=None):
    rclpy.init(args=args)
    node = Logger()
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
