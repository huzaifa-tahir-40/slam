"""CSV logger for ekf_with_mapping: same as ekf_pkg.logger, but listens to /ekf_pred_map."""
import rclpy
from rclpy.executors import ExternalShutdownException

from ekf_pkg.logger import Logger as _Logger


class Logger(_Logger):

    NODE_NAME = 'ekf_map_logger'
    POSE_TOPIC = '/ekf_pred_map'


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
