import sys

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from .home_intent_node import HomeIntentNode


def main(args=None):
    rclpy.init(args=args)
    node = executor = None
    try:
        try:
            node = HomeIntentNode()
        except (KeyboardInterrupt, ExternalShutdownException):
            raise
        except Exception:
            # Never allow startup tracebacks to expose private reference data.
            print("HOME_INTENT_STARTUP_FAILED: run probe_b3.py --private-check locally", file=sys.stderr)
            raise SystemExit(1) from None
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        # SIGINT and an external ROS context shutdown are normal stops.
        pass
    finally:
        try:
            if executor is not None:
                executor.shutdown()
        finally:
            try:
                if node is not None:
                    node.destroy_node()
            finally:
                rclpy.try_shutdown()


if __name__ == "__main__":
    main()
