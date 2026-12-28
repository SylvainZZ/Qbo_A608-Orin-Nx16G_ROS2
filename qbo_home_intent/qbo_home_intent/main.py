import sys

import rclpy
from rclpy.executors import MultiThreadedExecutor
from .home_intent_node import HomeIntentNode


def main(args=None):
    rclpy.init(args=args)
    try:
        node = HomeIntentNode()
    except Exception:
        # Never allow startup tracebacks to expose private reference data.
        print("HOME_INTENT_STARTUP_FAILED: run probe_b3.py --private-check locally", file=sys.stderr)
        rclpy.shutdown()
        raise SystemExit(1) from None
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
