import rclpy
from .ha_bridge_node import HaBridgeNode


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HaBridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
