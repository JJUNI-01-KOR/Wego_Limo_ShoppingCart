import rclpy
from rclpy.node import Node


class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        self.get_logger().info('target_detector 시작')


def main(args=None):
    rclpy.init(args=args)
    node = TargetDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()