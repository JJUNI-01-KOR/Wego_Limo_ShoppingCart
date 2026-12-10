import rclpy
from rclpy.node import Node


class ItemServer(Node):
    def __init__(self):
        super().__init__('item_server')
        self.get_logger().info('item_server 시작')


def main(args=None):
    rclpy.init(args=args)
    node = ItemServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()