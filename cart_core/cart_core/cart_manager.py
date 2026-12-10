import rclpy
from rclpy.node import Node


class CartManager(Node):
    def __init__(self):
        super().__init__('cart_manager')
        self.get_logger().info('cart_manager 시작')


def main(args=None):
    rclpy.init(args=args)
    node = CartManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()