import json
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class ItemServer(Node):
    def __init__(self):
        super().__init__('item_server')
        default = os.path.join(get_package_share_directory('cart_core'), 'config', 'items.yaml')
        path = self.declare_parameter('items_file', default).value

        with open(path, encoding='utf-8') as f:
            self.items = yaml.safe_load(f)['items']

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, 'items', qos)
        msg = String()
        msg.data = json.dumps(self.items, ensure_ascii=False)
        self.pub.publish(msg)
        self.get_logger().info(f'품목 {len(self.items)}개 발행')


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