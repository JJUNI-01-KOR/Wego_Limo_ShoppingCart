import math

from rclpy.qos import qos_profile_sensor_data

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from cart_core.follow_logic import follow_cmd

LOST_SEC = 1.0    # 이 시간 넘게 사람이 안 보이면 정지
SEARCH_W = 0.5    # 탐색 상태 제자리 회전 속도


class FollowController(Node):
    def __init__(self):
        super().__init__('follow_controller')
        # 내보내는 것: 추종용 속도 명령 (twist_mux가 최종 선택)
        self.pub = self.create_publisher(Twist, 'cmd_vel_follow', 10)
        # 받는 것: 사람 위치, LiDAR, 카트 상태
        self.create_subscription(PoseStamped, 'target/pose', self.on_target, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, 'cart/state', self.on_state, 10)

        # 콜백이 채워 두는 최신 값들
        self.target = None
        self.last_seen = None
        self.front_min = math.inf
        self.state = 'IDLE'

        # 0.1초(10 Hz)마다 속도를 결정하는 제어 루프
        self.create_timer(0.1, self.step)
        self.get_logger().info('follow_controller 시작')

    # 콜백은 "저장만" 한다
    def on_target(self, msg):
        self.target = (msg.pose.position.x, msg.pose.position.y)
        self.last_seen = self.get_clock().now()

    def on_scan(self, msg):
        # 정면 ±20도 안에서 가장 가까운 거리
        vals = []
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            if abs(a) < math.radians(20) and msg.range_min < r < msg.range_max:
                vals.append(r)
        self.front_min = min(vals) if vals else math.inf

    def on_state(self, msg):
        self.state = msg.data

    # 판단은 타이머에서
    def step(self):
        cmd = Twist()  # 기본값 0 = 정지
        if self.state == 'FOLLOW':
            lost = (self.last_seen is None or
                    (self.get_clock().now() - self.last_seen).nanoseconds / 1e9 > LOST_SEC)
            if not lost:
                cmd.linear.x, cmd.angular.z = follow_cmd(*self.target, self.front_min)
        elif self.state == 'SEARCH':
            cmd.angular.z = SEARCH_W
        # 그 외 상태나 사람을 놓친 경우 0을 보내서 확실히 정지
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = FollowController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()