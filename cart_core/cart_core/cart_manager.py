import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from cart_interfaces.srv import SetMode

LOST_SEC = 1.0      # 타깃이 이 시간 넘게 안 보이면 FOLLOW → SEARCH
SEARCH_SEC = 10.0   # 탐색을 이 시간 넘게 해도 못 찾으면 SEARCH → IDLE


class CartManager(Node):
    def __init__(self):
        super().__init__('cart_manager')
        self.state = 'IDLE'
        self.state_since = self.now()   # 현재 상태에 들어온 시각
        self.last_seen = None           # 타깃을 마지막으로 본 시각

        # 늦게 켜진 노드(웹 UI 등)도 현재 상태를 바로 받도록 TRANSIENT_LOCAL
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'cart/state', latched)
        self.estop_pub = self.create_publisher(Bool, 'e_stop', latched)
        self.notice_pub = self.create_publisher(String, 'cart/notice', 10)  # 화면 알림용

        self.create_subscription(PoseStamped, 'target/pose', self.on_target, 10)
        self.create_service(SetMode, 'cart/set_mode', self.on_set_mode)

        self.create_timer(0.1, self.step)   # 10 Hz로 전환 조건 검사
        self.publish_state()
        self.get_logger().info('cart_manager 시작')

    # ---------- 유틸 ----------
    def now(self):
        return self.get_clock().now()

    def elapsed(self, t):
        return (self.now() - t).nanoseconds / 1e9

    def change(self, new_state, reason=''):
        """상태 전환은 반드시 이 함수 하나로만 (로그와 발행을 한 곳에서)"""
        if new_state == self.state:
            return
        self.get_logger().info(f'{self.state} → {new_state} {reason}')
        self.state = new_state
        self.state_since = self.now()
        self.publish_state()

    def publish_state(self):
        self.state_pub.publish(String(data=self.state))
        self.estop_pub.publish(Bool(data=(self.state == 'ESTOP')))

    def notice(self, text):
        self.get_logger().warn(text)
        self.notice_pub.publish(String(data=text))

    # ---------- 입력 ----------
    def on_target(self, msg):
        self.last_seen = self.now()

    def on_set_mode(self, req, res):
        """화면 버튼 요청: 받아들일지 판단해서 응답"""
        mode = req.mode.upper()
        if mode == 'STOP':                       # 비상 정지는 언제나 허용
            self.change('ESTOP', '(사용자 정지)')
            res.accepted, res.message = True, '비상 정지'
        elif self.state == 'ESTOP' and mode != 'RESET':
            res.accepted, res.message = False, '비상 정지 중입니다. 해제 후 다시 시도하세요'
        elif mode == 'RESET':
            self.change('IDLE', '(정지 해제)')
            res.accepted, res.message = True, '대기 상태'
        elif mode == 'FOLLOW':
            self.change('FOLLOW', '(따라오기)')
            res.accepted, res.message = True, '따라가기 시작'
        elif mode == 'IDLE':
            self.change('IDLE')
            res.accepted, res.message = True, '대기 상태'
        else:                                     # GUIDE, RETURN은 다음 PR
            res.accepted, res.message = False, f'지원하지 않는 모드: {mode}'
        return res

    # ---------- 전환 규칙 ----------
    def step(self):
        if self.state == 'FOLLOW':
            # 마지막으로 본 시각과 FOLLOW에 들어온 시각 중 늦은 쪽 기준
            # → 따라오기를 누른 직후 1초는 마커를 보여 줄 여유
            ref = self.state_since
            if self.last_seen and self.last_seen > ref:
                ref = self.last_seen
            if self.elapsed(ref) > LOST_SEC:
                self.change('SEARCH', '(타깃 놓침)')

        elif self.state == 'SEARCH':
            if self.last_seen and self.elapsed(self.last_seen) < LOST_SEC:
                self.change('FOLLOW', '(타깃 재발견)')
            elif self.elapsed(self.state_since) > SEARCH_SEC:
                self.change('IDLE', '(탐색 시간 초과)')
                self.notice('사용자를 찾지 못했어요. 마커를 카메라에 보여 주세요')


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