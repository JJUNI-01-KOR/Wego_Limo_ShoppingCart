import json

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from cart_interfaces.srv import SetMode

LOST_SEC = 1.0      # 타깃이 이 시간 넘게 안 보이면 FOLLOW → SEARCH
SEARCH_SEC = 10.0   # 탐색을 이 시간 넘게 해도 못 찾으면 SEARCH → IDLE
NAV_STATES = ('GUIDE', 'RETURN')   # [GUIDE] Nav2가 운전하는 상태


class CartManager(Node):
    def __init__(self):
        super().__init__('cart_manager')
        self.state = 'IDLE'
        self.state_since = self.now()   # 현재 상태에 들어온 시각
        self.last_seen = None           # 타깃을 마지막으로 본 시각

        # [GUIDE] 출발점(복귀 위치) = 지도를 만들 때 출발한 자리
        self.home_x = self.declare_parameter('home_x', 0.0).value
        self.home_y = self.declare_parameter('home_y', 0.0).value
        self.items = {}          # 이름/ID/색 → 상품 정보
        self.goal_handle = None  # 진행 중인 Nav2 목표 (취소용)
        self.goal_seq = 0        # 오래된 결과를 무시하기 위한 번호

        # 늦게 켜진 노드(웹 UI 등)도 현재 상태를 바로 받도록 TRANSIENT_LOCAL
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, 'cart/state', latched)
        self.estop_pub = self.create_publisher(Bool, 'e_stop', latched)
        self.notice_pub = self.create_publisher(String, 'cart/notice', 10)  # 화면 알림용

        self.create_subscription(PoseStamped, 'target/pose', self.on_target, 10)
        # [GUIDE] item_server가 한 번 발행하는 상품 목록 (latched라 구독도 TRANSIENT_LOCAL)
        self.create_subscription(String, 'items', self.on_items, latched)
        self.create_service(SetMode, 'cart/set_mode', self.on_set_mode)

        # [GUIDE] Nav2 액션 클라이언트
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.create_timer(0.1, self.step)   # 10 Hz로 전환 조건 검사
        self.publish_state()
        self.get_logger().info('cart_manager 시작')

    # ---------- 유틸 ----------
    def now(self):
        return self.get_clock().now()

    def elapsed(self, t):
        return (self.now() - t).nanoseconds / 1e9

    def change(self, new_state, reason=''):
        """상태 전환은 반드시 이 함수 하나로만 (로그와 발행을 한 곳에서)."""
        if new_state == self.state:
            return
        # [GUIDE] 안내 중에 다른 상태로 바뀌면 Nav2 목표를 취소
        if self.state in NAV_STATES and new_state not in NAV_STATES:
            self.cancel_nav()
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

    def on_items(self, msg):
        """[GUIDE] 상품 목록을 이름, ID, 색 어느 것으로든 찾을 수 있게 저장."""
        data = json.loads(msg.data)
        items = data['items'] if isinstance(data, dict) else data
        self.items = {}
        for it in items:
            for key in (it['name'], str(it['id']), it['color']):
                self.items[key] = it
        self.get_logger().info(f'상품 {len(items)}개 받음')

    def on_set_mode(self, req, res):
        """화면 버튼 요청: 받아들일지 판단해서 응답."""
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
        elif mode == 'GUIDE':                    # [GUIDE] 상품 위치로 안내
            item = self.items.get(req.item)
            if item is None:
                res.accepted, res.message = False, f'모르는 상품: {req.item}'
            elif self.send_nav(item['x'], item['y'], 'GUIDE', item['name']):
                res.accepted, res.message = True, f"{item['name']}(으)로 안내 시작"
            else:
                res.accepted, res.message = False, '내비게이션이 준비되지 않았어요'
        elif mode == 'RETURN':                   # [GUIDE] 출발점으로 복귀
            if self.send_nav(self.home_x, self.home_y, 'RETURN', '출발점'):
                res.accepted, res.message = True, '출발점으로 복귀'
            else:
                res.accepted, res.message = False, '내비게이션이 준비되지 않았어요'
        else:
            res.accepted, res.message = False, f'지원하지 않는 모드: {mode}'
        return res

    # ---------- [GUIDE] Nav2 ----------
    def send_nav(self, x, y, state, label):
        """Nav2에 목표 좌표를 보내고 상태를 GUIDE/RETURN으로 바꾼다."""
        if not self.nav.wait_for_server(timeout_sec=1.0):
            return False
        self.cancel_nav()                        # 이전 목표가 있으면 취소

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.w = 1.0       # 도착 방향은 상관없음

        self.goal_seq += 1
        seq = self.goal_seq
        future = self.nav.send_goal_async(goal)
        future.add_done_callback(lambda f: self.on_goal_accepted(f, seq, label))
        self.change(state, f'({label})')
        return True

    def on_goal_accepted(self, future, seq, label):
        handle = future.result()
        if seq != self.goal_seq:                 # 그사이 새 목표가 왔으면 무시
            return
        if not handle.accepted:
            self.change('IDLE', '(Nav2 거절)')
            self.notice(f'{label}(으)로 갈 수 없어요')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self.on_nav_result(f, seq, label))

    def on_nav_result(self, future, seq, label):
        if seq != self.goal_seq or self.state not in NAV_STATES:
            return                               # 취소됐거나 오래된 결과
        self.goal_handle = None
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.change('IDLE', '(도착)')
            self.notice(f'{label}에 도착했어요')
        else:
            self.change('IDLE', f'(이동 실패: {status})')
            self.notice(f'{label}(으)로 가지 못했어요. 다시 시도해 주세요')

    def cancel_nav(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.goal_seq += 1                       # 늦게 오는 결과는 무시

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
        # GUIDE/RETURN은 Nav2 결과 콜백이 상태를 바꿔 줌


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