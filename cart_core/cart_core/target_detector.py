import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class TargetDetector(Node):
    def __init__(self):
        super().__init__('target_detector')
        # 파라미터: 따라갈 마커 ID, 실제 마커 한 변 길이(m)
        self.target_id = self.declare_parameter('target_id', 0).value
        self.marker_len = self.declare_parameter('marker_length', 0.10).value
        # [PR7] 카메라 장착 위치 (base_link → camera_mount, URDF 값)
        self.off_x = self.declare_parameter('cam_offset_x', 0.2).value   # 로봇 중심보다 앞 [m]
        self.off_y = self.declare_parameter('cam_offset_y', 0.1).value   # 로봇 중심보다 왼쪽 [m]

        self.bridge = CvBridge()
        self.K = None      # 카메라 내부 행렬 (초점거리, 중심점)
        self.D = None      # 렌즈 왜곡 계수

        # ArUco 사전과 검출기 (OpenCV 버전에 따라 API가 달라서 둘 다 대응)
        self.dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'ArucoDetector'):            # OpenCV 4.7 이상
            self.detector = cv2.aruco.ArucoDetector(self.dict, cv2.aruco.DetectorParameters())
        else:                                               # 4.6 이하
            self.detector = None
            self.params = cv2.aruco.DetectorParameters_create()

        # 마커의 실제 3D 모서리 좌표 (마커 중심이 원점, 단위 m)
        h = self.marker_len / 2
        self.obj_pts = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)

        self.pub = self.create_publisher(PoseStamped, 'target/pose', 10)
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.on_image, 10)
        self.get_logger().info(
            f'target_detector 시작 (ID {self.target_id}, {self.marker_len} m, '
            f'카메라 오프셋 x={self.off_x}, y={self.off_y})')

    def on_info(self, msg):
        # 카메라 보정값은 한 번만 받으면 됨
        if self.K is None:
            self.K = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.array(msg.d, dtype=np.float64)

    def on_image(self, msg):
        if self.K is None:
            return
        gray = cv2.cvtColor(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), cv2.COLOR_BGR2GRAY)

        # 1. 마커 찾기: 모서리 픽셀 좌표와 ID
        if self.detector:
            corners, ids, _ = self.detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        if ids is None:
            return

        for c, i in zip(corners, ids.flatten()):
            if i != self.target_id:
                continue   # 다른 ID는 무시 (ID 1 데모)
            # 2. PnP: 픽셀 모서리 4개 + 실제 크기 → 카메라 기준 3D 위치
            ok, rvec, tvec = cv2.solvePnP(self.obj_pts, c.reshape(4, 2), self.K, self.D,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                return
            cx, _, cz = tvec.flatten()   # 카메라 좌표: x 오른쪽, z 앞

            # 3. 로봇 좌표로 변환: x 앞, y 왼쪽
            # [PR7] 카메라가 로봇 중심에서 떨어진 만큼 더해 줘야 진짜 base_link 기준이 됨
            out = PoseStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = 'base_link'
            out.pose.position.x = float(cz) + self.off_x
            out.pose.position.y = float(-cx) + self.off_y
            out.pose.orientation.w = 1.0
            self.pub.publish(out)
            return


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