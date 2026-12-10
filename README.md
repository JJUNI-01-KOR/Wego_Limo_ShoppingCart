# Wego LIMO 쇼핑 도우미 카트

WeGo LIMO가 사용자를 따라다니며 장보기를 돕는 쇼핑 카트 프로토타입 (ROS2 Humble).

## 패키지
| 패키지 | 내용 |
|---|---|
| cart_interfaces | SetMode 서비스 정의 |
| cart_core | target_detector, follow_controller, cart_manager, item_server 노드 |
| cart_bringup | 전체 실행 launch 파일 |

## 빌드와 실행
cd ~/cart_ws && colcon build && source install/setup.bash
ros2 launch cart_bringup cart.launch.py