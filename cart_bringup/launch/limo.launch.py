import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    mux_cfg = os.path.join(get_package_share_directory('cart_bringup'),
                           'config', 'twist_mux.yaml')
    return LaunchDescription([
        Node(package='cart_core', executable='target_detector', output='screen'),
        Node(package='cart_core', executable='follow_controller', output='screen'),
        Node(package='cart_core', executable='cart_manager', output='screen'),
        Node(package='cart_core', executable='item_server', output='screen'),
        Node(package='twist_mux', executable='twist_mux', output='screen',
             parameters=[mux_cfg],
             remappings=[('cmd_vel_out', 'cmd_vel')]),   # 최종 출력 → LIMO 바퀴
    ])