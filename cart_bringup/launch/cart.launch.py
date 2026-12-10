from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    Nodes = ['target_detector', 'item_server', 'follow_controller', 'cart_manager']
    return LaunchDescription([
        Node(package='cart_core', executable = n, name = n, output = 'screen')
        for n in Nodes
    ])