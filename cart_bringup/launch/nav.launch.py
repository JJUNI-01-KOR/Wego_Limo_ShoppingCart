import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap


def generate_launch_description():
    cart_dir = get_package_share_directory('cart_bringup')
    nav2_dir = get_package_share_directory('nav2_bringup')

    # 우리 지도와 (제조사 값을 복사한) Nav2 설정
    map_file = os.path.join(cart_dir, 'maps', 'store.yaml')
    params = os.path.join(cart_dir, 'config', 'nav2_params.yaml')

    return LaunchDescription([
        GroupAction([
            # Nav2가 내는 속도를 cmd_vel_nav로 → twist_mux 우선순위 20
            SetRemap(src='cmd_vel', dst='cmd_vel_nav'),

            # AMCL + map_server: 지도 위에서 내 위치 찾기
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_dir, 'launch', 'localization_launch.py')),
                launch_arguments={'map': map_file, 'params_file': params}.items()),

            # planner + controller: 경로 계획과 주행
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_dir, 'launch', 'navigation_launch.py')),
                launch_arguments={'params_file': params}.items()),
        ]),
    ])