from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'cart_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='com',
    maintainer_email='com@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'target_detector = cart_core.target_detector:main',
            'item_server = cart_core.item_server:main',
            'follow_controller = cart_core.follow_controller:main',
            'cart_manager = cart_core.cart_manager:main',
        ],
    },
)
