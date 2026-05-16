from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'jetson_ai_nav_robot'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'numpy', 'opencv-python', 'pyserial'],
    zip_safe=True,
    maintainer='Robotics Developer',
    maintainer_email='robotics@example.com',
    description='Jetson Orin Nano AI perception and navigation robot stack.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_node = jetson_ai_nav_robot.camera_node:main',
            'yolo_detection_node = jetson_ai_nav_robot.yolo_detection_node:main',
            'target_tracking_node = jetson_ai_nav_robot.target_tracking_node:main',
            'navigation_node = jetson_ai_nav_robot.navigation_node:main',
            'serial_bridge_node = jetson_ai_nav_robot.serial_bridge_node:main',
            'safety_supervisor_node = jetson_ai_nav_robot.safety_supervisor_node:main',
            'performance_logger_node = jetson_ai_nav_robot.performance_logger_node:main',
        ],
    },
)
