import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_lintasan_a'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aldi-faber',
    maintainer_email='aldifaber23@gmail.com',
    description='Simulasi Robot Lintasan A Gazebo Harmony ROS 2 Jazzy',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'track_publisher = robot_lintasan_a.track_publisher:main',
            'image_capture_node = robot_lintasan_a.image_capture_node:main',
            'color_detector = robot_lintasan_a.color_detector_node:main',
            'mission_node = robot_lintasan_a.mission_node:main',
            'rviz_visualizer = robot_lintasan_a.rviz_visualizer:main',
        ],
    },
)