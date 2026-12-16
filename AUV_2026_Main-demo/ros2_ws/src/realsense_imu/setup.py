from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'realsense_imu'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Ament index
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        # Package manifest
        ('share/' + package_name, ['package.xml']),
        # Launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        # Config / parameter files
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=[
        'setuptools',
        'pyrealsense2',
        'numpy',
    ],
    zip_safe=True,
    maintainer='alper',
    maintainer_email='alperxyarsln@gmail.com',
    description='RealSense D435i IMU driver node — publishes raw IMU data on ROS 2.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'realsense_camera_node = realsense_imu.realsense_camera_node:main',
        ],
    },
)
