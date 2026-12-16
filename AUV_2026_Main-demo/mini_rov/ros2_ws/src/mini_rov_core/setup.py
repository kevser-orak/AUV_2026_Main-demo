from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'mini_rov_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Core ROS 2 package for the Raspberry Pi Zero Mini ROV',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'thruster_allocator = mini_rov_core.thruster_allocator:main',
            'pid_controller = mini_rov_core.pid_controller:main',
            'imu_publisher = mini_rov_core.imu_publisher:main',
            'cmd_mux = mini_rov_core.cmd_mux:main',
        ],
    },
)
