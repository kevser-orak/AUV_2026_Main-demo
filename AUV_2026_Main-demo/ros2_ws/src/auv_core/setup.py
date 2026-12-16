from setuptools import setup
import os
from glob import glob

package_name = 'auv_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools', 'pyyaml'],
    zip_safe=True,
    maintainer='Developer',
    maintainer_email='yasao@todo.todo',
    description='AUV 2026 Core Software Package containing estimation, control, and mission planning',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'state_estimator_node = auv_core.state_estimator_node:main',
            'thruster_allocator_node = auv_core.thruster_allocator_node:main',
            'waypoint_tracker_node = auv_core.waypoint_tracker_node:main',
            'mission_planner_node = auv_core.mission_planner_node:main',
            'line_follower_mission_node = auv_core.line_follower_mission_node:main',
            'cmd_mux_node = auv_core.cmd_mux_node:main',
            'minirov_release_node = auv_core.minirov_release_node:main',
            'visual_servo_node = auv_core.visual_servo_node:main',
        ],
    },
)
