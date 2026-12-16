from setuptools import setup

package_name = 'auv_comms'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Developer',
    maintainer_email='yasao@todo.todo',
    description='Jetson <-> Ground Station communication bridge and wire protocol',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'comms_bridge_node = auv_comms.comms_bridge_node:main',
        ],
    },
)
