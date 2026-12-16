from setuptools import find_packages, setup

package_name = 'mini_rov_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Huma AUV',
    maintainer_email='auvhuma@gmail.com',
    description='H.264 RTP camera streaming supervisor for the Mini ROV',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_streamer_node = mini_rov_camera.camera_streamer_node:main',
        ],
    },
)
