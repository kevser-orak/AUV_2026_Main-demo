"""
Shared test fixtures.

Puts the ROS package sources on sys.path so the control logic can be imported
and exercised directly, without a colcon build. The nodes are plain Python
inside `auv_core`, so importing them from source is exactly what runs on the
vehicle.
"""
import os
import sys

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
AUV_CORE_SRC = os.path.join(REPO_ROOT, 'ros2_ws', 'src', 'auv_core')

for path in (AUV_CORE_SRC,):
    if path not in sys.path:
        sys.path.insert(0, path)


@pytest.fixture(scope='session')
def ros():
    """Bring rclpy up once for the whole session and tear it down after."""
    rclpy = pytest.importorskip('rclpy')
    rclpy.init()
    yield rclpy
    rclpy.try_shutdown()
