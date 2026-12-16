import sys
import math
from unittest.mock import MagicMock

print("Initializing mock ROS 2 environment...")

# 1. Create mock classes for ROS parameters, messages, and nodes
class MockParameter:
    def __init__(self, name, value):
        self.name = name
        self.value = value

class MockNode:
    def __init__(self, node_name):
        self.node_name = node_name
        self.parameters = {}
        
    def declare_parameter(self, name, default_value):
        self.parameters[name] = MockParameter(name, default_value)
        return self.parameters[name]
        
    def get_parameter(self, name):
        if name not in self.parameters:
            raise KeyError(f"Parameter '{name}' was not declared!")
        return self.parameters[name]
        
    def create_subscription(self, msg_type, topic, callback, qos):
        return MagicMock()
        
    def create_publisher(self, msg_type, topic, qos):
        return MagicMock()
        
    def get_clock(self):
        clock = MagicMock()
        clock.now = lambda: MagicMock()
        return clock
        
    def get_logger(self):
        logger = MagicMock()
        logger.info = lambda msg: print(f"[Node Log] {msg}")
        logger.warn = lambda msg: print(f"[Node Warning] {msg}")
        logger.error = lambda msg: print(f"[Node Error] {msg}")
        return logger

# Register mock rclpy package in python sys.modules
class MockRclpy:
    Node = MockNode
    
sys.modules['rclpy'] = MockRclpy
sys.modules['rclpy.node'] = MockRclpy

# Create mock message classes
class MockForce:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z

class MockTorque:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z

class MockWrench:
    def __init__(self, fx=0.0, fy=0.0, fz=0.0, tx=0.0, ty=0.0, tz=0.0):
        self.force = MockForce(fx, fy, fz)
        self.torque = MockTorque(tx, ty, tz)

class MockFloat64:
    def __init__(self, data=0.0):
        self.data = data

class MockFloat64MultiArray:
    def __init__(self, data=None):
        self.data = data or []

# Inject mock messages into sys.modules
geom_msg = MagicMock()
geom_msg.Wrench = MockWrench
sys.modules['geometry_msgs.msg'] = geom_msg

std_msg = MagicMock()
std_msg.Float64 = MockFloat64
std_msg.Float64MultiArray = MockFloat64MultiArray
sys.modules['std_msgs.msg'] = std_msg

nav_msg = MagicMock()
sys.modules['nav_msgs.msg'] = nav_msg

sensor_msg = MagicMock()
sys.modules['sensor_msgs.msg'] = sensor_msg

# 2. Add ros2_ws/src/auv_core/ to Python path so we can import the nodes
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'ros2_ws', 'src', 'auv_core')))

try:
    import numpy as np
except ImportError:
    print("\n[Error] Numpy library is required to run this test locally.")
    print("Please install it on Windows using: pip install numpy\n")
    sys.exit(1)

# Import our nodes
from auv_core.waypoint_tracker_node import PIDController, WaypointTrackerNode
from auv_core.thruster_allocator_node import ThrusterAllocatorNode

print("Mock environment successfully created and files imported!\n")

def test_pid_controller():
    print("=== TESTING PID CONTROLLER ===")
    # Instantiate a PID controller with Kp=10.0, Ki=0.5, Kd=2.0
    pid = PIDController(kp=10.0, ki=0.5, kd=2.0, max_out=40.0, min_out=-40.0, feed_forward=-5.0)
    
    # Simulate a target depth of 5.0 meters, starting from 0.0 meters over 5 steps of 0.1s dt
    current_depth = 0.0
    target_depth = 5.0
    dt = 0.1
    
    print(f"Target Depth: {target_depth}m, Initial Depth: {current_depth}m")
    for step in range(1, 6):
        error = target_depth - current_depth
        # Compute control output (buoyancy force/thrust command)
        output = pid.compute(error, dt)
        
        # Simulate simple plant dynamics (depth increases proportionally to force)
        current_depth += output * 0.02
        print(f"  Step {step}: Error = {error:.2f}m -> Control Output = {output:.2f} N -> New Depth = {current_depth:.2f}m")
    print("PID Controller test complete.\n")

def test_thruster_allocator():
    print("=== TESTING THRUSTER ALLOCATOR ===")
    # Initialize the allocator node (it will print initialization info)
    allocator = ThrusterAllocatorNode()
    
    # 1. Let's test allocating a force of 15 Newtons forward (+X force)
    print("\nCase 1: Requesting 15 Newtons Forward Force (+X)...")
    wrench_msg = MockWrench(fx=15.0, fy=0.0, fz=0.0, tx=0.0, ty=0.0, tz=0.0)
    
    # Intercept publisher to read published commands
    allocated_commands = None
    def mock_publish(msg):
        nonlocal allocated_commands
        allocated_commands = msg.data
    
    allocator.thruster_pub.publish = mock_publish
    allocator.wrench_callback(wrench_msg)
    
    print("Motor Commands (0 to 5) resulting from +15N Forward Wrench:")
    for idx, cmd in enumerate(allocated_commands):
        print(f"  Motor {idx}: {cmd:.4f}")
        
    # 2. Let's test allocating yaw torque (+5 N*m) and depth force (+10 N) together
    print("\nCase 2: Requesting 10 Newtons Depth (+Z) and 5 N*m Yaw (+Yaw) Moment...")
    wrench_msg = MockWrench(fx=0.0, fy=0.0, fz=10.0, tx=0.0, ty=0.0, tz=5.0)
    allocator.wrench_callback(wrench_msg)
    
    print("Motor Commands (0 to 5) resulting from +10N Z and +5N*m Yaw Wrench:")
    for idx, cmd in enumerate(allocated_commands):
        print(f"  Motor {idx}: {cmd:.4f}")
        
    print("Thruster Allocator test complete.\n")

if __name__ == '__main__':
    test_pid_controller()
    test_thruster_allocator()
