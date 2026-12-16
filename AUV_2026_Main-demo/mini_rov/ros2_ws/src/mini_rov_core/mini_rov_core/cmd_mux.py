#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

class CmdMuxNode(Node):
    def __init__(self):
        super().__init__('mini_rov_cmd_mux')
        self.get_logger().info("Mini ROV Command Multiplexer initialized.")
        
        # Subscriptions
        self.joy_sub = self.create_subscription(Twist, '/mini_rov/cmd_vel_joy', self.joy_callback, 10)
        self.pid_sub = self.create_subscription(Twist, '/mini_rov/cmd_vel_pid', self.pid_callback, 10)
        
        # Publisher to the main cmd_vel that the allocator reads
        self.cmd_pub = self.create_publisher(Twist, '/mini_rov/cmd_vel', 10)
        
        # State
        self.latest_joy = Twist()
        self.latest_pid = Twist()
        
        # Timer (Publish merged commands at 50Hz)
        self.timer = self.create_timer(0.02, self.timer_callback)
        
    def joy_callback(self, msg):
        self.latest_joy = msg
        
    def pid_callback(self, msg):
        self.latest_pid = msg
        
    def timer_callback(self):
        merged_msg = Twist()
        
        # Joystick controls Surge (X), Sway (Y), Heave (Z), and Yaw (Angular Z)
        merged_msg.linear.x = self.latest_joy.linear.x
        merged_msg.linear.y = self.latest_joy.linear.y
        merged_msg.linear.z = self.latest_joy.linear.z
        merged_msg.angular.z = self.latest_joy.angular.z
        
        # PID controls auto-leveling Roll (Angular X) and Pitch (Angular Y)
        merged_msg.angular.x = self.latest_pid.angular.x
        merged_msg.angular.y = self.latest_pid.angular.y
        
        self.cmd_pub.publish(merged_msg)

def main(args=None):
    rclpy.init(args=args)
    node = CmdMuxNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
