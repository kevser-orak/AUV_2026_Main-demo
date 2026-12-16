import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class IMUPublisherNode(Node):
    def __init__(self):
        super().__init__('mini_rov_imu_publisher')
        self.publisher_ = self.create_publisher(Imu, '/mini_rov/imu', 10)
        # Read sensor at 100Hz
        self.timer = self.create_timer(0.01, self.timer_callback)
        self.get_logger().info("Mini ROV IMU Publisher initialized on Pi Zero.")

    def timer_callback(self):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'mini_rov_link'
        # TODO: Read from MPU sensor via I2C and populate message
        # self.publisher_.publish(msg)
        pass

def main(args=None):
    rclpy.init(args=args)
    node = IMUPublisherNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
