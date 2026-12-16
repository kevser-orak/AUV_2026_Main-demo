import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

class TestNode(Node):
    def __init__(self):
        super().__init__('test_node')
        self.pub = self.create_publisher(Float64MultiArray, 'test_topic', 10)
        self.timer = self.create_timer(1.0, self.timer_cb)

    def timer_cb(self):
        msg = Float64MultiArray()
        
        d1 = MultiArrayDimension()
        d1.label = "roll"
        d1.size = 1
        d1.stride = 3
        
        d2 = MultiArrayDimension()
        d2.label = "pitch"
        d2.size = 1
        d2.stride = 2
        
        d3 = MultiArrayDimension()
        d3.label = "yaw"
        d3.size = 1
        d3.stride = 1
        
        msg.layout.dim = [d1, d2, d3]
        msg.data = [1.0, 2.0, 3.0]
        self.pub.publish(msg)

def main():
    rclpy.init()
    node = TestNode()
    rclpy.spin_once(node, timeout_sec=2.0)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
