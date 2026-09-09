import rclpy
from rclpy.node import Node 

from std_msgs.msg import Float32

class ActiveTimeSubscriber(Node):

    def __init__(self):
        super().__init__('active_time_subscriber') # initializing object as ROS 2 node
        self.subscription_ = self.create_subscription(Float32, 'my_first_topic', self.listener_callback, 10) # creates subscriber for this node

    
    def listener_callback(self, msg):
        original_value = msg.data #original value from the publisher 
        doubled_value = 2 * original_value #doubling the original value
        self.get_logger().info(f'The original value is {original_value:.2f} s and the doubled value is {doubled_value:.2f} s') # logging subscriber data

def main(args=None):
    rclpy.init(args=args) # initializes ROS 2

    active_time_subscriber = ActiveTimeSubscriber() # creating an instance of the class

    rclpy.spin(active_time_subscriber) # keeps the node alive

    active_time_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

