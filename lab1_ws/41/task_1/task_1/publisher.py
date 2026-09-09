import rclpy
from rclpy.node import Node 

from std_msgs.msg import Float32

class ActiveTimePublisher(Node):

    def __init__(self):
        super().__init__('active_time_publisher') # initializing object as ROS 2 node
        self.publisher_ = self.create_publisher(Float32, 'my_first_topic', 10) # creates publisher for this node
        timer_period = 0.1 # 10Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.initial_time = self.get_clock().now()

    
    def timer_callback(self):
        current_time = self.get_clock().now()
        active_length = current_time - self.initial_time # amount of time since the node has been active
        active_seconds = active_length.nanoseconds / 1e9 
        msg = Float32()
        msg.data = active_seconds
        self.publisher_.publish(msg) # publishing active length in seconds
        self.get_logger().info(f'Active Seconds: {active_seconds:.2f} s') # logging messages to the terminal

def main(args=None):
    rclpy.init(args=args) # initializes ROS 2

    active_time_publisher = ActiveTimePublisher() # creating an instance of the class

    rclpy.spin(active_time_publisher) # keeps the node alive

    active_time_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

