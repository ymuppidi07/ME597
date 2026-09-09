import rclpy
from rclpy.node import Node 

from task_2_interfaces.msg import JointData

class DataSubscriber(Node):

    def __init__(self):
        super().__init__('data_subscriber') # initializing object as ROS 2 node
        self.subscription_ = self.create_subscription(JointData, 'joint_topic', self.listener_callback, 10) # creates subscriber for this node

    
    def listener_callback(self, msg): # logging subscriber data
        self.get_logger().info(f'Center: ({msg.center.x:.2f}, {msg.center.y:.2f}, {msg.center.z:.2f}), Velocity: {msg.vel:.2f}')

def main(args=None):
    rclpy.init(args=args) # initializes ROS 2

    data_subscriber = DataSubscriber() # creating an instance of the class

    rclpy.spin(data_subscriber) # keeps the node alive

    data_subscriber.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
