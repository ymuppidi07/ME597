import rclpy
from rclpy.node import Node

from task_2_interfaces.msg import JointData

class DataPublisher(Node):

    def __init__(self):
        super().__init__('data_publisher')
        self.publisher_ = self.create_publisher(JointData, 'joint_topic', 10)
        timer_period = 1 #100 Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def timer_callback(self):
        msg = JointData()
        msg.center.x = 0.1
        msg.center.y = 0.2
        msg.center.z = 0.3
        msg.vel = 0.4
        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    data_publisher = DataPublisher()

    rclpy.spin(data_publisher)

    data_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()