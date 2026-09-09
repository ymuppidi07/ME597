import rclpy #Python access to ROS2
from rclpy.node import Node 

from task_2_interfaces.srv import JointState

class DataService(Node):

    def __init__(self):
        super().__init__('data_service')
        self.service_ = self.create_service(JointState, 'joint_service', self.joint_callback)
    
    def joint_callback(self, request, response):
        total = request.x + request.y + request.z # adding up the three values
        response.valid = total >= 0 # checking if the values add up to be either zero/positive or negative

        return response # returns True or False back to the client


def main():
    rclpy.init()

    data_service = DataService()

    rclpy.spin(data_service) # waiting for client to send request

    rclpy.shutdown()


if __name__ == '__main__':
    main()