import sys
from task_2_interfaces.srv import JointState
import rclpy
from rclpy.node import Node


class DataClient(Node):

    def __init__(self):
        super().__init__('data_client')
        self.client = self.create_client(JointState, 'joint_service') # communicating with the service via joint_service
        while not self.client.wait_for_service(timeout_sec=1.0): # checks whether joint_service exists every minute
            self.get_logger().info('joint_service not available, waiting again...') #if you start the client before the service, this error message will appear
        self.request = JointState.Request() #creates an empty request object

    def send_request(self, x, y, z):
        self.request.x = x
        self.request.y = y
        self.request.z = z
        return self.client.call_async(self.request) # sends request to the server (async means that the request is sent without forcing Python to block immediately on that line)


def main():
    rclpy.init()

    data_client = DataClient()
    future = data_client.send_request(float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])) # lets Python read values typed into the terminal (strings -> floats)
    rclpy.spin_until_future_complete(data_client, future) # keeps the node running until the response arrives
    response = future.result()
    data_client.get_logger().info(
        f'Valid: {response.valid}'
    )

    data_client.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()