import rclpy
from rclpy.node import Node 

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class PIDController(Node):

    def __init__(self):
        super().__init__('pid_subscriber') # initializing object as ROS 2 node

        self.targetDistance = 0.35
        self.prevError = 0.0
        self.prevTime = None
        self.integral = 0.0

        self.kp = 0.6
        self.ki = 0.0006
        self.kd = 0.2

        self.subscription_ = self.create_subscription(LaserScan, '/robot/scan', self.scan_callback, 10) # subscribes to the turtlebot for distance values from the LiDAR
        self.publisher = self.create_publisher(Twist, '/robot/cmd_vel', 10) # publishes velocity values to the turtlebot
    
    def scan_callback(self, msg): 
        distance = msg.ranges[270] # forward distance

        currentTime = self.get_clock().now().nanoseconds * 1e-9

        error = distance - self.targetDistance

        if self.prevTime is None:
            dt = 0.0
        else:
            dt = currentTime - self.prevTime

        p = self.kp * error # Proportion Term

        newIntegral = self.integral + (error * dt) # Integral Term

        maxIntegral = 0.02 / self.ki # ensures integral stays within 0.02
        newIntegral = max(-maxIntegral, min(maxIntegral, newIntegral))
        
        i = self.ki * newIntegral

        if dt > 0.0: # Derivative Term
            derivative = (error - self.prevError) / dt
        else:
            derivative = 0.0

        d = self.kd * derivative

        vel = p + i + d # turtlebot velocity 

        if -0.15 < vel < 0.15: # integral anti-windup -> integral only keeps accumulating if the PID output isn't hitting the velocity limits
            self.integral = newIntegral


        if vel > 0.15: # ensures that the velocity stays within 0.15 and -0.15 m/s
            vel = 0.15
        elif vel < -0.15:
            vel = -0.15

        cmd = Twist()
        cmd.linear.x = vel

        self.publisher.publish(cmd)
        
        self.prevError = error # saving values for the next callback
        self.prevTime = currentTime

        self.get_logger().info(
            f'Forward Distance: {distance:.4f} m | '
            f'Error: {error:.4f} | '
            f'P: {p:.4f} | '
            f'I: {i:.4f} | '
            f'D: {d:.4f} | '
            f'Velocity: {vel:.4f} m/s'
        )

def main(args=None):
    rclpy.init(args=args) # initializes ROS 2

    pid_controller = PIDController() # creating an instance of the class

    rclpy.spin(pid_controller) # keeps the node alive

    pid_controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()