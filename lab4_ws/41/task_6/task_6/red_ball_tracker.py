
import cmd

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import time

class RedBallTracker(Node):
    def __init__(self):
        super().__init__('red_ball_tracker')

        self.subscription = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.velocity_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.bridge = CvBridge()

        self.targetSize = 0.22

        # Linear PID gains
        self.kp_linear = 0.6
        self.ki_linear = 0.10
        self.kd_linear = 0.14

        # Angular PID gains
        self.kp_angular = 1.0
        self.ki_angular = 0.05
        self.kd_angular = 0.1

        self.prevLinearError = 0.0
        self.prevAngularError = 0.0
        self.linearIntegral = 0.0
        self.angularIntegral = 0.0
        self.prevTime = None
        self.maxLinearVel = 0.15
        self.maxAngularVel = 0.8

        self.lastImageTime = time.monotonic()
        self.lastTurnDirection = 1.0

        self.stop_timer = self.create_timer(0.2, self.check_camera)

    def image_callback(self, msg):
        self.lastImageTime = time.monotonic()
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        height, width = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Define red color ranges and create mask
        lower_red1 = (0, 100, 100)
        upper_red1 = (10, 255, 255)
        lower_red2 = (170, 100, 100)
        upper_red2 = (179, 255, 255)

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        red_mask = mask1 | mask2

        # Find red contours
        contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best_contour = None

        for contour in contours:
            area = cv2.contourArea(contour)
            if area < 150:
                continue

            perimeter = cv2.arcLength(contour, True)
            if perimeter == 0:
                continue

            circularity = 4 * 3.14159 * area / (perimeter ** 2)

            if circularity < 0.65:
                continue

            if best_contour is None or area > cv2.contourArea(best_contour):
                best_contour = contour
                
        cmd = Twist()

        if best_contour is not None:
            x, y, w, h = cv2.boundingRect(best_contour)
            M = cv2.moments(best_contour)

            if M['m00'] != 0:
                center_x = M['m10'] / M['m00']
                center_y = M['m01'] / M['m00']

                # Calculate linear and angular errors
                ballSize = max(w, h) / width
                linearError = self.targetSize - ballSize
                angularError = (center_x - width / 2) / (width / 2)

                # Remember the direction of the ball
                if angularError > 0.1:
                    self.lastTurnDirection = -1.0
                elif angularError < -0.1:
                    self.lastTurnDirection = 1.0

                # Calculate time between frames
                currentTime = time.monotonic()
                if self.prevTime is None:
                    dt = 0.0
                else:
                    dt = currentTime - self.prevTime

                # Linear PID controller
                p_linear = self.kp_linear * linearError
                newLinearIntegral = self.linearIntegral + linearError * dt
                maxLinearIntegral = 0.02 / self.ki_linear
                newLinearIntegral = max(-maxLinearIntegral, min(maxLinearIntegral, newLinearIntegral))
                i_linear = self.ki_linear * newLinearIntegral

                if dt > 0.0:
                    linearDerivative = (linearError - self.prevLinearError) / dt
                else:
                    linearDerivative = 0.0

                d_linear = self.kd_linear * linearDerivative
                linearVel = p_linear + i_linear + d_linear

                # Integral anti-windup
                if -self.maxLinearVel < linearVel < self.maxLinearVel:
                    self.linearIntegral = newLinearIntegral

                linearVel = max(-self.maxLinearVel, min(self.maxLinearVel, linearVel))

                # Angular PID controller
                p_angular = self.kp_angular * angularError
                newAngularIntegral = self.angularIntegral + angularError * dt
                maxAngularIntegral = 0.1 / self.ki_angular
                newAngularIntegral = max(-maxAngularIntegral, min(maxAngularIntegral, newAngularIntegral))
                i_angular = self.ki_angular * newAngularIntegral

                if dt > 0.0:
                    angularDerivative = (angularError - self.prevAngularError) / dt
                else:
                    angularDerivative = 0.0

                d_angular = self.kd_angular * angularDerivative
                angularVel = -(p_angular + i_angular + d_angular)

                # Integral anti-windup
                if -self.maxAngularVel < angularVel < self.maxAngularVel:
                    self.angularIntegral = newAngularIntegral

                angularVel = max(-self.maxAngularVel, min(self.maxAngularVel, angularVel))

                # Rotate in place when the ball is far from the center
                if abs(angularError) > 0.3:
                    linearVel = 0.0

                # Set velocity commands
                cmd.linear.x = float(linearVel)
                cmd.angular.z = float(angularVel)

                self.prevLinearError = linearError
                self.prevAngularError = angularError
                self.prevTime = currentTime

                # Draw bounding box and centroid
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
                cv2.circle(frame, (int(center_x), int(center_y)), 4, (255, 0, 0), -1)

                # Display coordinates and velocities on video
                cv2.putText(frame, f'Center: ({int(center_x)}, {int(center_y)})', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                cv2.putText(frame, f'Linear: {linearVel:.3f} Angular: {angularVel:.3f}', (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                print(f'Ball Center: ({int(center_x)}, {int(center_y)}) | Linear Error: {linearError:.3f} | Angular Error: {angularError:.3f} | Linear Vel: {linearVel:.3f} | Angular Vel: {angularVel:.3f}')
            else:
                self.reset_pid()
        else:
            # Rotate to search for the ball when it is not visible
            self.reset_pid()
            cmd.linear.x = 0.0
            cmd.angular.z = 0.4 * self.lastTurnDirection

             # Stop robot when ball is not visible
            #self.reset_pid()
            #cmd.linear.x = 0.0
            #cmd.angular.z = 0.0

        self.velocity_publisher.publish(cmd)

        #cv2.imshow('Red Ball Tracker', frame)
        #cv2.imshow('Red Mask', red_mask)
        #cv2.waitKey(1)

    def reset_pid(self):
        self.prevLinearError = 0.0
        self.prevAngularError = 0.0
        self.linearIntegral = 0.0
        self.angularIntegral = 0.0
        self.prevTime = None

    def check_camera(self):
        # Stop robot if camera stops publishing images
        if time.monotonic() - self.lastImageTime > 1.0:
            self.velocity_publisher.publish(Twist())
            self.reset_pid()

def main(args=None):
    rclpy.init(args=args)
    node = RedBallTracker()
    rclpy.spin(node)
    cv2.destroyAllWindows()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

if __name__ == '__main__':
    main()