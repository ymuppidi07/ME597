
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import BoundingBox2D
from cv_bridge import CvBridge
import cv2


class ObjectDetector(Node):
    def __init__(self):
        super().__init__('object_detector')

        # Subscribe to video frames
        self.subscription = self.create_subscription(Image, '/video_data', self.image_callback, 10)

        # Publisher for bounding box data
        self.bbox_publisher = self.create_publisher(BoundingBox2D, '/bbox', 10)

        self.bridge = CvBridge()

        # Store previous position to track the triangle
        self.previous_center = None
        self.missing_frames = 0
        self.previous_box = None
        self.tracking = False

    def image_callback(self, msg):
        # Convert ROS image to OpenCV format
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Convert BGR image to HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Define red color ranges in HSV
        lower_red1 = (0, 100, 100)
        upper_red1 = (10, 255, 255)

        lower_red2 = (170, 100, 100)
        upper_red2 = (179, 255, 255)

        # Create masks for red pixels
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)

        # Combine both red masks
        red_mask = mask1 | mask2

        # Find contours of red objects
        contours, _ = cv2.findContours(red_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_contour = None
        min_distance = float('inf')

        height, width = frame.shape[:2]

        for contour in contours:
            area = cv2.contourArea(contour)

            # Ignore small red objects
            if area < 100:
                continue

            x, y, w, h = cv2.boundingRect(contour)
            center_x = x + w / 2
            center_y = y + h / 2

            if not self.tracking:
                # Only identify reasonably large triangular objects
                perimeter = cv2.arcLength(contour, True)
                approx = cv2.approxPolyDP(contour, 0.04 * perimeter, True)

                if len(approx) == 3 and area > 2000:
                    if best_contour is None or area > cv2.contourArea(best_contour):
                        best_contour = contour

            else:
                # Find the object closest to the previous triangle
                distance = ((center_x - self.previous_center[0])**2 + (center_y - self.previous_center[1])**2)**0.5

                old_x, old_y, old_w, old_h = self.previous_box

                # Check if the previous triangle was near an edge
                near_edge = (old_x <= 5 or old_y <= 5 or old_x + old_w >= width - 5 or old_y + old_h >= height - 5)

                # If the triangle was at the edge, only track
                # objects near the edge
                if near_edge:
                    if not (x <= 10 or y <= 10 or x + w >= width - 10 or y + h >= height - 10):
                        continue

                # Only select objects near the previous position
                if distance < 80 and distance < min_distance:
                    min_distance = distance
                    best_contour = contour

        # Update tracking status
        if best_contour is None:
            self.missing_frames += 1

            if self.missing_frames > 3:
                self.tracking = False
                self.previous_center = None
                self.previous_box = None

        else:
            self.missing_frames = 0
            self.tracking = True

            # Calculate bounding box
            x, y, w, h = cv2.boundingRect(best_contour)

            # Calculate centroid using image moments
            M = cv2.moments(best_contour)

            if M['m00'] != 0:
                center_x = int(M['m10'] / M['m00'])
                center_y = int(M['m01'] / M['m00'])

                # Save current position for tracking
                self.previous_center = (x + w / 2, y + h / 2)
                self.previous_box = (x, y, w, h)

                # Print position and size
                print(f'Centroid: ({center_x}, {center_y})')
                print(f'Width: {w}, Height: {h}')

                # Draw bounding box
                cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)

                # Display centroid coordinates and dimensions
                cv2.putText(frame, f'Centroid: ({center_x}, {center_y})', (x, max(y - 25, 15)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                cv2.putText(frame, f'Width: {w}, Height: {h}', (x, max(y - 5, 35)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                # Publish bounding box data
                bbox = BoundingBox2D()
                bbox.center.position.x = float(x + w / 2)
                bbox.center.position.y = float(y + h / 2)
                bbox.center.theta = 0.0
                bbox.size_x = float(w)
                bbox.size_y = float(h)

                self.bbox_publisher.publish(bbox)

        # Display original video and red mask
        cv2.imshow('Original Video', frame)
        cv2.imshow('Red Mask', red_mask)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ObjectDetector()

    rclpy.spin(node)

    cv2.destroyAllWindows()
    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
