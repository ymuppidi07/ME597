
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os
from ament_index_python.packages import get_package_share_directory


class ImagePublisher(Node):
    def __init__(self):
        super().__init__('image_publisher')

        # Create publisher for video frames
        self.publisher_ = self.create_publisher(Image, '/video_data', 10)

        # Initialize cv_bridge
        self.bridge = CvBridge()

        # Open the video file
        package_path = get_package_share_directory('task_5')
        video_path = os.path.join(package_path, 'resource', 'lab4_video.avi')
        self.cap = cv2.VideoCapture(video_path)

        if not self.cap.isOpened():
            self.get_logger().error('Could not open video file')
            raise RuntimeError('Could not open video file')

        # Set publishing rate based on video FPS
        fps = self.cap.get(cv2.CAP_PROP_FPS)

        self.timer = self.create_timer(1.0 / fps, self.publish_frame)

    def publish_frame(self):
        # Read one frame from the video
        ret, frame = self.cap.read()

        if ret:
            # Convert OpenCV frame to ROS Image message
            msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')

            # Publish image
            self.publisher_.publish(msg)

        else:
            self.get_logger().info('Video finished')
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)

    node = ImagePublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.cap.release()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
