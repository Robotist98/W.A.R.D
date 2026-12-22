from .camera_input import open_camera
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

import rclpy
from rclpy.executors import ExternalShutdownException


class Camera(Node):
    def __init__(self):
        super().__init__('camera')
        source = self.declare_parameter('source', '0').value
        self.frame_id = self.declare_parameter('frame_id', 'camera_optical_frame').value
        fps = self.declare_parameter('fps', 30.0).value
        if fps <= 0:
            raise ValueError('fps must be positive')
        decoder = self.declare_parameter('jetson_decoder', False).value
        self.capture = open_camera(source, decoder)
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, 'camera/image_raw', 1)
        self.timer = self.create_timer(1 / fps, self.publish_frame)

    def publish_frame(self):
        ok, frame = self.capture.read()
        if not ok:
            self.timer.cancel()
            self.get_logger().warning('End of video or capture lost. Restart to reconnect.')
            return
        message = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        self.publisher.publish(message)

    def destroy_node(self):
        self.capture.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Camera()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
