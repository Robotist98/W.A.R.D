from .bounding_boxes import overlay_is_current
import cv2
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

import rclpy
from rclpy.executors import ExternalShutdownException


class Visualisation(Node):
    def __init__(self):
        super().__init__('visualisation')
        self.display = self.declare_parameter('display', False).value
        self.bridge = CvBridge()
        self.preview = self.create_publisher(Image, 'monitor/preview', 1)
        self.create_subscription(Image, 'camera/image_raw', self.show, qos_profile_sensor_data)
        self.create_subscription(Image, 'perception/annotated', self.show_annotated,
                                 qos_profile_sensor_data)
        self.last_overlay = None

    def show_annotated(self, msg):
        self.last_overlay = self.get_clock().now()
        self.render(msg)

    def show(self, msg):
        if not overlay_is_current(self.last_overlay, self.get_clock().now()):
            self.render(msg)

    def render(self, msg):
        self.preview.publish(msg)
        if self.display:
            cv2.imshow('W.A.R.D Monitor', self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
            cv2.waitKey(1)

    def destroy_node(self):
        if self.display:
            cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Visualisation()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
