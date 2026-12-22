import json
from .detector import load_detector
from pathlib import Path

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

import rclpy
from rclpy.executors import ExternalShutdownException


class Perception(Node):
    def __init__(self):
        super().__init__('perception')
        path = Path(self.declare_parameter('model_path', '').value).expanduser()
        self.model = load_detector(path)
        self.options = dict(
            conf=self.declare_parameter('confidence', 0.3).value,
            iou=self.declare_parameter('iou', 0.45).value,
            imgsz=self.declare_parameter('image_size', 640).value,
            device=self.declare_parameter('device', 'cpu').value)
        self.bridge = CvBridge()
        self.images = self.create_publisher(Image, 'perception/annotated', 1)
        self.results = self.create_publisher(String, 'perception/detections', 5)
        self.create_subscription(Image, 'camera/image_raw', self.process, qos_profile_sensor_data)

    def process(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        result = self.model.predict(frame, verbose=False, **self.options)[0]
        stamp = msg.header.stamp
        data = dict(frame_id=msg.header.frame_id, sec=stamp.sec, nanosec=stamp.nanosec,
                    detections=result.summary())
        self.results.publish(String(data=json.dumps(data)))
        annotated = self.bridge.cv2_to_imgmsg(result.plot(), 'bgr8')
        annotated.header = msg.header
        self.images.publish(annotated)


def main():
    rclpy.init()
    node = None
    try:
        node = Perception()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
