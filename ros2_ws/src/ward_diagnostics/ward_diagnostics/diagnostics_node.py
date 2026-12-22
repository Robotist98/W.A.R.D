import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

import rclpy
from rclpy.executors import ExternalShutdownException


from ward_interfaces.msg import SystemStatus


class Diagnostics(Node):
    def __init__(self):
        super().__init__('diagnostics')
        self.timeout = self.declare_parameter('stale_seconds', 1.0).value
        self.interface = self.declare_parameter('can_interface', '').value
        self.publisher = self.create_publisher(DiagnosticArray, 'diagnostics', 5)
        self.camera_time = self.can_time = None
        self.values = {}
        self.watch_camera = self.declare_parameter('watch_camera', True).value
        if self.watch_camera:
            self.create_subscription(Image, 'camera/image_raw', self.received, qos_profile_sensor_data)
        if self.interface:
            self.create_subscription(SystemStatus, 'hardware/status', self.receive_status, 5)
        self.create_timer(1.0, self.report)

    def received(self, msg):
        self.camera_time = time.monotonic()

    def receive_status(self, msg):
        if msg.source != self.interface:
            return
        self.can_time = time.monotonic()
        self.values = dict(x_speed=msg.x.speed, y_speed=msg.y.speed, power=msg.power,
                           x_mode=msg.x.mode, y_mode=msg.y.mode, y_homing=msg.y_homing)

        if self.interface != 'simulation':
            self.values.update(measured_positions='Unavailable in frame 0x602',
                               emergency_stop='Unavailable in frame 0x602',
                               firmware_faults='Unavailable in frame 0x602')

    def status(self, name, last, values):
        fresh = last is not None and time.monotonic() - last <= self.timeout
        return DiagnosticStatus(
            name='ward/' + name, hardware_id=name,
            level=DiagnosticStatus.OK if fresh else DiagnosticStatus.STALE,
            message='Receiving telemetry' if fresh else 'No recent data',
            values=[KeyValue(key=k, value=str(v)) for k, v in values.items()] if fresh else [])

    def report(self):
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.watch_camera:
            msg.status.append(self.status('camera', self.camera_time, {}))
        if self.interface:
            msg.status.append(self.status(self.interface, self.can_time, self.values))
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = Diagnostics()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
