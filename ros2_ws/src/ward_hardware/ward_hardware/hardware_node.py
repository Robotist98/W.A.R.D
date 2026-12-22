import socket
import struct

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from ward_interfaces.msg import SystemStatus

from .telemetry import decode


class Hardware(Node):
    def __init__(self):
        super().__init__('hardware')
        self.interface = self.declare_parameter('can_interface', 'can0').value
        if not self.interface:
            raise ValueError('Choose a SocketCAN interface')
        self.publisher = self.create_publisher(SystemStatus, 'hardware/status', 5)
        self.bus = None
        self.create_timer(0.05, self.poll)

    def poll(self):
        try:
            if self.bus is None:
                self.bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                    struct.pack('=II', 0x602, 0xC00007FF))
                self.bus.bind((self.interface,))
                self.bus.setblocking(False)
            for _ in range(32):
                values = decode(self.bus.recv(16))
                if values is not None:
                    msg = SystemStatus(source=self.interface, power=bool(values['power']),
                                       y_homing=values['y_homing'])
                    msg.header.stamp = self.get_clock().now().to_msg()
                    for axis, key in ((msg.x, 'x'), (msg.y, 'y')):
                        axis.speed = values[key + '_speed']
                        axis.mode = values[key + '_mode']
                    self.publisher.publish(msg)
        except BlockingIOError:
            pass
        except OSError as exc:
            if self.bus is not None:
                self.bus.close()
                self.bus = None
            self.get_logger().warning(str(exc), throttle_duration_sec=5.0)

    def destroy_node(self):
        if self.bus is not None:
            self.bus.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Hardware()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
