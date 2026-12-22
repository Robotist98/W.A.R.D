import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from ward_interfaces.msg import SystemStatus


class Simulation(Node):
    def __init__(self):
        super().__init__('simulation')
        self.joints = self.create_publisher(JointState, 'joint_states', 5)
        self.status = self.create_publisher(SystemStatus, 'hardware/status', 5)
        self.start = self.get_clock().now()
        self.create_timer(0.05, self.tick)

    def tick(self):
        now = self.get_clock().now()
        t = (now - self.start).nanoseconds / 1e9
        joint = JointState(name=['turntable', 'tilt'],
                           position=[0.6 * math.sin(t), 0.2 * math.sin(2 * t)])
        joint.header.stamp = now.to_msg()
        self.joints.publish(joint)
        status = SystemStatus(source='simulation')
        status.header = joint.header
        status.x.speed = round(60 * math.cos(t))
        status.y.speed = round(40 * math.cos(2 * t))
        self.status.publish(status)


def main():
    rclpy.init()
    node = None
    try:
        node = Simulation()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
