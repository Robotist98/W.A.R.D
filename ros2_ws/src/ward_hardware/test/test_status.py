import unittest
from ward_hardware.telemetry import decode


class StatusTest(unittest.TestCase):
    def test_status(self):
        frame = bytes.fromhex('02 06 00 00 08 00 00 00 ff fe 01 02 01 02 03 01')
        assert decode(frame) == dict(x_speed=-2, y_speed=258, power=1,
                                     x_mode=2, y_mode=3, y_homing=True)
        assert decode(bytes(16)) is None
        assert decode(frame[:4] + bytes(12)) is None


class HardwareTest(unittest.TestCase):
    def test_status_publication(self):
        from unittest.mock import Mock
        from builtin_interfaces.msg import Time
        from ward_hardware.hardware_node import Hardware

        node = Mock(interface='can0')
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=1)
        frame = bytes.fromhex('02 06 00 00 08 00 00 00 ff fe 01 02 01 02 03 01')
        node.bus.recv.side_effect = [frame, BlockingIOError()]
        Hardware.poll(node)
        node.publisher.publish.assert_called_once()
        msg = node.publisher.publish.call_args.args[0]
        self.assertEqual((msg.source, msg.header.stamp.sec), ('can0', 1))
        self.assertEqual((msg.x.speed, msg.y.speed), (-2, 258))
        self.assertEqual((msg.x.mode, msg.y.mode), (2, 3))
        self.assertTrue(msg.power and msg.y_homing)
        node.bus.send.assert_not_called()
