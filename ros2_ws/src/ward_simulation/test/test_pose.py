import math
import os
import tkinter as tk
import unittest
from unittest.mock import Mock, patch

from builtin_interfaces.msg import Time
from ward_simulation.pose_panel import Panel


@unittest.skipUnless(os.environ.get('DISPLAY'), 'Requires a graphical display')
class PanelTest(unittest.TestCase):
    @patch('ward_simulation.pose_panel.rclpy.ok', return_value=True)
    def test_pose(self, _):
        root = tk.Tk()
        self.addCleanup(root.destroy)
        root.withdraw()
        node = Mock()
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        panel = Panel(root, node)
        publish = node.create_publisher.return_value.publish
        self.assertEqual(list(publish.call_args.args[0].position), [0, 0])
        panel.angles[0].set(90)
        panel.angles[1].set(-15)
        panel.publish()
        msg = publish.call_args.args[0]
        self.assertEqual(msg.name, ['preview_yaw', 'preview_tilt'])
        self.assertAlmostEqual(msg.position[0], math.pi / 2)
        self.assertAlmostEqual(msg.position[1], -math.pi / 12)
        panel.pause.set(True)
        panel.freeze()
        for child in panel.body.winfo_children():
            if isinstance(child, tk.Scale):
                self.assertEqual(child.cget('state'), 'disabled')
        panel.pause.set(False)
        panel.freeze()
        panel.reset()
        panel.publish()
        self.assertEqual(list(publish.call_args.args[0].position), [0, 0])
