"""Local visual pose editor. Only publishes synthetic JointState messages."""
import math
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class Panel:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.publisher = node.create_publisher(JointState, 'joint_states', 1)
        root.title('W.A.R.D  |  CAD preview')
        body = ttk.Frame(root, padding=18)
        body.pack(fill='both', expand=True)
        ttk.Label(body, text='Virtual pose', font=('Sans', 16, 'bold')).pack(anchor='w')
        ttk.Label(body, text='Visual inspection only  •  No hardware connection').pack(anchor='w')
        self.angles = []
        for name, limit in [('Yaw', 180), ('Tilt', 30)]:
            angle = tk.DoubleVar(root, value=0)
            self.angles.append(angle)
            tk.Scale(body, label=name + ' (degrees)', variable=angle, resolution=1,
                     from_=-limit, to=limit, orient='horizontal', length=340,
                     highlightthickness=0).pack(fill='x', pady=6)
        ttk.Button(body, text='Reset pose', command=self.reset).pack(fill='x')
        self.pause = tk.BooleanVar(root, value=False)
        ttk.Checkbutton(body, text='Freeze preview', variable=self.pause,
                        command=self.freeze).pack(anchor='w', pady=8)
        self.body = body
        self.publish()

    def freeze(self):
        for widget in self.body.winfo_children():
            if isinstance(widget, (tk.Scale, ttk.Button)):
                widget.configure(state='disabled' if self.pause.get() else 'normal')

    def reset(self):
        for angle in self.angles:
            angle.set(0)

    def publish(self):
        if not rclpy.ok():
            self.root.quit()
            return
        state = JointState(name=['preview_yaw', 'preview_tilt'],
                           position=[math.radians(v.get()) for v in self.angles])
        state.header.stamp = self.node.get_clock().now().to_msg()
        self.publisher.publish(state)
        self.root.after(50, self.publish)


def main():
    rclpy.init()
    node = Node('pose_panel')
    try:
        root = tk.Tk()
        Panel(root, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
