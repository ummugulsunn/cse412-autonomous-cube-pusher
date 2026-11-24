"""Referee / evaluation node (NOT used by the robot).

Reads the Gazebo ground-truth cube poses and reports when each cube is fully
inside its correctly coloured target zone, timed from the mission start message.

The ros_gz bridge drops the model names when it converts gz.msgs.Pose_V to
tf2_msgs/TFMessage (child_frame_id comes out empty), so the referee reads the
world pose topic directly with `gz topic` (2 Hz), where every pose keeps its name.
"""
import re
import subprocess
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

TARGETS = {'red': (2.35, 1.2), 'green': (2.35, 0.0), 'blue': (2.35, -1.2)}
HALF_ZONE, HALF_CUBE = 0.30, 0.09
POSE_RE = re.compile(r'name: "cube_(\w+)".*?position \{\s*x: (\S+)\s*y: (\S+)', re.S)


class Judge(Node):
    def __init__(self):
        super().__init__('delivery_judge')
        self.declare_parameter('world', 'arena')
        self.topic = f'/world/{self.get_parameter("world").value}/pose/info'
        self.t0 = None
        self.done = {}
        self.create_subscription(String, '/mission/status', self.on_status, 10)
        self.pub = self.create_publisher(String, '/judge/result', 10)
        threading.Thread(target=self.poll, daemon=True).start()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_status(self, m):
        if 'MISSION START' in m.data and self.t0 is None:
            self.t0 = self.now()
            self.get_logger().info('judge: timer started')

    def poll(self):
        while rclpy.ok():
            try:
                out = subprocess.run(['gz', 'topic', '-e', '-t', self.topic, '-n', '1'],
                                     capture_output=True, text=True, timeout=5).stdout
            except subprocess.TimeoutExpired:
                continue
            for c, x, y in POSE_RE.findall(out):
                self.check(c, float(x), float(y))
            if len(self.done) == len(TARGETS):
                return
            threading.Event().wait(0.5)

    def check(self, c, x, y):
        if c not in TARGETS or c in self.done or self.t0 is None:
            return
        tx, ty = TARGETS[c]
        lim = HALF_ZONE - HALF_CUBE
        if abs(x - tx) <= lim and abs(y - ty) <= lim:
            t = self.now() - self.t0
            self.done[c] = t
            txt = f'JUDGE: {c} delivered at {t:.1f}s ({len(self.done)}/3) pos=({x:.2f},{y:.2f})'
            self.get_logger().info(txt)
            self.pub.publish(String(data=txt))


def main():
    rclpy.init()
    node = Judge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
