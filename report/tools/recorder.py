"""Evaluation recorder (not part of the robot): logs ground truth, AMCL estimate,
camera detections and mission status to a JSON-lines file."""
import json, re, subprocess, sys, threading, time
import rclpy, tf2_ros
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String

OUT = sys.argv[1]
POSE_RE = re.compile(r'name: "(cube_\w+|pusher_bot)".*?position \{\s*x: (\S+)\s*y: (\S+)\s*(?:z: \S+\s*)?\}\s*orientation \{(.*?)\}', re.S)


class Rec(Node):
    def __init__(self):
        super().__init__('eval_recorder', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.f = open(OUT, 'w'); self.lock = threading.Lock()
        self.buf = tf2_ros.Buffer(); tf2_ros.TransformListener(self.buf, self)
        for c in ('red', 'green', 'blue'):
            self.create_subscription(PointStamped, f'/cube_detections/{c}', lambda m, c=c: self.w('det', c=c, x=m.point.x, y=m.point.y), 50)
        self.create_subscription(String, '/mission/status', lambda m: self.w('status', s=m.data), 50)
        self.create_subscription(String, '/judge/result', lambda m: self.w('judge', s=m.data), 50)
        self.create_timer(0.2, self.est)
        threading.Thread(target=self.truth, daemon=True).start()

    def t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def w(self, k, **d):
        d['k'] = k; d['t'] = self.t()
        with self.lock:
            self.f.write(json.dumps(d) + '\n'); self.f.flush()

    def est(self):
        try:
            tr = self.buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except Exception:
            return
        q = tr.rotation
        import math
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.w('est', x=tr.translation.x, y=tr.translation.y, yaw=yaw)

    def truth(self):
        import math
        while rclpy.ok():
            out = subprocess.run(['gz', 'topic', '-e', '-t', '/world/arena/pose/info', '-n', '1'],
                                 capture_output=True, text=True, timeout=5).stdout
            d = {}
            for name, x, y, o in POSE_RE.findall(out):
                g = dict(re.findall(r'(\w): (\S+)', o))
                qw, qz = float(g.get('w', 1)), float(g.get('z', 0))
                qx, qy = float(g.get('x', 0)), float(g.get('y', 0))
                yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                d[name] = [float(x), float(y), yaw]
            if d:
                self.w('truth', **d)
            time.sleep(0.25)


rclpy.init(); n = Rec()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
