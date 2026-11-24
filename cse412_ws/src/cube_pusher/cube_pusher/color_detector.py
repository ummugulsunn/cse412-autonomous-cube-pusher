"""Camera-based cube detector.

Detects the red, green and blue cubes in the RGB image with HSV thresholds,
then estimates each cube's position in the map frame by intersecting the
camera ray through the blob's bottom-centre pixel with the ground plane
(z = 0) and moving half a cube further along the viewing direction.
Detections are rejected when the blob touches the image border, when another
cube lies directly below it (bottom edge occluded), or when it is wider than
the cube can appear at the estimated distance.

Publishes
  /cube_detections/<colour>   geometry_msgs/PointStamped  (map frame)
  /cube_detector/debug        sensor_msgs/Image            (annotated image)
"""
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

COLOURS = ('red', 'green', 'blue')
DRAW = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 0, 0)}


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class ColorDetector(Node):
    def __init__(self):
        super().__init__('color_detector')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('min_area', 60)
        self.declare_parameter('min_saturation', 150)
        self.declare_parameter('min_value', 60)
        self.declare_parameter('cube_size', 0.18)
        self.declare_parameter('max_range', 4.5)
        self.declare_parameter('size_margin', 1.25)
        self.map_frame = self.get_parameter('map_frame').value
        self.min_area = int(self.get_parameter('min_area').value)
        self.min_s = int(self.get_parameter('min_saturation').value)
        self.min_v = int(self.get_parameter('min_value').value)
        self.half = float(self.get_parameter('cube_size').value) / 2.0
        self.max_range = float(self.get_parameter('max_range').value)
        self.size_margin = float(self.get_parameter('size_margin').value)

        self.bridge = CvBridge()
        self.K = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pubs = {c: self.create_publisher(PointStamped, f'/cube_detections/{c}', 10)
                     for c in COLOURS}
        self.debug_pub = self.create_publisher(Image, '/cube_detector/debug', 2)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.get_logger().info('colour detector ready')

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)

    def masks(self, hsv):
        sv_lo = (self.min_s, self.min_v)
        red = cv2.inRange(hsv, (0, *sv_lo), (8, 255, 255)) | \
            cv2.inRange(hsv, (172, *sv_lo), (180, 255, 255))
        green = cv2.inRange(hsv, (45, *sv_lo), (80, 255, 255))
        blue = cv2.inRange(hsv, (105, *sv_lo), (130, 255, 255))
        return {'red': red, 'green': green, 'blue': blue}

    def on_image(self, msg):
        if self.K is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp),
                timeout=Duration(seconds=0.05))
        except TransformException:
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, msg.header.frame_id, Time())
            except TransformException:
                return
        R = quat_to_rot(tf.transform.rotation)
        t = np.array([tf.transform.translation.x, tf.transform.translation.y,
                      tf.transform.translation.z])

        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        debug = img.copy()
        kernel = np.ones((3, 3), np.uint8)
        fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
        h_img = img.shape[0]

        masks = {c: cv2.morphologyEx(m, cv2.MORPH_OPEN, kernel) for c, m in self.masks(hsv).items()}
        for colour, mask in masks.items():
            others = np.zeros_like(mask)
            for c2, m2 in masks.items():
                if c2 != colour:
                    others |= m2
            n, labels, stats, cents = cv2.connectedComponentsWithStats(mask)
            if n <= 1:
                continue
            idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            x, y, w, h, area = stats[idx]
            if area < self.min_area:
                continue
            # bottom-centre pixel of the blob = front bottom edge of the cube
            u = x + w / 2.0
            v = float(y + h)
            touches_bottom = (y + h) >= h_img - 2
            ray_c = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
            d = R @ ray_c
            if d[2] >= -1e-3:
                continue
            s = -t[2] / d[2]
            ground = t + s * d
            horiz = np.array([d[0], d[1]])
            horiz /= np.linalg.norm(horiz)
            centre = ground[:2] + self.half * horiz
            rng = math.hypot(centre[0] - t[0], centre[1] - t[1])
            # Size consistency: if the bottom edge of the cube is hidden (by another cube or the
            # pusher), the ground ray lands too far away. At the estimated distance the cube
            # cannot look wider than its diagonal (0.18*sqrt(2) m); a wider blob means the
            # position is wrong, so the detection is rejected. Blobs cut by the left/right
            # image border are rejected too (their bottom-centre pixel is biased).
            dist3d = math.sqrt(rng ** 2 + (self.half - t[2]) ** 2)
            w_max = fx * (2.0 * self.half * math.sqrt(2.0)) / max(dist3d, 1e-3)
            too_wide = w > self.size_margin * w_max
            cut = x <= 1 or (x + w) >= img.shape[1] - 2
            # Occlusion: another cube directly below the blob hides its bottom edge.
            band = others[y + h:y + h + 4, x:x + w]
            occluded = band.size > 0 and float(band.mean()) / 255.0 > 0.2
            if rng > self.max_range or touches_bottom or too_wide or cut or occluded:
                cv2.rectangle(debug, (x, y), (x + w, y + h), (128, 128, 128), 1)
                continue
            p = PointStamped()
            p.header.stamp = msg.header.stamp
            p.header.frame_id = self.map_frame
            p.point.x, p.point.y, p.point.z = float(centre[0]), float(centre[1]), self.half
            self.pubs[colour].publish(p)
            cv2.rectangle(debug, (x, y), (x + w, y + h), DRAW[colour], 2)
            cv2.putText(debug, f'{colour} ({centre[0]:.2f},{centre[1]:.2f})', (x, max(12, y - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, DRAW[colour], 1)

        out = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        out.header = msg.header
        self.debug_pub.publish(out)


def main():
    rclpy.init()
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
