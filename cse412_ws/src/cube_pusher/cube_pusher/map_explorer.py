"""Scripted exploration route for SLAM mapping (before the timed mission).

Drives the robot through a fixed list of arena waypoints using wheel odometry,
so the whole arena is covered reproducibly. Teleoperation
(`teleop_twist_keyboard`) is an equally valid alternative for mapping.
The route keeps >= 0.2 m clearance from the cubes and walls.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

START = (-2.4, -1.4)
# Every corner keeps >= 0.5 m to the walls: the funnel lip tips sweep a 0.42 m radius when the
# robot turns in place.
ROUTE = [(-2.45, -1.4), (-2.45, 1.45), (-0.95, 1.45), (-0.95, 0.0), (0.35, 0.0), (0.35, 1.45),
         (0.35, -1.45), (0.35, -0.4), (1.6, -0.4), (1.6, 1.45), (2.45, 1.45), (2.45, -1.45),
         (1.6, -1.45), (1.6, -0.4), (0.35, -0.4), (-0.95, 0.0), (-0.95, -1.45), (-2.45, -1.45),
         (-2.4, -1.4)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Explorer(Node):
    def __init__(self):
        super().__init__('map_explorer')
        self.declare_parameter('speed', 0.30)
        self.speed = self.get_parameter('speed').value
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.pose = None
        self.front = 10.0
        self.i = 0
        self.create_timer(0.05, self.step)

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # odom frame starts at the official start pose (yaw 0) -> arena frame
        self.pose = (m.pose.pose.position.x + START[0], m.pose.pose.position.y + START[1], yaw)

    def on_scan(self, m):
        n = len(m.ranges)
        sector = [r for k, r in enumerate(m.ranges)
                  if abs(m.angle_min + k * m.angle_increment) < 0.35 and m.range_min < r < m.range_max]
        self.front = min(sector) if sector else 10.0
        _ = n

    def step(self):
        if self.pose is None:
            return
        t = Twist()
        if self.i >= len(ROUTE):
            self.pub.publish(t)
            self.get_logger().info('route finished - save the map now', once=True)
            return
        x, y, th = self.pose
        gx, gy = ROUTE[self.i]
        dist = math.hypot(gx - x, gy - y)
        if dist < 0.06:
            self.i += 1
            self.get_logger().info(f'waypoint {self.i}/{len(ROUTE)} reached')
            self.pub.publish(t)
            return
        err = wrap(math.atan2(gy - y, gx - x) - th)
        if abs(err) > 0.3:
            t.angular.z = 0.8 * math.copysign(1.0, err) * min(1.0, abs(err) + 0.3)
        else:
            t.linear.x = min(self.speed, 0.6 * dist + 0.05)
            if self.front < 0.45:
                t.linear.x = 0.0
            t.angular.z = 2.0 * err
        self.pub.publish(t)


def main():
    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
