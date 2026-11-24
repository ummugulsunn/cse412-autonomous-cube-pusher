"""Autonomous cube-pushing mission (state machine).

For every cube (in the configured order) and for every waypoint of its push plan:

  PLAN       compute push direction d from the current cube estimate C to waypoint T
  NAVIGATE   Nav2 NavigateToPose to the pre-push (staging) pose behind the cube
  PERCEIVE   stop, refine C with the camera detector (median of several frames)
  APPROACH   low-speed line following onto the push line until the pusher touches the cube
  PUSH       controlled low-speed push along the line until the cube centre reaches T
  BACKOFF    reverse a short distance, re-detect the cube, check the waypoint tolerance
             (retry from the detected position if the cube drifted)

The cubes are below the LiDAR plane, so they are invisible to the costmaps. This node
publishes a dynamic Keepout mask (nav2_costmap_2d::KeepoutFilter) with the current cube
estimates, so Nav2 plans around cubes that must not be disturbed.

Only sensor data available to the robot is used (TF from AMCL/odometry, camera
detections). Gazebo ground truth is never read here.
"""
import math
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

COLOURS = ('red', 'green', 'blue')
RGB = {'red': (1.0, 0.1, 0.1), 'green': (0.1, 0.9, 0.1), 'blue': (0.1, 0.3, 1.0)}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_to_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        dp = self.declare_parameter
        dp('order', ['green', 'red', 'blue'])
        for c in COLOURS:
            dp(f'initial.{c}', [0.0, 0.0])
            dp(f'targets.{c}', [0.0, 0.0])
            dp(f'waypoints.{c}', [0.0, 0.0])
            dp(f'staging_gaps.{c}', [0.15])
        for name, default in [
                ('cube_size', 0.18), ('target_size', 0.60), ('hold_offset', 0.335),
                ('staging_gap', 0.15), ('backoff', 0.30), ('approach_speed', 0.12),
                ('push_speed', 0.20), ('push_slow_speed', 0.08), ('slow_zone', 0.15),
                ('max_push_w', 0.6), ('waypoint_tol', 0.12), ('lateral_abort', 0.20),
                ('max_attempts', 3), ('mission_time_limit', 480.0)]:
            dp(name, default)
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.order = list(gp('order'))
        self.cubes = {c: np.array(gp(f'initial.{c}'), dtype=float) for c in COLOURS}
        self.active = None  # cube currently being pushed (soft cost instead of lethal)
        self.targets = {c: np.array(gp(f'targets.{c}'), dtype=float) for c in COLOURS}
        self.plans = {}
        for c in COLOURS:
            w = list(gp(f'waypoints.{c}'))
            self.plans[c] = [np.array(w[i:i + 2], dtype=float) for i in range(0, len(w), 2)]
        self.gaps = {c: list(gp(f'staging_gaps.{c}')) for c in COLOURS}
        self.cube_half = gp('cube_size') / 2.0
        self.zone_half = gp('target_size') / 2.0
        self.hold = gp('hold_offset')
        self.staging_gap = gp('staging_gap')
        self.backoff = gp('backoff')
        self.v_approach = gp('approach_speed')
        self.v_push = gp('push_speed')
        self.v_slow = gp('push_slow_speed')
        self.slow_zone = gp('slow_zone')
        self.max_w = gp('max_push_w')
        self.wp_tol = gp('waypoint_tol')
        self.lateral_abort = gp('lateral_abort')
        self.max_attempts = int(gp('max_attempts'))
        self.time_limit = gp('mission_time_limit')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/mission/markers', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mask_pub = self.create_publisher(OccupancyGrid, '/cube_keepout_mask', latched)
        self.info_pub = self.create_publisher(CostmapFilterInfo, '/cube_keepout_info', latched)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.det_lock = threading.Lock()
        self.detections = {c: [] for c in COLOURS}  # list of (sim_time_s, np.array([x, y]))
        for c in COLOURS:
            self.create_subscription(PointStamped, f'/cube_detections/{c}',
                                     lambda m, c=c: self.on_detection(c, m), 20)
        self.delivered = []
        self.t0 = None

    # ------------------------------------------------------------------ utils
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep(self, sec):
        end = self.now() + sec
        while rclpy.ok() and self.now() < end:
            time.sleep(0.01)

    def status(self, text):
        elapsed = '' if self.t0 is None else f'[t={self.now() - self.t0:6.1f}s] '
        self.get_logger().info(elapsed + text)
        self.status_pub.publish(String(data=elapsed + text))

    def on_detection(self, colour, msg):
        p = np.array([msg.point.x, msg.point.y])
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        with self.det_lock:
            self.detections[colour].append((t, p))
            self.detections[colour] = self.detections[colour][-60:]

    def pose(self):
        """Robot pose (x, y, yaw) in the map frame."""
        while rclpy.ok():
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
                q = tf.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return np.array([tf.transform.translation.x, tf.transform.translation.y]), yaw
            except TransformException:
                time.sleep(0.05)
        raise RuntimeError('shutdown')

    def cmd(self, v, w):
        t = Twist()
        t.linear.x = float(max(-0.8, min(0.8, v)))
        t.angular.z = float(max(-1.5, min(1.5, w)))
        self.cmd_pub.publish(t)

    def stop(self):
        for _ in range(3):
            self.cmd(0.0, 0.0)
            time.sleep(0.03)

    def time_left(self):
        return self.time_limit - (self.now() - self.t0)

    # ------------------------------------------------------------- perception
    def detect(self, colour, window=1.2, near=None, max_jump=0.45):
        """Median of fresh detections of `colour` (optionally gated around `near`)."""
        t_start = self.now()
        self.sleep(window)
        with self.det_lock:
            pts = [p for (t, p) in self.detections[colour] if t >= t_start - 0.05]
        if near is not None:
            pts = [p for p in pts if np.linalg.norm(p - near) < max_jump]
        if len(pts) < 3:
            return None
        return np.median(np.array(pts), axis=0)

    # ------------------------------------------------------------ keepout mask
    def publish_mask(self):
        res, ox, oy, w, h = 0.05, -3.2, -2.2, 128, 88
        xs = ox + (np.arange(w) + 0.5) * res
        ys = oy + (np.arange(h) + 0.5) * res
        gx, gy = np.meshgrid(xs, ys)
        grid = np.zeros((h, w), dtype=np.int8)
        for c in COLOURS:
            cx, cy = self.cubes[c]
            dist = np.hypot(gx - cx, gy - cy)
            box = (np.abs(gx - cx) <= self.cube_half + 0.02) & (np.abs(gy - cy) <= self.cube_half + 0.02)
            grid = np.maximum(grid, np.where(dist < 0.50, 20, 0).astype(np.int8))
            grid = np.maximum(grid, np.where(dist < 0.40, 50, 0).astype(np.int8))
            # The cube being pushed gets 99 (cost 251: the planner still goes around it, but it is
            # not LETHAL, so the controller may stop 10 cm behind it without a collision abort).
            # Every other cube stays lethal so it is never disturbed.
            grid[box] = 99 if c == self.active else 100
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = res
        msg.info.width, msg.info.height = w, h
        msg.info.origin.position.x, msg.info.origin.position.y = ox, oy
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.flatten().tolist()
        self.mask_pub.publish(msg)
        self.publish_markers()

    def publish_info(self):
        info = CostmapFilterInfo()
        info.header.frame_id = 'map'
        info.header.stamp = self.get_clock().now().to_msg()
        info.type = 0  # keepout
        info.filter_mask_topic = '/cube_keepout_mask'
        info.base = 0.0
        info.multiplier = 1.0
        self.info_pub.publish(info)

    def publish_markers(self, line=None):
        arr = MarkerArray()
        for i, c in enumerate(COLOURS):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type, m.action = 'cube_estimates', i, Marker.CUBE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = *map(float, self.cubes[c]), 0.09
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.18
            m.color.r, m.color.g, m.color.b = RGB[c]
            m.color.a = 0.5
            arr.markers.append(m)
        if line is not None:
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id, m.type, m.action = 'push_line', 0, Marker.ARROW, Marker.ADD
            from geometry_msgs.msg import Point
            a, b = line
            m.points = [Point(x=float(a[0]), y=float(a[1]), z=0.05), Point(x=float(b[0]), y=float(b[1]), z=0.05)]
            m.scale.x, m.scale.y, m.scale.z = 0.03, 0.07, 0.07
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.6, 0.0, 1.0
            arr.markers.append(m)
        self.marker_pub.publish(arr)

    # ------------------------------------------------------------- navigation
    def navigate(self, xy, yaw, timeout=60.0):
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(xy[0]), float(xy[1])
        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = qz, qw
        fut = self.nav.send_goal_async(goal)
        while rclpy.ok() and not fut.done():
            time.sleep(0.02)
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.status('Nav2 rejected the goal')
            return False
        res_fut = handle.get_result_async()
        t_end = self.now() + timeout
        while rclpy.ok() and not res_fut.done():
            if self.now() > t_end or self.time_left() < 0:
                handle.cancel_goal_async()
                self.status('Nav2 goal timed out, cancelled')
                self.stop()
                return False
            time.sleep(0.05)
        ok = res_fut.result().status == GoalStatus.STATUS_SUCCEEDED
        self.stop()
        return ok

    def rotate_to(self, yaw, tol=0.04, timeout=10.0):
        t_end = self.now() + timeout
        while rclpy.ok() and self.now() < t_end:
            _, th = self.pose()
            err = wrap(yaw - th)
            if abs(err) < tol:
                break
            w = max(0.25, min(1.0, 2.0 * abs(err))) * (1 if err > 0 else -1)
            self.cmd(0.0, w)
            time.sleep(0.05)
        self.stop()

    def drive_straight(self, dist, speed=0.15, timeout=10.0):
        p0, _ = self.pose()
        t_end = self.now() + timeout
        while rclpy.ok() and self.now() < t_end:
            p, _ = self.pose()
            if np.linalg.norm(p - p0) >= abs(dist):
                break
            self.cmd(math.copysign(speed, dist), 0.0)
            time.sleep(0.05)
        self.stop()

    # ---------------------------------------------------------------- pushing
    def push_line(self, C, T):
        """Approach the cube at C from behind and push it in a straight line to T.

        The robot base follows the line  B(s) = C + d (s - hold)  with a pure-pursuit
        law; s is the travelled distance of the cube centre along d (s=0 at contact).
        """
        d = (T - C) / np.linalg.norm(T - C)
        L = float(np.linalg.norm(T - C))
        line_origin = C - d * self.hold
        lookahead = 0.30
        t_end = self.now() + L / self.v_slow + 25.0
        self.publish_markers(line=(C, T))
        while rclpy.ok():
            if self.now() > t_end or self.time_left() < 0:
                self.stop()
                self.status('push timed out')
                return False
            p, th = self.pose()
            rel = p - line_origin
            s = float(rel @ d)                                   # along-track (0 = contact)
            e = float(d[0] * rel[1] - d[1] * rel[0])             # signed lateral error
            if s >= L:
                break
            target = line_origin + d * (s + lookahead)
            heading = math.atan2(target[1] - p[1], target[0] - p[0])
            err = wrap(heading - th)
            if s < -0.03:                                        # not touching yet
                if abs(err) > 0.5:
                    self.cmd(0.0, 1.2 * err)
                    time.sleep(0.05)
                    continue
                v = self.v_approach
            elif L - s < self.slow_zone:
                v = self.v_slow
            else:
                v = self.v_push
            if abs(e) > self.lateral_abort and s > 0.0:
                self.stop()
                self.status(f'lateral error {e:.2f} m too large, aborting push')
                return False
            w = max(-self.max_w, min(self.max_w, 2.5 * err))
            self.cmd(v * max(0.3, math.cos(err)), w)
            time.sleep(0.05)
        self.stop()
        return True

    def push_to(self, colour, T, tol, gap=None):
        """Bring cube `colour` to waypoint T (retry from the detected position)."""
        gap = self.staging_gap if gap is None else gap
        self.active = colour
        for attempt in range(1, self.max_attempts + 1):
            if self.time_left() < 0:
                return False
            C = self.cubes[colour]
            if np.linalg.norm(T - C) < tol:
                return True
            d = (T - C) / np.linalg.norm(T - C)
            yaw = math.atan2(d[1], d[0])
            staging = C - d * (self.hold + gap)
            p, th = self.pose()
            near = np.linalg.norm(p - staging) < 0.12 and abs(wrap(th - yaw)) < 0.25
            if not near:
                self.status(f'{colour}: navigating to pre-push pose '
                            f'({staging[0]:.2f}, {staging[1]:.2f}, {math.degrees(yaw):.0f} deg), attempt {attempt}')
                self.publish_mask()
                if not self.navigate(staging, yaw):
                    self.status(f'{colour}: navigation failed, backing up and retrying')
                    self.drive_straight(-0.15)
                    continue
            # PERCEIVE: refine the cube position with the camera
            det = self.detect(colour, near=C)
            if det is not None:
                self.status(f'{colour}: camera sees cube at ({det[0]:.2f}, {det[1]:.2f}), '
                            f'estimate was ({C[0]:.2f}, {C[1]:.2f})')
                self.cubes[colour] = C = det
                d = (T - C) / np.linalg.norm(T - C)
                yaw = math.atan2(d[1], d[0])
                staging = C - d * (self.hold + gap)
                p, _ = self.pose()
                lateral = abs(float(d[0] * (p - staging)[1] - d[1] * (p - staging)[0]))
                if lateral > 0.10:
                    self.status(f'{colour}: off the push line by {lateral:.2f} m, re-navigating')
                    self.publish_mask()
                    self.navigate(staging, yaw)
            else:
                self.status(f'{colour}: cube not seen, using estimate')
            self.rotate_to(math.atan2((T - C)[1], (T - C)[0]))
            # APPROACH + PUSH
            self.status(f'{colour}: pushing ({C[0]:.2f}, {C[1]:.2f}) -> ({T[0]:.2f}, {T[1]:.2f})')
            pushed = self.push_line(C, T)
            p, th = self.pose()
            expected = p + self.hold * np.array([math.cos(th), math.sin(th)])
            # BACKOFF + verify
            self.drive_straight(-self.backoff)
            det = self.detect(colour, near=expected, max_jump=0.5)
            self.cubes[colour] = det if det is not None else expected
            self.publish_mask()
            err = float(np.linalg.norm(self.cubes[colour] - T))
            self.status(f'{colour}: cube now at ({self.cubes[colour][0]:.2f}, {self.cubes[colour][1]:.2f}), '
                        f'{err:.2f} m from waypoint ({"seen" if det is not None else "estimated"})')
            if pushed and err < tol:
                return True
        return np.linalg.norm(self.cubes[colour] - T) < tol

    def in_zone(self, colour):
        c, z = self.cubes[colour], self.targets[colour]
        m = self.zone_half - self.cube_half - 0.01
        return abs(c[0] - z[0]) <= m and abs(c[1] - z[1]) <= m

    # ---------------------------------------------------------------- mission
    def run(self):
        self.status('waiting for Nav2 (navigate_to_pose) ...')
        self.nav.wait_for_server()
        self.pose()
        self.publish_info()
        self.publish_mask()
        self.sleep(1.0)
        self.t0 = self.now()
        self.status('MISSION START (autonomous, 8 min limit)')
        for colour in self.order:
            if self.time_left() < 20:
                break
            self.status(f'===== {colour.upper()} cube =====')
            plan = self.plans[colour]
            for i, wp in enumerate(plan):
                last = i == len(plan) - 1
                gaps = self.gaps[colour]
                gap = gaps[i] if i < len(gaps) else self.staging_gap
                ok = self.push_to(colour, wp, tol=0.10 if last else self.wp_tol, gap=gap)
                if not ok and not last:
                    self.status(f'{colour}: waypoint {i + 1} not reached, continuing from current position')
            if not self.in_zone(colour) and self.time_left() > 30:
                self.status(f'{colour}: not fully inside, correcting towards the zone centre')
                self.push_to(colour, self.targets[colour], tol=0.08)
            if self.in_zone(colour):
                self.delivered.append((colour, self.now() - self.t0))
                self.status(f'{colour}: DELIVERED')
            else:
                self.status(f'{colour}: delivery not confirmed')
            # move clear of the delivered cube before planning the next one
            self.publish_mask()
        total = self.now() - self.t0
        summary = ', '.join(f'{c} @ {t:.1f}s' for c, t in self.delivered) or 'none'
        self.status(f'MISSION END after {total:.1f}s; delivered {len(self.delivered)}/3: {summary}')
        self.stop()


def main():
    rclpy.init()
    node = Mission()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.run()
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
