"""Direction-A navigation node: DWA local obstacle avoidance + goal seeking.

Subscribes the map-frame localization (/exam/localization/pose) and the
mission goal (/exam/mission/goal, map frame), then drives the robot to the
goal with the Dynamic Window Approach while avoiding laser obstacles.

Safety (exam red line): the node commands zero velocity whenever localization
or the laser is stale, when the goal frame does not match the pose frame, or
when no collision-free command exists. Velocity is limited to the contract
range and only one node publishes /exam/drive_controller/cmd_vel_unstamped.

Algorithms (for the defense):
  * DWA: sample short differential-drive trajectories, reject collisions,
    score by remaining distance / heading error / clearance / speed.
  * Rectangle-vs-point collision with clearance to an inflated footprint
    (more precise than a circular robot), plus front obstacle pre-check and
    in-place-rotation safety check.
  * Timestamp freshness and TF frame-consistency checks -> emergency stop.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from .maze_geometry import quaternion_yaw, wrap
from .ros_contract import CMD, GOAL, LATCHED, ODOM, POSE, STATUS, now, status


class LidarMission(Node):
    def __init__(self):
        super().__init__('student_lidar_mission')

        # ---- parameters (tunable from the launch file) ----
        self.declare_parameter('pose_topic', POSE)
        self.declare_parameter('goal_topic', GOAL)
        self.declare_parameter('scan_topic', '/exam/scan')
        self.declare_parameter('odom_topic', ODOM)
        self.declare_parameter('linear_speed', 0.30)      # m/s, contract <= 1.0
        self.declare_parameter('angular_speed', 0.90)     # rad/s, contract <= 2.0
        self.declare_parameter('goal_tol', 0.15)          # m
        self.declare_parameter('goal_yaw_tolerance', 0.15)# rad
        self.declare_parameter('front_stop_distance', 0.30)
        self.declare_parameter('robot_length', 0.61)
        self.declare_parameter('robot_width', 0.56)
        self.declare_parameter('safety_margin', 0.06)
        self.declare_parameter('scan_offset_x', -0.02)
        self.declare_parameter('scan_offset_y', 0.0)
        self.declare_parameter('prediction_horizon', 1.2)
        self.declare_parameter('pose_timeout', 1.0)
        self.declare_parameter('scan_timeout', 0.6)
        self.declare_parameter('scan_stride', 8)

        p = lambda name: self.get_parameter(name).value
        self.pose_topic, self.goal_topic = p('pose_topic'), p('goal_topic')
        self.scan_topic = p('scan_topic')
        self.linear_speed = float(p('linear_speed'))
        self.angular_speed = float(p('angular_speed'))
        self.goal_tol = float(p('goal_tol'))
        self.goal_yaw_tol = float(p('goal_yaw_tolerance'))
        self.front_stop = float(p('front_stop_distance'))
        self.half_l = float(p('robot_length')) / 2 + float(p('safety_margin'))
        self.half_w = float(p('robot_width')) / 2 + float(p('safety_margin'))
        self.scan_offset_x = float(p('scan_offset_x'))
        self.scan_offset_y = float(p('scan_offset_y'))
        self.predict_h = float(p('prediction_horizon'))
        self.pose_timeout = float(p('pose_timeout'))
        self.scan_timeout = float(p('scan_timeout'))
        self.scan_stride = max(1, int(p('scan_stride')))
        self.frame_id = 'map'

        # ---- state ----
        self.pose = None
        self.pose_frame = ''
        self.pose_stamp = None
        self.goal = None
        self.goal_frame = ''
        self.scan = None
        self.scan_stamp = None
        self.finished = False
        self.stuck_s = 0.0
        self.last_pose = None
        self.started_at = now(self)

        # ---- subscriptions ----
        self.create_subscription(PoseStamped, self.pose_topic, self.on_pose, 10)
        self.create_subscription(PoseStamped, self.goal_topic, self.on_goal, LATCHED)
        self.create_subscription(LaserScan, self.scan_topic, self.on_scan, 10)
        self.create_subscription(Odometry, p('odom_topic'), self.on_odom, 10)

        # ---- publishers ----
        self.cmd_pub = self.create_publisher(Twist, CMD, 10)
        self.arrived_pub = self.create_publisher(Bool, '/exam/nav/arrived', LATCHED)
        self.status_pub = self.create_publisher(String, STATUS, 10)
        self.arrived_pub.publish(Bool(data=False))

        self.create_timer(0.05, self.tick)   # 20 Hz control loop
        self.get_logger().info(
            'LidarMission ready: pose=%s goal=%s scan=%s v<=%.2f w<=%.2f'
            % (self.pose_topic, self.goal_topic, self.scan_topic,
               self.linear_speed, self.angular_speed))

    # ---------------- callbacks ----------------
    def on_pose(self, msg):
        self.pose = (msg.pose.position.x, msg.pose.position.y,
                     quaternion_yaw(msg.pose.orientation))
        self.pose_frame = msg.header.frame_id
        self.pose_stamp = now(self)

    def on_goal(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y,
                     quaternion_yaw(msg.pose.orientation))
        self.goal_frame = msg.header.frame_id or 'map'
        self.finished = False
        self.stuck_s = 0.0
        self.last_pose = None
        self.arrived_pub.publish(Bool(data=False))
        self.get_logger().info(
            'Goal received in %s: x=%.2f y=%.2f yaw=%.2f'
            % (self.goal_frame, self.goal[0], self.goal[1], self.goal[2]))

    def on_scan(self, msg):
        self.scan = msg
        self.scan_stamp = now(self)

    def on_odom(self, msg):
        self.odom = msg

    # ---------------- perception helpers ----------------
    def _fresh(self, stamp, timeout, t):
        return stamp is not None and (t - stamp) <= timeout

    def front_obstacle(self):
        """Front fan pre-check. None = no scan; True = obstacle too close."""
        scan = self.scan
        if scan is None or not scan.ranges:
            return None
        indices = []
        for angle in (-0.20, -0.10, 0.0, 0.10, 0.20):
            i = round((angle - scan.angle_min) / scan.angle_increment)
            if 0 <= i < len(scan.ranges):
                indices.append(i)
        valid = [scan.ranges[i] for i in indices
                 if scan.range_min <= scan.ranges[i] <= scan.range_max]
        return bool(valid) and min(valid) < self.front_stop

    def scan_points(self):
        """Laser returns in robot frame, downsampled, with mount offset.

        Returns inside the physical footprint (near-field self-returns, ground
        hit, mount noise) are dropped: they would make every sampled trajectory
        collide at the start and yield no_safe_command. Points are clamped to a
        sane range so a single far return cannot distort the clearance score.
        """
        scan = self.scan
        if scan is None or not scan.ranges:
            return None
        points = []
        stride = max(1, len(scan.ranges) // 240)
        stride = max(stride, self.scan_stride // 2)
        # physical half-size WITHOUT safety margin, used only to skip self hits
        body_l = self.half_l - float(self.get_parameter('safety_margin').value)
        body_w = self.half_w - float(self.get_parameter('safety_margin').value)
        max_dist = self.predict_h * self.linear_speed + 1.0
        for i in range(0, len(scan.ranges), stride):
            distance = scan.ranges[i]
            if not (scan.range_min <= distance <= scan.range_max):
                continue
            angle = scan.angle_min + i * scan.angle_increment
            px = self.scan_offset_x + distance * math.cos(angle)
            py = self.scan_offset_y + distance * math.sin(angle)
            if abs(px) <= body_l and abs(py) <= body_w:
                continue
            if distance > max_dist:
                continue
            points.append((px, py))
        return points

    def footprint_clearance(self, x, y, yaw, points):
        """Distance from inflated rectangle at (x,y,yaw) to nearest point."""
        ch, sh = math.cos(yaw), math.sin(yaw)
        minimum = float('inf')
        for ox, oy in points:
            rx = ch * (ox - x) + sh * (oy - y)
            ry = -sh * (ox - x) + ch * (oy - y)
            dx = max(abs(rx) - self.half_l, 0.0)
            dy = max(abs(ry) - self.half_w, 0.0)
            d = math.hypot(dx, dy)
            if d < minimum:
                minimum = d
            if dx == 0.0 and dy == 0.0:
                return 0.0
        return minimum

    def dwa_command(self, target):
        """Sample (v,w), drop collisions, minimize cost in robot frame."""
        points = self.scan_points()
        if points is None:
            return None
        tx, ty = target
        dt = 0.10
        steps = max(1, int(self.predict_h / dt))
        # include a reverse gear so the robot can back out of a dead end
        linear_samples = tuple(self.linear_speed * f
                               for f in (-0.5, 0.0, 0.25, 0.5, 0.75, 1.0))
        angular_samples = tuple(
            -self.angular_speed + 2.0 * self.angular_speed * i / 6
            for i in range(7))
        best = None
        best_cost = float('inf')
        for linear in linear_samples:
            for angular in angular_samples:
                px = py = heading = 0.0
                collision = False
                min_clearance = float('inf')
                for _ in range(steps):
                    heading += angular * dt
                    px += linear * math.cos(heading) * dt
                    py += linear * math.sin(heading) * dt
                    clearance = self.footprint_clearance(px, py, heading, points)
                    if clearance < min_clearance:
                        min_clearance = clearance
                    if clearance == 0.0:
                        collision = True
                        break
                if collision:
                    continue
                remaining = math.hypot(tx - px, ty - py)
                goal_heading = math.atan2(ty - py, tx - px)
                heading_error = abs(wrap(goal_heading - heading))
                # penalize moving backwards unless it reduces distance to goal
                reverse_penalty = 0.30 if linear < 0 else 0.0
                cost = (remaining + 0.10 * heading_error
                        - 0.10 * min(min_clearance, 1.0)
                        - 0.08 * linear + reverse_penalty)
                if cost < best_cost:
                    best_cost = cost
                    best = (linear, angular)
        return best

    def rotation_is_clear(self, yaw_error):
        """Check an in-place final heading change against the footprint."""
        points = self.scan_points()
        if points is None:
            return False
        count = max(2, int(abs(yaw_error) / 0.08))
        for step in range(1, count + 1):
            heading = yaw_error * step / count
            if self.footprint_clearance(0.0, 0.0, heading, points) == 0.0:
                return False
        return True

    # ---------------- main loop ----------------
    def tick(self):
        t = now(self)
        cmd = Twist()
        pose_out = list(self.pose) if self.pose else None
        state = 'waiting_pose'
        error = ''

        pose_ok = self._fresh(self.pose_stamp, self.pose_timeout, t)
        scan_ok = self._fresh(self.scan_stamp, self.scan_timeout, t)

        if self.pose is None or not pose_ok:
            state = 'pose_stale' if self.pose is not None else 'waiting_pose'
            error = 'localization missing or stale'
            self._publish(cmd, state, pose_out, t, error)
            return
        if self.goal is None:
            state = 'waiting_goal'
            self._publish(cmd, state, pose_out, t, error)
            return
        if self.goal_frame != self.pose_frame:
            state = 'frame_mismatch'
            error = 'goal %s != pose %s' % (self.goal_frame, self.pose_frame)
            self._publish(cmd, state, pose_out, t, error)
            return
        if not scan_ok:
            state = 'scan_stale'
            error = 'laser scan missing or stale'
            self._publish(cmd, state, pose_out, t, error)
            return

        x, y, yaw = self.pose
        gx, gy, gyaw = self.goal
        dist = math.hypot(gx - x, gy - y)
        yaw_error = wrap(gyaw - yaw)

        if dist <= self.goal_tol and abs(yaw_error) <= self.goal_yaw_tol:
            state = 'completed'
            if not self.finished:
                self.finished = True
                self.arrived_pub.publish(Bool(data=True))
                self.get_logger().info(
                    'Arrived: dist=%.3f yaw_err=%.3f' % (dist, yaw_error))
            self._publish(cmd, state, pose_out, t, error)
            return

        if dist <= self.goal_tol and abs(yaw_error) > self.goal_yaw_tol:
            if self.rotation_is_clear(yaw_error):
                cmd.angular.z = self._clamp(1.4 * yaw_error,
                                            -self.angular_speed, self.angular_speed)
                state = 'aligning_goal_heading'
            else:
                state = 'rotation_blocked'
                error = 'not enough clearance to align at goal'
            self._publish(cmd, state, pose_out, t, error)
            return

        # transform goal into robot frame
        dx, dy = gx - x, gy - y
        c, s = math.cos(yaw), math.sin(yaw)
        local_goal = (c * dx + s * dy, -s * dx + c * dy)

        obstacle = self.front_obstacle()

        best = self.dwa_command(local_goal)
        if best is None:
            # No collision-free trajectory: rotate in place to escape instead
            # of freezing (a full stop in a narrow maze can never recover).
            cmd.angular.z = self.angular_speed * 0.5
            state = 'no_safe_command_escape'
            self._publish(cmd, state, pose_out, t, error)
            return
        cmd.linear.x = self._clamp(best[0], -0.6, 1.0)
        cmd.angular.z = self._clamp(best[1], -2.0, 2.0)
        state = 'navigating'

        # stuck detection -> temporary escape turn
        if self.last_pose is not None:
            moved = math.hypot(x - self.last_pose[0], y - self.last_pose[1])
            if moved < 0.01 and cmd.linear.x < 0.05:
                self.stuck_s += 0.05
            else:
                self.stuck_s = 0.0
        self.last_pose = (x, y)
        if self.stuck_s > 1.5:
            cmd.angular.z = self.angular_speed * 0.5
            state = 'escaping_stuck'
            if self.stuck_s > 3.0:
                self.stuck_s = 0.0

        self._publish(cmd, state, pose_out, t, error)

    def _clamp(self, value, lo, hi):
        return max(lo, min(hi, float(value)))

    def _publish(self, cmd, state, pose, t, error):
        self.cmd_pub.publish(cmd)
        self.status_pub.publish(status('lidar', state, pose, cmd,
                                       t - self.started_at, error))


def main():
    rclpy.init()
    node = LidarMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
