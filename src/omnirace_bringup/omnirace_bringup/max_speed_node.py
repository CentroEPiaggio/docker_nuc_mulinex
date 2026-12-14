#!/usr/bin/env python3
"""Max-speed waypoint follower: always at the robot limits, brakes only at the very end.

Differences from demo_run_node (P controller, 0.1 m / 0.15 rad, slows down near every waypoint):
  - speed vector scaled to the BOX limit (|vx|, |vy| <= v_max), not a circle: 0.71 m/s on diagonals;
  - waypoints are flown through, never stopped at: switch at pass_tol (score.m: penalty-free within 5 cm,
    reached within 0.2 m / 0.3 rad), so the target keeps its heading margin and nothing is lost near it;
  - rotation is P with saturation at w_max (full speed beyond 1/rot_gain rad); translation is slowed only if the rotation would arrive later;
  - the last waypoint is approached with a braking ramp v = sqrt(2 a d) (the only deceleration);
  - no pose for more than pose_timeout s (Qualisys lost the body) -> zero twist.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from omnirace_manager.race_logic import OFFICIAL_WAYPOINTS, normalize_angle


def box_velocity(dx, dy, v_max):
    """Velocity along (dx, dy) that touches the box |vx|,|vy| <= v_max."""
    m = max(abs(dx), abs(dy))
    return (dx / m * v_max, dy / m * v_max) if m > 1e-9 else (0.0, 0.0)


class MaxSpeedFollower(Node):
    def __init__(self):
        super().__init__('max_speed_follower')
        self.declare_parameter('v_max', 0.5)         # m/s per body axis (robot limit)
        self.declare_parameter('w_max', 1.0)         # rad/s
        self.declare_parameter('pass_tol', 0.04)     # m: switch waypoint (score.m penalty-free below 0.05)
        self.declare_parameter('theta_tol', 0.25)    # rad: score.m reach is 0.3
        self.declare_parameter('brake_decel', 1.5)   # m/s^2, only for the last waypoint
        self.declare_parameter('pose_timeout', 0.3)  # s
        self.declare_parameter('rot_gain', 4.0)      # 1/s: w = rot_gain * error, saturated at w_max (no bang-bang chatter)
        self.declare_parameter('start_index', 0)
        g = self.get_parameter
        self.v_max, self.w_max = g('v_max').value, g('w_max').value
        self.pass_tol, self.theta_tol = g('pass_tol').value, g('theta_tol').value
        self.brake_decel, self.pose_timeout = g('brake_decel').value, g('pose_timeout').value
        self.rot_gain = g('rot_gain').value

        self.waypoints = OFFICIAL_WAYPOINTS
        self.idx = g('start_index').value
        self.min_dist = float('inf')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos.deadline = Duration(seconds=0, nanoseconds=105000000)
        self.pub = self.create_publisher(Twist, '/omni_controller/twist_cmd', qos)
        self.create_timer(0.02, self.loop)  # 50 Hz
        self.get_logger().info(f'Max-speed follower: {len(self.waypoints)} waypoints, start {self.idx}')

    def publish(self, vx=0.0, vy=0.0, w=0.0):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(w)
        self.pub.publish(msg)

    def advance(self):
        self.get_logger().info(f'waypoint {self.idx} passed')
        self.idx += 1
        self.min_dist = float('inf')

    def loop(self):
        if self.idx >= len(self.waypoints):
            self.publish()
            self.get_logger().info('All waypoints done', once=True)
            return
        try:
            t = self.tf_buffer.lookup_transform('world', 'base_link', rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().warn(f'Waiting for TF: {ex}', throttle_duration_sec=2.0)
            return
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds * 1e-9
        if age > self.pose_timeout:
            self.get_logger().warn(f'pose {age:.2f} s old: stopping', throttle_duration_sec=2.0)
            self.publish()
            return

        q = t.transform.rotation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        tx, ty, tth = self.waypoints[self.idx]
        ex, ey = tx - t.transform.translation.x, ty - t.transform.translation.y
        eth = normalize_angle(tth - th)
        dist = math.hypot(ex, ey)
        last = self.idx == len(self.waypoints) - 1

        # switch: close enough, or the closest approach is behind us (lag made us curve past it)
        self.min_dist = min(self.min_dist, dist)
        passed = dist < self.pass_tol or (self.min_dist < 0.15 and dist > self.min_dist + 0.02)
        if passed and abs(eth) < self.theta_tol:
            self.advance()
            return

        # translation: box-limited, body frame
        c, s = math.cos(th), math.sin(th)
        vx, vy = box_velocity(ex * c + ey * s, -ex * s + ey * c, self.v_max)
        speed = math.hypot(vx, vy)
        # rotation: full speed far from the heading, proportional near it (sign flips at every tick with the robot lag)
        w = max(-self.w_max, min(self.w_max, self.rot_gain * eth))
        # do not outrun the rotation: arrive not before the heading is within tolerance
        t_rot = max(0.0, abs(eth) - self.theta_tol) / self.w_max
        t_xy = dist / speed if speed > 1e-9 else 0.0
        scale = 1.0 if t_rot <= t_xy or t_rot == 0.0 else max(0.1, t_xy / t_rot)
        if last:  # the only braking of the whole run
            scale = min(scale, math.sqrt(2 * self.brake_decel * dist) / speed) if speed > 1e-9 else scale
        if dist < self.pass_tol:  # on the point, only the heading is missing
            scale = 0.0
        self.publish(vx * scale, vy * scale, w)


def main(args=None):
    rclpy.init(args=args)
    node = MaxSpeedFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
