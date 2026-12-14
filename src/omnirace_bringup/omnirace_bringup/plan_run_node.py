#!/usr/bin/env python3
"""Follows the minimum-time trajectory of plan_trajectory.py (plans/official_plan.npz).

Feedforward from the plan (the command is published `delay` seconds early, the robot has about 70 ms of
pure delay) plus a small P correction on the pose. Differences from max_speed_node:
  - the reference is indexed by time, so a Qualisys drop-out does not stop the robot: it keeps going on the
    feedforward and the correction comes back with the pose (the stop is only after `pose_lost_stop` s);
  - the reference clock starts when the manager reports STARTED (the `activate` of the dashboard), so the
    time of the run is the one of the race; `start_on:=now` starts it at once (no manager);
  - the reference waits if the robot is far behind it (`wait_err`), it never runs away.
"""

import json
import math
import os

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

LIMITS = (0.5, 0.5, 1.0)


def clamp(v, lim):
    return max(-lim, min(lim, v))


class PlanRun(Node):
    def __init__(self):
        super().__init__('plan_run')
        self.declare_parameter('plan_file', '')
        self.declare_parameter('start_on', 'activation')   # 'activation' (manager STARTED) or 'now'
        self.declare_parameter('kp_xy', 4.0)
        self.declare_parameter('kp_theta', 3.0)
        self.declare_parameter('wait_err', 0.10)           # m: the reference slows down beyond this error
        self.declare_parameter('pose_fresh', 0.08)         # s: older pose = no feedback
        self.declare_parameter('pose_lost_stop', 2.0)      # s: no pose for this long = stop
        self.declare_parameter('idle_zero', True)          # zero twist while waiting: the robot controller goes INACTIVE if nobody publishes
        self.declare_parameter('speed_scale', 1.0)         # < 1: same path, slower (commands and clock scaled)
        g = self.get_parameter
        path = g('plan_file').value or os.path.join(get_package_share_directory('omnirace_bringup'), 'plans', 'official_plan.npz')
        d = np.load(path)
        self.t, self.x, self.y, self.th = d['t'], d['x'], d['y'], d['theta']
        self.u = np.vstack([d['ux'], d['uy'], d['uw']])
        self.delay = d['delay']
        self.total = float(d['total'])
        self.start_on, self.kp, self.kpt = g('start_on').value, g('kp_xy').value, g('kp_theta').value
        self.wait_err, self.fresh, self.lost = g('wait_err').value, g('pose_fresh').value, g('pose_lost_stop').value
        self.scale = g('speed_scale').value
        self.idle_zero = g('idle_zero').value
        self.state = None
        self.t_ref = None            # plan time; None until the run starts
        self.last = self.get_clock().now()
        self.last_pose = None        # (stamp s, x, y, th)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos.deadline = Duration(seconds=0, nanoseconds=105000000)
        self.pub = self.create_publisher(Twist, '/omni_controller/twist_cmd', qos)
        if self.start_on == 'activation':
            self.create_subscription(String, '/omnirace_telemetry', self.on_tele, 10)
        else:
            self.t_ref = 0.0
        self.create_timer(0.02, self.loop)
        self.get_logger().info(f'Plan run: {self.total:.1f} s planned, start on {self.start_on}, scale {self.scale}')

    def on_tele(self, msg):
        try:
            state = json.loads(msg.data).get('state')
        except ValueError:
            return
        self.state = state
        if state == 'STARTED' and self.t_ref is None:
            self.t_ref = 0.0
            self.last = self.get_clock().now()
            self.get_logger().info('activated: plan started')
        elif state in ('IDLE', 'READY') and self.t_ref is not None and self.start_on == 'activation':
            self.t_ref = None        # run dropped: wait for the next activation
            self.get_logger().info('run ended: waiting for the next activation')

    def publish(self, vx=0.0, vy=0.0, w=0.0):
        m = Twist()
        m.linear.x, m.linear.y, m.angular.z = float(vx), float(vy), float(w)
        self.pub.publish(m)

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform('world', 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        q = t.transform.rotation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        stamp = rclpy.time.Time.from_msg(t.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        return t.transform.translation.x, t.transform.translation.y, th, age

    def loop(self):
        now = self.get_clock().now()
        dt = (now - self.last).nanoseconds * 1e-9
        self.last = now
        if self.t_ref is None:
            if self.idle_zero:
                self.publish()
            self.get_logger().info(f'waiting for activation (manager state: {self.state}; it must be STARTED)', throttle_duration_sec=5.0)
            return
        p = self.pose()
        fresh = p is not None and p[3] < self.fresh
        if p is not None and p[3] < self.lost:
            self.last_pose = p
        elif p is None or p[3] >= self.lost:
            self.get_logger().warn('no pose: stopping', throttle_duration_sec=2.0)
            self.publish()
            return
        # reference slows down only when the robot is behind it by more than wait_err
        rate = 1.0
        if fresh:
            tr = min(self.t_ref, self.t[-1])
            ex = float(np.interp(tr, self.t, self.x)) - p[0]
            ey = float(np.interp(tr, self.t, self.y)) - p[1]
            err = math.hypot(ex, ey)
            rate = max(0.0, min(1.0, 1.0 - (err - self.wait_err) / 0.12))
        self.t_ref += dt * rate * self.scale
        if self.t_ref >= self.total + 0.5:
            self.publish()
            self.get_logger().info('plan finished', once=True)
            return
        # feedforward: command planned `delay` s ahead (robot dead time)
        ff = [self.scale * float(np.interp(min(self.t_ref + float(self.delay[i]), self.t[-1]), self.t, self.u[i])) for i in range(3)]   # scale < 1: same path, slower
        cmd = ff
        if fresh:
            tr = min(self.t_ref, self.t[-1])
            xr, yr = float(np.interp(tr, self.t, self.x)), float(np.interp(tr, self.t, self.y))
            thr = float(np.interp(tr, self.t, self.th))
            c, s = math.cos(p[2]), math.sin(p[2])
            ex, ey = xr - p[0], yr - p[1]
            eth = math.atan2(math.sin(thr - p[2]), math.cos(thr - p[2]))
            cmd = [ff[0] + self.kp * (ex * c + ey * s), ff[1] + self.kp * (-ex * s + ey * c), ff[2] + self.kpt * eth]
        self.publish(*[clamp(v, l) for v, l in zip(cmd, LIMITS)])


def main(args=None):
    rclpy.init(args=args)
    node = PlanRun()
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
