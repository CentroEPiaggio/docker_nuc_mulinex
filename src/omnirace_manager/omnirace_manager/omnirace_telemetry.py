import json
import math
import os
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from omnirace_manager.bag_recorder import BagRecorder
from omnirace_manager.race_logic import OFFICIAL_WAYPOINTS, RaceManager, RaceState

CMD_TOPIC = '/omni_controller/twist_cmd'


class TelemetryNode(Node):
    """Publishes the state of the race as JSON on /omnirace_telemetry (std_msgs/String).

    Pose comes from TF target_frame -> source_frame (world -> base_link). Time comes from the node
    clock: in simulation start it with use_sim_time:=true so that times match the bag.
    """

    def __init__(self):
        super().__init__('omnirace_telemetry_broadcaster')
        self.target_frame = self.declare_parameter('target_frame', 'world').value
        self.source_frame = self.declare_parameter('source_frame', 'base_link').value
        self.declare_parameter('team_name', '')   # empty: name of the node publishing commands; also set from the dashboard
        self.team_override = ''
        self.boot = int(time.time())              # lets the dashboard tell runs of different node sessions apart
        # Qualisys sends NaN when the body is lost; tf2 drops those, so the buffer keeps the last good pose forever.
        self.pose_timeout = self.declare_parameter('pose_timeout_sec', 0.5).value
        self.cmd_epsilon = self.declare_parameter('cmd_epsilon', 0.01).value
        rate_hz = self.declare_parameter('rate_hz', 50.0).value                 # scoring loop
        self.publish_period = 1.0 / self.declare_parameter('publish_hz', 20.0).value   # what the dashboard receives
        self.last_pub = -1e9
        self.pose_stamp = None

        self.manager = RaceManager(
            OFFICIAL_WAYPOINTS,
            ready_delay=self.declare_parameter('ready_delay_sec', 5.0).value,
            idle_timeout=self.declare_parameter('idle_timeout_sec', 10.0).value,
            start_on_command=self.declare_parameter('start_on_command', False).value,
        )
        self.lock = threading.Lock()   # activate_cb runs in another thread than the timer
        self.reentrant = ReentrantCallbackGroup()
        self.ctrl_client = self.create_client(SetBool, '/omni_controller/activate_srv', callback_group=self.reentrant)
        self.waypoints_json = [[round(x, 3), round(y, 3), round(th, 4)] for x, y, th in OFFICIAL_WAYPOINTS]
        # One rosbag per run, named after the result (see bag_recorder.py). record_bag:=false turns it off.
        self.recorder = None
        if self.declare_parameter('record_bag', True).value:
            self.recorder = BagRecorder(self.declare_parameter('bag_dir', '~/mulinex_ws/bags').value,
                                        ['/tf', '/tf_static', CMD_TOPIC, '/omnirace_telemetry'])
        self.result = None           # name part of the last run seen since the bag started
        self.last_check = None       # outcome of the last check_bag
        self.checking = None         # name of the bag being checked in the background, else None
        self.cmd_vel = {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
        self.cmd_source = 'unknown'
        self.last_source_check = -1e9

        self.pub = self.create_publisher(String, '/omnirace_telemetry', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_service(Trigger, '/omnirace_telemetry/reset_state', self.reset_cb)
        self.create_service(Trigger, '/omnirace_telemetry/stop_run', self.stop_run_cb)
        self.create_service(SetBool, '/omnirace_telemetry/activate', self.activate_cb, callback_group=self.reentrant)
        self.create_service(Trigger, '/omnirace_telemetry/start_bag', self.start_bag_cb)
        self.create_service(Trigger, '/omnirace_telemetry/stop_bag', self.stop_bag_cb)
        self.create_service(Trigger, '/omnirace_telemetry/check_bag', self.check_bag_cb, callback_group=self.reentrant)
        # No deadline on purpose: with a deadline this subscription would not see publishers that
        # have none (QoS mismatch), and a team could be racing without showing up here.
        qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10,
                         reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, CMD_TOPIC, self.cmd_cb, qos)
        self.create_subscription(String, '/omnirace_telemetry/set_team', self.team_cb, 10)
        self.create_timer(1.0 / rate_hz, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cmd_cb(self, msg):
        self.cmd_vel = {'vx': float(msg.linear.x), 'vy': float(msg.linear.y), 'wz': float(msg.angular.z)}
        moving = any(abs(v) > self.cmd_epsilon for v in self.cmd_vel.values())
        with self.lock:
            self.manager.on_cmd(self.now(), moving)

    def reset_cb(self, request, response):
        del request
        with self.lock:
            self.manager.reset('reset service')
        response.success = True
        response.message = 'state machine reset to IDLE'
        return response

    def stop_run_cb(self, request, response):
        del request
        with self.lock:
            response.success = self.manager.stop(self.now())
        response.message = 'run stopped, only the waypoints reached so far count' if response.success else 'no run in progress'
        return response

    def activate_cb(self, request, response):
        """Same interface as /omni_controller/activate_srv (SetBool): forwards it and, when the controller
        accepts an activation with the robot on the start pose, starts the run clock from this call.
        Callers (joystick, go_to_start_node) can be remapped to this service without any other change."""
        if not self.ctrl_client.wait_for_service(timeout_sec=2.0):
            response.success, response.message = False, '/omni_controller/activate_srv is not available'
            return response
        future = self.ctrl_client.call_async(SetBool.Request(data=request.data))
        end = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        res = future.result() if future.done() else None
        if res is None:
            response.success, response.message = False, 'no answer from the controller'
            return response
        # the controller refuses an activation when it is already active (joystick Y, or kept active by a node
        # that publishes): the robot is ready all the same, so the run starts
        already = request.data and not res.success and 'Not in Inactive mode' in res.message
        response.success, response.message = res.success or already, res.message + (' (controller already active)' if already else '')
        if request.data and response.success:
            with self.lock:
                started = self.manager.activate(self.now())
            response.message += ' | run started' if started else ' | run NOT started: robot not on the start pose'
            self.get_logger().info(response.message)
        return response

    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.target_frame, self.source_frame, rclpy.time.Time())
        except TransformException as exc:
            self.get_logger().warn(f'Waiting for TF {self.target_frame} -> {self.source_frame}: {exc}',
                                   throttle_duration_sec=2.0)
            return None
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        if self.now() - stamp > self.pose_timeout:
            self.get_logger().warn(f'Pose is {self.now() - stamp:.1f} s old: robot not tracked (NaN from the mocap?)',
                                   throttle_duration_sec=2.0)
            return None
        self.pose_stamp = stamp
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def source_name(self, now):
        if now - self.last_source_check > 1.0:   # the graph query is slow, once a second is enough
            self.last_source_check = now
            try:
                infos = self.get_publishers_info_by_topic(CMD_TOPIC)
            except Exception:  # noqa: BLE001
                infos = []
            names = sorted(f"{(i.node_namespace or '').rstrip('/')}/{i.node_name}" for i in infos if i.node_name)
            self.cmd_source = ', '.join(names) if names else 'unknown'
        return self.cmd_source

    def team_cb(self, msg):
        self.team_override = msg.data.strip()[:60]
        self.get_logger().info(f'Team name: {self.team_override or "(automatic)"}')

    def team(self):
        return self.team_override or self.get_parameter('team_name').value or self.cmd_source

    def team_label(self):
        return self.team().replace('/', ' ').strip()

    def handle_bag(self, prev):
        """The operator starts and stops the bag (start_bag / stop_bag services); here only the name is prepared."""
        r, m = self.recorder, self.manager
        if r is None:
            return
        s = m.state
        if s == RaceState.FINISHED:       # penalties are final 2 s after the last waypoint
            self.result = f'run{m.run_id}_{m.finish_elapsed:.2f}s_{m.tracker.penalty()}pts'
        elif s == RaceState.IDLE and prev == RaceState.STARTED:
            self.result = f'run{m.run_id}_ABORTED_{m.reason}'
        name = r.poll()
        if name:
            self.get_logger().info(f'Bag saved: {r.dir}/{name}')
            self.start_check(name)

    def start_bag_cb(self, request, response):
        del request
        r = self.recorder
        if r is None:
            response.success, response.message = False, 'recording is disabled (record_bag:=false)'
        elif r.busy:
            response.success, response.message = False, 'a bag is already being recorded or closing'
        else:
            r.start()
            self.result = None
            self.last_check = None
            self.get_logger().info('Recording a bag; stop it with /omnirace_telemetry/stop_bag')
            response.success, response.message = True, 'recording'
        return response

    def start_check(self, name):
        """Check a saved bag in a thread: reading it takes seconds and must not stall the scoring loop."""
        if self.checking:
            return False
        self.checking = name
        threading.Thread(target=self._check, args=(name,), daemon=True).start()
        return True

    def _check(self, name):
        path = os.path.join(self.recorder.dir, name)
        try:
            from omnirace_manager.check_bag import check_bag   # imports rosbag2_py: only when needed
            text, summary, ok, runs = check_bag(path)
            with open(os.path.join(path, 'check_report.txt'), 'w') as f:
                f.write(text + '\n\n' + summary + '\n')
        except Exception as exc:  # noqa: BLE001
            ok, summary, runs = None, f'check failed: {exc}', []
        self.last_check = {'bag': name, 'ok': ok, 'summary': summary, 'runs': runs}   # ok: true / false / null (nothing to compare)
        self.checking = None
        self.get_logger().info(f'check_bag: {summary}')

    def check_bag_cb(self, request, response):
        """Check the last saved bag again (it is also checked automatically when the bag is closed)."""
        del request
        r = self.recorder
        if r is None or not r.last_name:
            response.success, response.message = False, 'no saved bag yet'
        elif r.busy:
            response.success, response.message = False, 'stop the bag first'
        elif not self.start_check(r.last_name):
            response.success, response.message = False, 'a check is already running'
        else:
            response.success, response.message = True, 'checking, the result appears on the dashboard'
        return response

    def stop_bag_cb(self, request, response):
        del request
        r = self.recorder
        if r is None or not r.recording:
            response.success, response.message = False, 'no bag is being recorded'
        else:
            r.stop(f'{self.team_label()}_{self.result or "norun"}')
            response.success, response.message = True, 'closing the bag, name follows in the log'
        return response

    def close_bag(self):
        r = self.recorder
        if r is None or not r.busy:
            return
        if not r.pending:
            r.stop(f'{self.team_label()}_{self.result or "INTERRUPTED"}')
        end = time.monotonic() + r.stop_timeout + 2.0
        while r.busy and time.monotonic() < end:
            if r.poll():
                break
            time.sleep(0.2)

    def tick(self):
        with self.lock:
            self._tick()

    def _tick(self):
        now = self.now()
        pose = self.get_pose()
        m = self.manager
        prev = m.state
        m.step(now, pose)
        if m.state != prev:
            self.get_logger().info(f'{prev.value} -> {m.state.value}' + (f' ({m.reason})' if m.reason else ''))
        self.handle_bag(prev)

        if m.state == prev and now - self.last_pub < self.publish_period - 1e-3:
            return                      # scoring runs faster than the dashboard needs
        self.last_pub = now
        source = self.source_name(now)
        data = {
            'team_name': self.team().strip(),
            'boot': self.boot,
            'start_mode': 'command' if self.manager.start_on_command else 'activate',
            'stamp': now,                      # node clock when published
            'pose_stamp': self.pose_stamp,     # stamp of the TF the pose comes from
            'cmd_source': source,
            'cmd_source_topic': CMD_TOPIC,
            'run_id': m.run_id,
            'state': m.state.value,
            'status': m.state.value,
            'elapsed_time': round(m.elapsed(now), 2),
            'penalties': m.penalty_total(),   # null until the run is finished and scored
            'current_wp': m.current_wp(),
            'reached': m.tracker.idx if m.state in (RaceState.STARTED, RaceState.FINISHED) else 0,
            'total_wp': m.tracker.n,
            'tf_ok': pose is not None,
            'pose': None if m.pose is None else {'x': round(m.pose[0], 3), 'y': round(m.pose[1], 3),
                                                 'yaw': round(m.pose[2], 3)},
            'waypoints': self.waypoints_json,
            'cmd_vel': self.cmd_vel,
            'recording': bool(self.recorder and self.recorder.recording),
            'last_bag': self.recorder.last_name if self.recorder else None,
            'check': self.last_check,
            'checking': self.checking,
        }
        self.pub.publish(String(data=json.dumps(data)))


def main(args=None):
    rclpy.init(args=args)
    node = TelemetryNode()
    # two managers publishing the same topic interleave their states (dashboard flickers)
    time.sleep(1.5)
    if node.count_publishers('/omnirace_telemetry') > 1:
        node.get_logger().fatal('another /omnirace_telemetry publisher is running: exiting')
        node.destroy_node()
        rclpy.try_shutdown()
        sys.exit(1)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close_bag()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
