"""Omnirace race logic without ROS: waypoint tracking and the race state machine.

The waypoint rules are the ones of LEADERBOARD/score.m, so the live numbers agree with the
official report: waypoints are reached in order within 0.2 m and 0.3 rad, the penalty of a
waypoint is floor(min_error_cm - 5) when the minimum error is above 5 cm, and the total time
runs from the first command to the instant the last waypoint is reached.
"""
import math
from enum import Enum

# Official track, x [m], y [m], theta [deg]: the 32 original waypoints scaled by 0.85 toward the
# start (0, 0) and rounded to 0.1 m, headings unchanged. Same list as matlab/omnirace_waypoints.m.
OFFICIAL_DEG = [
    (0.9, 0.9, -90), (1.1, 0.4, -45), (1.5, 0.2, 0), (1.9, 0.4, 45),
    (2.1, 0.9, 60), (2.3, 1.3, 45), (2.8, 1.5, 0), (3.2, 1.3, -45),
    (3.4, 0.9, -90), (3.2, 0.4, -120), (2.8, 0.2, 180), (2.3, 0.4, 120),
    (2.1, 0.9, 120), (1.9, 1.3, 135), (1.5, 1.5, 180), (1.1, 1.3, -120),
    (0.9, 0.9, -90), (0.9, 0.4, 90), (0.6, 1.7, 60), (1.1, 2.1, 0),
    (1.7, 1.7, 45), (1.7, 2.1, -60), (2.3, 2.1, -180), (3.0, 1.9, 150),
    (3.4, 1.5, 135), (3.6, 1.1, 90), (3.4, 0.6, 0), (3.0, 0.6, 180),
    (2.6, 0.9, 150), (2.1, 1.1, -165), (1.3, 1.1, 90), (0.0, 1.7, 0),
]
OFFICIAL_WAYPOINTS = [(x, y, math.radians(t)) for x, y, t in OFFICIAL_DEG]


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class WaypointTracker:
    """Progress along the waypoints, with the same rules as score.m."""

    def __init__(self, waypoints, xy_tol=0.2, theta_tol=0.3):
        self.waypoints = list(waypoints)
        self.n = len(self.waypoints)
        self.xy_tol = xy_tol
        self.theta_tol = theta_tol
        self.reset()

    def reset(self):
        self.idx = 0                      # next waypoint to reach
        self.reach_time = [None] * self.n  # seconds from the start of the run
        self.min_err = [math.inf] * self.n  # metres

    @property
    def done(self):
        return self.idx >= self.n

    @property
    def finish_time(self):
        return self.reach_time[-1] if self.done else None

    def _touch(self, x, y):
        # Waypoint k is scored on the samples between the reach of k-1 and the reach of k+1.
        for j in (self.idx - 1, self.idx):
            if 0 <= j < self.n:
                wx, wy, _ = self.waypoints[j]
                self.min_err[j] = min(self.min_err[j], math.hypot(x - wx, y - wy))

    def update(self, x, y, yaw, t):
        """Feed one pose sample taken t seconds after the start. Returns True when all are reached."""
        self._touch(x, y)
        if not self.done:
            wx, wy, wth = self.waypoints[self.idx]
            if (math.hypot(x - wx, y - wy) < self.xy_tol
                    and abs(normalize_angle(yaw - wth)) < self.theta_tol):
                self.reach_time[self.idx] = t
                self.idx += 1
                self._touch(x, y)
        return self.done

    def penalty(self, upto=None):
        """Penalty points of the first `upto` waypoints (default: all reached so far)."""
        total = 0
        for k in range(self.idx if upto is None else min(upto, self.idx)):
            cm = self.min_err[k] * 100.0
            if cm > 5.0:
                total += math.floor(cm - 5.0)
        return total


FROZEN_HOLD = 0.3   # s: longer than one telemetry period (50 ms), so the final result is always published


class RaceState(Enum):
    IDLE = 'IDLE'
    READY = 'READY'
    STARTED = 'STARTED'
    FINISHED = 'FINISHED'


class RaceManager:
    """IDLE -> READY (at the start pose for ready_delay) -> STARTED -> FINISHED.

    The run starts, and its clock with it, when the caller invokes activate() (the activate service).
    With start_on_command=True it starts instead at the first non-zero command, as before.
    Time is whatever the caller passes in, in seconds. The caller reports commands with on_cmd().
    """

    def __init__(self, waypoints, xy_tol=0.2, theta_tol=0.3, ready_delay=5.0, idle_timeout=5.0,
                 origin_xy_tol=0.15, origin_theta_tol=0.2, x_range=(-0.5, 5.0), y_range=(-3.5, 3.5),
                 leave_dist=0.5, score_window=2.0, start_on_command=False):
        self.tracker = WaypointTracker(waypoints, xy_tol, theta_tol)
        self.ready_delay = ready_delay
        self.idle_timeout = idle_timeout
        self.origin_xy_tol = origin_xy_tol
        self.origin_theta_tol = origin_theta_tol
        self.x_range = x_range
        self.y_range = y_range
        self.leave_dist = leave_dist
        self.start_on_command = start_on_command
        self.score_window = score_window   # s after the last waypoint during which its error is still scored
        self.run_id = 0
        self.reason = ''
        self.pose = None
        self.reset('start')

    def reset(self, reason):
        self.state = RaceState.IDLE
        self.reason = reason
        self.hold_since = None      # since when the robot stands on the start pose
        self.first_moving = None    # first command above epsilon seen while READY
        self.last_moving = None     # last command above epsilon
        self.start_time = None
        self.finish_elapsed = 0.0
        self.finish_xy = None
        self.finish_now = None
        self.frozen = False
        self.frozen_at = None       # when the result became final; it stays visible a moment before the reset
        self.tracker.reset()

    def on_cmd(self, now, moving):
        if not moving:
            return
        self.last_moving = now
        if self.start_on_command and self.state == RaceState.READY and self.first_moving is None:
            self.first_moving = now

    def _at_origin(self, x, y, yaw):
        return (abs(x) <= self.origin_xy_tol and abs(y) <= self.origin_xy_tol
                and abs(normalize_angle(yaw)) <= self.origin_theta_tol)

    def can_start(self):
        """A run can start from IDLE or READY, with the robot on the start pose."""
        return (self.state in (RaceState.IDLE, RaceState.READY) and self.pose is not None
                and self._at_origin(*self.pose))

    def activate(self, now):
        """Start the run at time `now`. False if the robot is not on the start pose or a run is going."""
        if not self.can_start():
            return False
        x, y, yaw = self.pose
        self.state = RaceState.STARTED
        self.run_id += 1
        self.start_time = self.last_moving = now
        self.first_moving = None
        self.frozen = False
        self.tracker.reset()
        self.tracker.update(x, y, yaw, 0.0)
        return True

    def stop(self, now):
        """End a running run now (e.g. the robot is stuck): only the waypoints reached so far count."""
        if self.state != RaceState.STARTED:
            return False
        self.state = RaceState.FINISHED
        self.finish_elapsed = now - self.start_time
        self.finish_xy = self.pose[:2]
        self.finish_now = now
        self.frozen = True
        self.frozen_at = now
        return True

    def step(self, now, pose):
        """Advance with the latest pose (x, y, yaw), or None when there is no TF."""
        if pose is None:
            return
        self.pose = pose
        x, y, yaw = pose
        s = self.state

        if s == RaceState.IDLE:
            if self._at_origin(x, y, yaw):
                if self.hold_since is None:
                    self.hold_since = now
                elif now - self.hold_since >= self.ready_delay:
                    self.state = RaceState.READY
                    self.first_moving = None
            else:
                self.hold_since = None

        elif s == RaceState.READY:
            if not self._at_origin(x, y, yaw):
                self.reset('pushed out of the start pose')
            elif self.first_moving is not None:
                self.state = RaceState.STARTED
                self.run_id += 1
                self.start_time = self.first_moving
                self.last_moving = self.first_moving
                self.tracker.reset()
                self.tracker.update(x, y, yaw, now - self.start_time)

        elif s == RaceState.STARTED:
            if self.tracker.update(x, y, yaw, now - self.start_time):
                self.state = RaceState.FINISHED
                self.finish_elapsed = self.tracker.finish_time
                self.finish_xy = (x, y)
                self.finish_now = now
            elif not (self.x_range[0] <= x <= self.x_range[1] and self.y_range[0] <= y <= self.y_range[1]):
                self.reset('out of bounds')
            elif now - self.last_moving > self.idle_timeout:
                self.reset('no command for %.0f s' % self.idle_timeout)

        elif s == RaceState.FINISHED:
            if self.frozen:
                pass
            elif now - self.finish_now <= self.score_window:   # the last waypoint is still scored for a short while, then frozen
                self.tracker.update(x, y, yaw, self.finish_elapsed)
            else:
                self.frozen = True
                self.frozen_at = now
            left = self._at_origin(x, y, yaw) or math.hypot(x - self.finish_xy[0], y - self.finish_xy[1]) > self.leave_dist
            # An overshoot inside the scoring window must not lose the result: reset only after the final result
            # has been on screen (published) for FROZEN_HOLD seconds.
            if left and self.frozen and now - self.frozen_at >= FROZEN_HOLD:
                self.reset('robot moved away from the finish')

    def penalty_total(self):
        """Total penalty points, only once the run is over and scored; None before. They are not shown
        during the run: the error of the newest waypoint can still shrink until the next one is reached."""
        return self.tracker.penalty() if self.frozen else None

    def elapsed(self, now):
        if self.state == RaceState.STARTED:
            return now - self.start_time
        if self.state == RaceState.FINISHED:
            return self.finish_elapsed
        return 0.0

    def current_wp(self):
        if self.state in (RaceState.STARTED, RaceState.FINISHED):
            return min(self.tracker.idx + 1, self.tracker.n)
        return 0
