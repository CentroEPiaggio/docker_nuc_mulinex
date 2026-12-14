"""One rosbag per run, named after the result. No ROS import: it only drives `ros2 bag record`.

The bag is recorded in a hidden folder (.rec_<stamp>) and renamed when the run ends, because the
name contains the result: <stamp>_<team>_run<N>_<time>s_<pts>pts. Aborted runs keep their bag with
ABORTED_<reason> in the name; a bag that never became a run (robot pushed away while READY) is deleted.
"""
import os
import re
import shutil
import signal
import subprocess
import time


def safe(text):
    return re.sub(r'[^A-Za-z0-9._-]+', '_', str(text)).strip('_') or 'unknown'


def ros2_bag_command(path, topics):
    return ['ros2', 'bag', 'record', '-o', path] + list(topics)


class BagRecorder:
    def __init__(self, bag_dir, topics, command=ros2_bag_command, stop_timeout=15.0):
        self.dir = os.path.expanduser(bag_dir)
        self.topics = list(topics)
        self.command = command
        self.stop_timeout = stop_timeout
        self.proc = None
        self.tmp = None
        self.stamp = None
        self.pending = None      # (suffix or None, deadline) while the recorder is shutting down
        self.last_name = None    # final folder name of the last finished bag

    @property
    def recording(self):
        return self.proc is not None and self.pending is None

    @property
    def busy(self):
        return self.proc is not None

    def start(self):
        if self.proc is not None:
            return False
        os.makedirs(self.dir, exist_ok=True)
        self.stamp = time.strftime('%Y%m%d_%H%M%S')
        self.tmp = os.path.join(self.dir, '.rec_' + self.stamp)
        shutil.rmtree(self.tmp, ignore_errors=True)
        self.proc = subprocess.Popen(self.command(self.tmp, self.topics), start_new_session=True,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return True

    def stop(self, suffix):
        """Ask the recorder to close. suffix names the bag after the date; None deletes it."""
        if self.proc is None or self.pending is not None:
            return
        self.pending = (suffix, time.monotonic() + self.stop_timeout)
        try:
            os.killpg(self.proc.pid, signal.SIGINT)    # ros2 bag finalizes metadata.yaml on SIGINT
        except ProcessLookupError:
            pass

    def poll(self):
        """Call often. Returns the final folder name once a stop has completed, else None."""
        if self.pending is None:
            return None
        suffix, deadline = self.pending
        if self.proc.poll() is None:
            if time.monotonic() > deadline:
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            return None
        tmp, stamp = self.tmp, self.stamp
        self.proc = None
        self.pending = None
        if suffix is None or not os.path.isdir(tmp):
            shutil.rmtree(tmp, ignore_errors=True)
            return None
        base = '%s_%s' % (stamp, safe(suffix))
        name, n = base, 2
        while os.path.exists(os.path.join(self.dir, name)):
            name, n = '%s_%d' % (base, n), n + 1
        os.rename(tmp, os.path.join(self.dir, name))
        self.last_name = name
        return name
