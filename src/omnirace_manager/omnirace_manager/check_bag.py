"""Official score of a race from its rosbag, with the rules of LEADERBOARD/score.m, compared with the live one.

  ros2 run omnirace_manager check_bag <bag folder>

Pose: /tf world -> base_link (header stamp). Time zero: the activation of the run (recorded by the live telemetry),
so the bag time and the live time are directly comparable. A bag that contains /omnirace_telemetry is split into its
runs (run_id) so one bag can hold several runs. Without telemetry the whole bag is one run and, as in score.m,
time zero is the first /omni_controller/twist_cmd message.
"""
import math
import os
import sys

from omnirace_manager.race_logic import OFFICIAL_WAYPOINTS

XY_TOL, TH_TOL = 0.2, 0.3          # score.m
PRE, POST = 1.0, 3.0               # seconds around a live run when slicing the bag
TIME_TOL = 0.15                    # s: live vs bag time, bag score vs live score, both from the activation


def _ang(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def score_m(waypoints, t_pose, xs, ys, ths, t_cmd):
    """The evaluation of score.m, line by line. Times in seconds; returns rows and totals."""
    start = t_cmd[0]
    t_pose = [t - start for t in t_pose]
    n = len(waypoints)
    reach = [None] * n
    idx = [None] * n
    cur = 0
    for i in range(len(t_pose)):
        if cur >= n:
            break
        wx, wy, wth = waypoints[cur]
        if math.hypot(xs[i] - wx, ys[i] - wy) < XY_TOL and abs(_ang(ths[i], wth)) < TH_TOL:
            reach[cur] = t_pose[i]
            idx[cur] = i
            cur += 1
    rows = []
    for k in range(n):
        if reach[k] is None:
            rows.append({'wp': k + 1, 'reached': False})
            continue
        i0 = idx[k - 1] if k > 0 and idx[k - 1] is not None else 0
        i1 = idx[k + 1] if k < n - 1 and idx[k + 1] is not None else len(t_pose) - 1
        err = min(math.hypot(xs[i] - waypoints[k][0], ys[i] - waypoints[k][1]) for i in range(i0, i1 + 1)) * 100.0
        rows.append({'wp': k + 1, 'reached': True, 'time': reach[k],
                     'partial': reach[k] - (reach[k - 1] if k > 0 else 0.0),
                     'err_cm': err, 'penalty': math.floor(err - 5.0) if err > 5.0 else 0})
    done = [r for r in rows if r['reached']]
    return {'rows': rows, 'reached': len(done), 'total': n,
            'time': done[-1]['time'] if done else None, 'penalty': sum(r['penalty'] for r in done)}


# ---- reading the bag ----
def read_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = None
    for storage in ('sqlite3', 'mcap'):
        try:
            r = rosbag2_py.SequentialReader()
            r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage), rosbag2_py.ConverterOptions('', ''))
            reader = r
            break
        except Exception:  # noqa: BLE001
            continue
    if reader is None:
        raise RuntimeError(f'cannot open the bag {path}')
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    tf, cmd, tele = [], [], []          # tf: (bag time, stamp, x, y, yaw); cmd: bag time; tele: (bag time, dict)
    import json
    while reader.has_next():
        topic, raw, ns = reader.read_next()
        t = ns * 1e-9
        if topic == '/tf' and topic in types:
            for tr in deserialize_message(raw, types[topic]).transforms:
                if tr.header.frame_id == 'world' and tr.child_frame_id == 'base_link':
                    q = tr.transform.rotation
                    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                    tf.append((t, tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9,
                               tr.transform.translation.x, tr.transform.translation.y, yaw))
        elif topic == '/omni_controller/twist_cmd':
            cmd.append(t)
        elif topic == '/omnirace_telemetry' and topic in types:
            try:
                tele.append((t, json.loads(deserialize_message(raw, types[topic]).data)))
            except ValueError:
                pass
    return tf, cmd, tele


def live_runs(tele):
    """Runs seen by the live telemetry: [{run_id, t_a, t_b, live}] from the bag times."""
    runs = {}
    for t, m in tele:
        rid = m.get('run_id', 0)
        if not rid or m.get('state') not in ('STARTED', 'FINISHED'):
            continue
        r = runs.setdefault(rid, {'run_id': rid, 't_a': t, 't_b': t, 'live': None, 'team': m.get('team_name', ''),
                                  't0': m['stamp'] - m['elapsed_time'],   # activation, on the TF clock
                                  'boot': m.get('boot')})
        r['t_b'] = t
        if m['state'] == 'FINISHED' and m.get('penalties') is not None:
            r['live'] = m
    return [runs[k] for k in sorted(runs)]


def _format(res, title):
    out = [title, 'WP\tTime (s)\tPartial (s)\tMin err (cm)\tPenalty']
    for r in res['rows']:
        out.append('%02d\t%8.2f\t%8.2f\t%8.2f\t%6d' % (r['wp'], r['time'], r['partial'], r['err_cm'], r['penalty'])
                   if r['reached'] else '%02d\tNOT REACHED' % r['wp'])
    out.append('TOTAL TIME: %s   PENALTY: %d pts   WAYPOINTS: %d/%d' % (
        '%.2f s' % res['time'] if res['time'] is not None else '-', res['penalty'], res['reached'], res['total']))
    return '\n'.join(out)


def _clock_map(tf):
    """Bag (record) time -> TF stamp time. Identity when both clocks agree (real robot). In simulation the stamps
    are simulated time while the bag is recorded in wall time: interpolate between the (bag time, stamp) pairs."""
    if abs(tf[0][1] - tf[0][0]) < 3600:
        return lambda t: t
    import bisect
    bag = [r[0] for r in tf]
    def to_stamp(t):
        i = min(max(bisect.bisect_left(bag, t), 1), len(tf) - 1)
        (t0, s0), (t1, s1) = tf[i - 1][:2], tf[i][:2]
        return s0 + (s1 - s0) * (t - t0) / (t1 - t0) if t1 > t0 else s0
    return to_stamp


def check_bag(path, waypoints=OFFICIAL_WAYPOINTS):
    """Returns (report text, one-line summary, verdict, results). results: the score recomputed from the bag for each
    run, [{run_id, boot, time, pen, wp}], so that the leaderboard can take the correct value. Verdict: True = bag and live agree, False = they differ,
    None = nothing to compare (norun, aborted run, empty bag): the summary is informational."""
    tf, cmd, tele = read_bag(path)
    if not tf or not cmd:
        return 'no /tf (world->base_link) or no /omni_controller/twist_cmd in the bag', 'bag has no pose or commands', None, []
    to_stamp = _clock_map(tf)
    runs = live_runs(tele) or [{'run_id': None, 't_a': tf[0][0], 't_b': tf[-1][0], 'live': None, 'team': ''}]
    text, lines, verdicts, results = [], [], [], []
    for run in runs:
        lo, hi = (run['t_a'] - PRE, run['t_b'] + POST) if run['run_id'] else (-math.inf, math.inf)
        c = [t for t in cmd if lo <= t <= hi]
        p = [r for r in tf if lo <= r[0] <= hi]
        label = 'run %s' % run['run_id'] if run['run_id'] else 'whole bag'
        if not c or not p:
            text.append(f'{label}: no commands or poses in the run window')
            lines.append(f'{label}: nothing to check')
            continue
        res = score_m(waypoints, [r[1] for r in p], [r[2] for r in p], [r[3] for r in p], [r[4] for r in p],
                      [run['t0']] if run['run_id'] else [to_stamp(t) for t in c])   # time zero: the activation
        text.append(_format(res, f'===== {label} {run["team"]} ====='))
        if run['run_id']:
            results.append({'run_id': run['run_id'], 'boot': run.get('boot'), 'time': res['time'], 'pen': res['penalty'],
                            'wp': res['reached']})
        live = run['live']
        if live is None:
            lines.append(f'{label}: no finished run to compare, bag has {res["reached"]}/{res["total"]} waypoints, '
                         f'{res["penalty"]} pts')
            continue
        d_time = live['elapsed_time'] - (res['time'] if res['time'] is not None else float('nan'))
        same_pen = live['penalties'] == res['penalty']
        same_wp = live.get('reached') == res['reached']
        ok = same_pen and same_wp and abs(d_time) <= TIME_TOL
        verdicts.append(ok)
        text.append('LIVE: %.2f s, %s pts, %s wp | time diff: %+.2f s | %s' % (
                        live['elapsed_time'], live['penalties'], live.get('reached'), d_time,
                        'MATCH' if ok else 'MISMATCH'))
        lines.append('%s: %s - bag %.2f s + %d pts, live %.2f s + %s pts' % (
            label, 'OK' if ok else 'MISMATCH', res['time'] if res['time'] is not None else float('nan'),
            res['penalty'], live['elapsed_time'], live['penalties']))
    verdict = False if False in verdicts else (True if verdicts else None)
    return '\n\n'.join(text), ' | '.join(lines), verdict, results


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print('usage: ros2 run omnirace_manager check_bag <bag folder>')
        return 2
    text, summary, ok, _ = check_bag(argv[0])
    print(text)
    print('\n' + summary)
    try:
        with open(os.path.join(argv[0], 'check_report.txt'), 'w') as f:
            f.write(text + '\n\n' + summary + '\n')
    except OSError:
        pass
    return 1 if ok is False else 0


if __name__ == '__main__':
    sys.exit(main())
