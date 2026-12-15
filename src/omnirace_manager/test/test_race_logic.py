import math

from omnirace_manager.race_logic import OFFICIAL_WAYPOINTS, RaceManager, RaceState, WaypointTracker


def run(manager, poses, dt=0.05, t0=0.0, moving=True):
    """Feed poses at dt, reporting a nonzero command at every step."""
    t = t0
    for p in poses:
        manager.on_cmd(t, moving)
        manager.step(t, p)
        t += dt
    return t


def drive_all(manager, t, dt=0.05):
    """Visit every waypoint exactly, one sample each."""
    for x, y, th in OFFICIAL_WAYPOINTS:
        t = run(manager, [(x, y, th)], dt, t)
    return t


def to_started(m):
    t = run(m, [(0, 0, 0)] * 120, t0=0.0, moving=False)   # 6 s at the start pose -> READY
    assert m.state == RaceState.READY
    assert m.activate(t)                                   # activate service -> STARTED, clock starts here
    assert m.state == RaceState.STARTED
    return t


def test_list_is_the_official_one():
    assert len(OFFICIAL_WAYPOINTS) == 32
    assert OFFICIAL_WAYPOINTS[0][:2] == (0.9, 0.9) and OFFICIAL_WAYPOINTS[-1][:2] == (0.0, 1.7)


def test_tracker_order_and_tolerance():
    tr = WaypointTracker(OFFICIAL_WAYPOINTS)
    x, y, th = OFFICIAL_WAYPOINTS[1]
    tr.update(x, y, th, 1.0)                    # waypoint 2 first: must not count
    assert tr.idx == 0
    x, y, th = OFFICIAL_WAYPOINTS[0]
    tr.update(x + 0.21, y, th, 2.0)             # outside 0.2 m
    tr.update(x, y, th + 0.31, 2.1)             # outside 0.3 rad
    assert tr.idx == 0
    tr.update(x + 0.19, y, th + 0.29, 2.2)
    assert tr.idx == 1 and tr.reach_time[0] == 2.2


def test_penalty_is_floor_above_5cm():
    tr = WaypointTracker([(1.0, 0.0, 0.0), (2.0, 0.0, 0.0)])
    tr.update(1.0 + 0.121, 0.0, 0.0, 1.0)       # reach at 12.1 cm
    tr.update(1.0 + 0.087, 0.0, 0.0, 1.1)       # closest: 8.7 cm -> floor(3.7)=3
    tr.update(2.0, 0.0, 0.0, 2.0)               # next reached, window of waypoint 1 ends
    assert tr.idx == 2
    assert tr.penalty() == 3
    tr2 = WaypointTracker([(1.0, 0.0, 0.0)])
    tr2.update(1.04, 0.0, 0.0, 1.0)             # 4 cm: no penalty
    assert tr2.penalty() == 0


def test_full_run_finishes_at_last_waypoint_time():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    t = to_started(m)
    t_end = drive_all(m, t)
    assert m.state == RaceState.FINISHED
    assert m.tracker.penalty() == 0
    # elapsed is frozen at the instant of the last waypoint, not at the end of the commands
    assert abs(m.finish_elapsed - (t_end - 0.05 - t)) < 1e-6
    assert m.elapsed(t_end + 100) == m.finish_elapsed


def test_short_pause_does_not_abort_a_run():
    # Old behaviour: any tick without command after 5 s from the start reset the run to IDLE.
    m = RaceManager(OFFICIAL_WAYPOINTS)
    t = to_started(m)
    t = run(m, [(0.5, 0.5, 0)] * 200, t0=t + 10)           # 10 s of running
    run(m, [(0.5, 0.5, 0)] * 5, t0=t, moving=False)        # a quarter second of zero commands
    assert m.state == RaceState.STARTED


def test_no_command_for_5s_aborts():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    t = to_started(m)
    run(m, [(0.5, 0.5, 0)] * 140, t0=t, moving=False)      # 7 s without commands
    assert m.state == RaceState.IDLE


def test_out_of_bounds_and_pushed_out():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    t = to_started(m)
    run(m, [(6.0, 0.0, 0)], t0=t)
    assert m.state == RaceState.IDLE
    m2 = RaceManager(OFFICIAL_WAYPOINTS)
    run(m2, [(0, 0, 0)] * 120, moving=False)
    run(m2, [(1.0, 0.0, 0)], t0=7.0, moving=False)
    assert m2.state == RaceState.IDLE


def test_last_waypoint_is_scored_for_2s_then_frozen():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    t = to_started(m)
    t = drive_all(m, t)
    x, y, th = OFFICIAL_WAYPOINTS[-1]
    t = run(m, [(x + 0.15, y, th)] * 20, t0=t)             # 1 s at 15 cm: inside the window
    t = run(m, [(x + 0.15, y, th)] * 60, t0=t)             # past 2 s
    assert m.penalty_total() is not None and m.state == RaceState.FINISHED
    before = m.penalty_total()
    run(m, [(x, y, th)] * 20, t0=t)                        # perfect pose after the window: ignored
    assert m.penalty_total() == before


def test_penalty_is_hidden_until_the_run_is_scored():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    t = to_started(m)
    x, y, th = OFFICIAL_WAYPOINTS[0]
    t = run(m, [(x + 0.15, y, th)], t0=t)            # reached at 15 cm: provisional only
    assert m.tracker.penalty() == 10 and m.penalty_total() is None
    t = run(m, [(x + 0.01, y, th)], t0=t)            # got closer: the provisional value drops, nothing was lost
    assert m.tracker.penalty() == 0
    x, y, th = OFFICIAL_WAYPOINTS[1]
    run(m, [(x, y, th)], t0=t)                       # next reached
    assert m.penalty_total() is None                 # nothing is shown before the end


def test_finished_stays_until_robot_leaves():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    t = to_started(m)
    t = drive_all(m, t)
    x, y, th = OFFICIAL_WAYPOINTS[-1]
    t = run(m, [(x, y, th)] * 20, t0=t)                    # still commanding small corrections
    assert m.state == RaceState.FINISHED
    run(m, [(x + 0.6, y, th)], t0=t)                       # leaves inside the 2 s window: result is kept
    assert m.state == RaceState.FINISHED
    t = run(m, [(x, y, th)] * 50, t0=t + 3.0)              # window over
    run(m, [(x + 0.6, y, th)], t0=t)
    assert m.state == RaceState.IDLE


def test_run_starts_at_activate_not_at_first_command():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    run(m, [(0, 0, 0)] * 120, moving=False)                # READY
    run(m, [(0, 0, 0)] * 40, t0=6.0, moving=True)          # commands alone do not start it
    assert m.state == RaceState.READY
    assert m.activate(8.0)
    assert m.state == RaceState.STARTED and m.start_time == 8.0
    assert m.elapsed(10.5) == 2.5
    assert not m.activate(9.0)                             # already running


def test_activate_needs_the_start_pose():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    run(m, [(1.0, 1.0, 0)], moving=False)
    assert not m.can_start() and not m.activate(1.0)
    run(m, [(0.05, 0.0, 0.0)], t0=1.0, moving=False)       # idle but on the start pose: allowed, no 5 s wait
    assert m.activate(2.0)


def test_start_on_command_keeps_the_old_behaviour():
    m = RaceManager(OFFICIAL_WAYPOINTS, start_on_command=True)
    t = run(m, [(0, 0, 0)] * 120, moving=False)
    run(m, [(0, 0, 0)], t0=t, moving=True)
    assert m.state == RaceState.STARTED


def test_commands_before_ready_do_not_start_the_run():
    m = RaceManager(OFFICIAL_WAYPOINTS)
    run(m, [(0, 0, 0)] * 40, moving=True)                  # moving commands while IDLE
    assert m.state == RaceState.IDLE
    run(m, [(0, 0, 0)] * 80, t0=2.0, moving=False)
    assert m.state == RaceState.READY
    assert m.first_moving is None


# ---- bag recorder, with a stand-in recorder that closes its folder on SIGINT ----
import os
import sys
import time

from omnirace_manager.bag_recorder import BagRecorder, safe

FAKE = r'''
import os, signal, sys, time
path = sys.argv[1]
os.makedirs(path)
signal.signal(signal.SIGINT, lambda *a: (open(os.path.join(path, "metadata.yaml"), "w").write("ok"), sys.exit(0)))
while True:
    time.sleep(0.05)
'''


def fake_cmd(path, topics):
    return [sys.executable, '-c', FAKE, path]


def finish(rec, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        name = rec.poll()
        if name or not rec.busy:
            return name
        time.sleep(0.05)
    raise AssertionError('recorder did not stop')


def started(tmp_path):
    rec = BagRecorder(str(tmp_path), ['/tf'], command=fake_cmd)
    assert rec.start()
    for _ in range(100):                      # wait for the stand-in to create its folder
        if os.path.isdir(rec.tmp):
            break
        time.sleep(0.02)
    return rec


def test_bag_is_renamed_after_the_result(tmp_path):
    rec = started(tmp_path)
    assert rec.recording and os.path.basename(rec.tmp).startswith('.rec_')
    rec.stop('Team A_run3_52.31s_4pts')
    name = finish(rec)
    assert name.endswith('_Team_A_run3_52.31s_4pts')
    assert os.path.isfile(tmp_path / name / 'metadata.yaml')
    assert not any(p.name.startswith('.rec_') for p in tmp_path.iterdir())


def test_bag_without_a_run_is_deleted(tmp_path):
    rec = started(tmp_path)
    rec.stop(None)
    assert finish(rec) is None
    assert list(tmp_path.iterdir()) == []


def test_same_second_name_does_not_overwrite(tmp_path):
    names = []
    for _ in range(2):
        rec = started(tmp_path)
        rec.stamp = '20260101_000000'
        rec.stop('x')
        names.append(finish(rec))
        rec.stamp = None
    assert sorted(names) == ['20260101_000000_x', '20260101_000000_x_2']


def test_safe_names():
    assert safe('/Omnirace Test/ç') == 'Omnirace_Test'
    assert safe('') == 'unknown'


# ---- check_bag: the score.m evaluation, and agreement with the live tracker ----
import random

from omnirace_manager.check_bag import score_m


def path(offsets, per_leg=8):
    """Poses through all waypoints; offsets[k] shifts the pass of waypoint k sideways (metres)."""
    pts = [(0.0, 0.0, 0.0)]
    for k, (x, y, th) in enumerate(OFFICIAL_WAYPOINTS):
        pts.append((x + offsets.get(k, 0.0), y, th))
    out = []
    for a, b in zip(pts, pts[1:]):
        for i in range(1, per_leg + 1):
            f = i / per_leg
            out.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f))
    return out


def test_score_m_clean_run_and_time_zero_is_first_command():
    p = path({})
    t = [10.0 + 0.1 * i for i in range(len(p))]
    res = score_m(OFFICIAL_WAYPOINTS, t, [q[0] for q in p], [q[1] for q in p], [q[2] for q in p], [10.0])
    assert res['reached'] == 32 and res['penalty'] == 0
    assert abs(res['time'] - (t[-1] - 10.0)) < 0.35          # reaches the last waypoint just before the final sample


def test_score_m_penalty_and_unreached():
    p = path({4: 0.0987})                                     # waypoint 5 passed ~10 cm away
    t = [0.1 * i for i in range(len(p))]
    res = score_m(OFFICIAL_WAYPOINTS, t, [q[0] for q in p], [q[1] for q in p], [q[2] for q in p], [0.0])
    assert res['penalty'] >= 3 and res['rows'][4]['penalty'] == res['penalty']
    short = score_m(OFFICIAL_WAYPOINTS, t[:40], [q[0] for q in p[:40]], [q[1] for q in p[:40]], [q[2] for q in p[:40]], [0.0])
    assert short['reached'] < 32 and not short['rows'][-1]['reached']


def test_live_tracker_agrees_with_score_m():
    rnd = random.Random(7)
    for _ in range(20):
        offs = {rnd.randrange(32): rnd.uniform(-0.12, 0.12) for _ in range(6)}
        p = path(offs)
        t = [0.02 * i for i in range(len(p))]
        ref = score_m(OFFICIAL_WAYPOINTS, t, [q[0] for q in p], [q[1] for q in p], [q[2] for q in p], [0.0])
        tr = WaypointTracker(OFFICIAL_WAYPOINTS)
        for (x, y, th), ti in zip(p, t):
            tr.update(x, y, th, ti)
        assert tr.idx == ref['reached']
        assert tr.penalty() == ref['penalty'], offs


def test_stop_ends_run_with_reached_waypoints_only():
    wps = [(1.0, 0.0, 0.0), (1.5, 0.0, 0.0)]
    m = RaceManager(wps, ready_delay=0.0, x_range=(-5, 5), y_range=(-5, 5))
    m.step(0.0, (0.0, 0.0, 0.0)); m.step(0.1, (0.0, 0.0, 0.0))
    assert m.activate(1.0)
    m.step(2.0, (1.1, 0.0, 0.0))            # waypoint 1 reached 10 cm off the centre: 5 pts
    assert m.stop(3.0) and m.state == RaceState.FINISHED and m.frozen
    assert m.elapsed(9.0) == 2.0 and m.tracker.idx == 1
    assert m.penalty_total() == 5
    m.step(3.5, (1.5, 0.0, 0.0))            # frozen: reaching waypoint 2 afterwards does not count
    assert m.tracker.idx == 1
    assert not m.stop(4.0)                  # no run in progress


def test_overshoot_does_not_lose_the_result():
    wps = [(1.0, 0.0, 0.0)]
    m = RaceManager(wps, ready_delay=0.0, x_range=(-5, 5), y_range=(-5, 5))
    m.step(0.0, (0.0, 0.0, 0.0)); m.step(0.1, (0.0, 0.0, 0.0))
    assert m.activate(1.0)
    m.step(2.0, (1.0, 0.0, 0.0))                        # last waypoint reached, FINISHED
    assert m.state == RaceState.FINISHED
    m.step(3.0, (3.0, 0.0, 0.0))                        # overshoot: far away, window still open
    assert m.state == RaceState.FINISHED and m.penalty_total() is None
    m.step(4.1, (3.0, 0.0, 0.0))                        # window closes while the robot is already far
    assert m.state == RaceState.FINISHED and m.penalty_total() is not None   # the result is published first
    m.step(4.5, (3.0, 0.0, 0.0))
    assert m.state == RaceState.IDLE


def test_check_bag_without_a_run_is_informational(monkeypatch):
    from omnirace_manager import check_bag as cb
    monkeypatch.setattr(cb, 'read_bag', lambda path: ([], [], []))                       # empty bag
    assert cb.check_bag('x')[2] is None
    tf = [(100.0 + i * 0.01, 100.0 + i * 0.01, 0.0, 0.0, 0.0) for i in range(50)]
    monkeypatch.setattr(cb, 'read_bag', lambda path: (tf, [100.0], []))                  # robot never left, no telemetry
    text, summary, verdict, results = cb.check_bag('x')
    assert verdict is None and 'no finished run' in summary and '0/32' in summary and results == []
