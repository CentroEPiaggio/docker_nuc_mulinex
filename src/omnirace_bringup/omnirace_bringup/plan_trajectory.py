#!/usr/bin/env python3
"""Offline minimum-time trajectory through the Omnirace waypoints (needs casadi, run on the PC).

    python3 plan_trajectory.py ../plans/official_plan.npz

Model identified on the real robot (identification/ident_steps, 2026-11-25): each body velocity follows
the command with a first-order lag `tau`, a steady-state gain `gain` below 1 and a pure delay (the
delay is handled by the node, which publishes the command `delay` seconds early).
Waypoint k is "passed" when the planned path goes within `pass_radius` of its centre (score.m: no
penalty within 5 cm) with the heading within `heading_tol` of the waypoint heading (score.m: 0.3 rad).
The heading is free between waypoints, so the optimiser spends the whole 0.3 rad where it saves time.
The result is sampled at 200 Hz: t, x, y, theta, ux, uy, uw (body-frame command), wp_t (time of each waypoint).
"""

import math
import sys

import casadi as ca
import numpy as np

# identified on the real robot, see the docstring
TAU = (0.055, 0.050, 0.055)      # vx, vy, wz lag [s]
GAIN = (0.925, 0.89, 0.86)       # steady-state speed / command
DELAY = (0.07, 0.085, 0.05)      # pure delay [s] (used by the node, not by the plan)
LIMITS = (0.5, 0.5, 1.0)         # robot command clamp per axis


def unwrap_headings(waypoints):
    out = [waypoints[0][2]]
    for _, _, th in waypoints[1:]:
        d = math.atan2(math.sin(th - out[-1]), math.cos(th - out[-1]))
        out.append(out[-1] + d)       # a 180 degree turn goes counter-clockwise
    return out


def plan(waypoints, pass_radius=0.035, heading_tol=0.25, knots_dt=0.06, tau=TAU, gain=GAIN,
         limits=LIMITS, max_iter=1500, verbose=False):
    n_seg = len(waypoints) - 1
    th_wp = unwrap_headings(waypoints)
    P = np.array([[w[0], w[1]] for w in waypoints])

    # first guess: straight lines at the achievable box speed, heading moved linearly
    t_guess, n_knots = [], []
    for k in range(n_seg):
        d = P[k + 1] - P[k]
        t_tr = max(abs(d[0]) / (limits[0] * gain[0]), abs(d[1]) / (limits[1] * gain[1]))
        t_rot = abs(th_wp[k + 1] - th_wp[k]) / (limits[2] * gain[2])
        t_guess.append(max(t_tr, t_rot, 0.4) * 1.15)
        n_knots.append(max(6, int(round(t_guess[-1] / knots_dt))))

    opti = ca.Opti()
    T = opti.variable(n_seg)
    X, V, U = [], [], []           # per segment: states (3, n+1), body velocities (3, n+1), commands (3, n)
    for k in range(n_seg):
        X.append(opti.variable(3, n_knots[k] + 1))
        V.append(opti.variable(3, n_knots[k] + 1))
        U.append(opti.variable(3, n_knots[k]))
    tau_v = ca.DM(tau)
    gain_v = ca.DM(gain)
    lim = ca.DM(limits)

    def rot(th):
        c, s = ca.cos(th), ca.sin(th)
        return ca.vertcat(ca.horzcat(c, -s), ca.horzcat(s, c))

    cost = 0
    opti.subject_to(X[0][:, 0] == ca.DM([waypoints[0][0], waypoints[0][1], th_wp[0]]))
    opti.subject_to(V[0][:, 0] == 0)
    for k in range(n_seg):
        n = n_knots[k]
        dt = T[k] / n
        a = ca.exp(-dt / tau_v)       # (3,1) exact first-order response for a constant command
        for i in range(n):
            u = U[k][:, i]
            v0, v1 = V[k][:, i], V[k][:, i + 1]
            opti.subject_to(v1 == gain_v * u + (v0 - gain_v * u) * a)
            x0, x1 = X[k][:, i], X[k][:, i + 1]
            vm = gain_v * u + (v0 - gain_v * u) * ca.sqrt(a)           # exact velocity at the middle of the interval
            thm = (x0[2] + x1[2]) / 2
            f0, fm, f1 = rot(x0[2]) @ v0[0:2], rot(thm) @ vm[0:2], rot(x1[2]) @ v1[0:2]
            opti.subject_to(x1[0:2] == x0[0:2] + dt * (f0 + 4 * fm + f1) / 6)   # Simpson
            opti.subject_to(x1[2] == x0[2] + dt * (v0[2] + 4 * vm[2] + v1[2]) / 6)
            opti.subject_to(opti.bounded(-lim, u, lim))
            if i > 0:
                cost += 1e-3 * ca.sumsqr(u - U[k][:, i - 1])
        # end of the segment: pass waypoint k+1
        e = X[k][0:2, n] - ca.DM(P[k + 1])
        opti.subject_to(ca.sumsqr(e) <= pass_radius ** 2)
        opti.subject_to(opti.bounded(th_wp[k + 1] - heading_tol, X[k][2, n], th_wp[k + 1] + heading_tol))
        if k + 1 < n_seg:   # continuity into the next segment
            opti.subject_to(X[k + 1][:, 0] == X[k][:, n])
            opti.subject_to(V[k + 1][:, 0] == V[k][:, n])
        opti.subject_to(T[k] >= 0.2)
        # initial guess
        s = np.linspace(0, 1, n + 1)
        xs = P[k][:, None] + (P[k + 1] - P[k])[:, None] * s
        ths = th_wp[k] + (th_wp[k + 1] - th_wp[k]) * s
        opti.set_initial(X[k], np.vstack([xs, ths]))
        vw = np.vstack([(P[k + 1] - P[k]) / t_guess[k]] * 1).T
        c, sn = np.cos(ths[:-1]), np.sin(ths[:-1])
        vb = np.vstack([c * vw[0] + sn * vw[1], -sn * vw[0] + c * vw[1],
                        np.full(n, (th_wp[k + 1] - th_wp[k]) / t_guess[k])])
        opti.set_initial(V[k], np.hstack([vb, vb[:, -1:]]))
        opti.set_initial(U[k], np.clip(vb / np.array(gain)[:, None], -np.array(limits)[:, None], np.array(limits)[:, None]))
    opti.set_initial(T, t_guess)
    opti.minimize(ca.sum1(T) + cost)
    opti.solver('ipopt', {'expand': True},
                {'max_iter': max_iter, 'tol': 1e-5, 'acceptable_tol': 1e-3, 'print_level': 5 if verbose else 0,
                 'sb': 'yes'})
    sol = opti.solve()
    Tk = np.array(sol.value(T)).reshape(-1)

    # resample at 50 Hz
    ts, xs, us, wp_t = [], [], [], [0.0]
    t_acc = 0.0
    for k in range(n_seg):
        n = n_knots[k]
        Xk, Uk = np.array(sol.value(X[k])).reshape(3, -1), np.array(sol.value(U[k])).reshape(3, -1)
        kt = t_acc + np.linspace(0, Tk[k], n + 1)
        grid = np.arange(0.0, Tk[k], 0.005) + t_acc
        for g in grid:
            i = min(int((g - t_acc) / (Tk[k] / n)), n - 1)
            ts.append(g)
            xs.append([np.interp(g, kt, Xk[j]) for j in range(3)])
            us.append(Uk[:, i])
        t_acc += Tk[k]
        wp_t.append(t_acc)
    ts.append(t_acc)
    xs.append([float(sol.value(X[-1])[0, -1]), float(sol.value(X[-1])[1, -1]), float(sol.value(X[-1])[2, -1])])
    us.append(us[-1])
    xs, us = np.array(xs), np.array(us)
    return {'t': np.array(ts), 'x': xs[:, 0], 'y': xs[:, 1], 'theta': xs[:, 2],
            'ux': us[:, 0], 'uy': us[:, 1], 'uw': us[:, 2], 'wp_t': np.array(wp_t),
            'delay': np.array(DELAY), 'total': t_acc,
            'wps': np.array([[w[0], w[1], th_wp[i]] for i, w in enumerate(waypoints)])}   # waypoint poses, heading unwrapped


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'official_plan.npz'
    # same waypoints as the manager (the scoring rules): imported lazily, ROS is not needed here
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'race_logic', __file__.rsplit('/omnirace_bringup/', 1)[0].rsplit('/src/', 1)[0] + '/src/omnirace_manager/omnirace_manager/race_logic.py')
    rl = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(rl)
    res = plan([(0.0, 0.0, 0.0)] + list(rl.OFFICIAL_WAYPOINTS), verbose=False)   # the robot starts at the origin
    np.savez(out, **res)
    print(f'planned time {res["total"]:.2f} s, samples {len(res["t"])} -> {out}')


if __name__ == '__main__':
    main()
