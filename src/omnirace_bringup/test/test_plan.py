import os

import numpy as np

PLAN = os.path.join(os.path.dirname(__file__), '..', 'plans', 'official_plan.npz')


def test_plan_is_consistent():
    d = np.load(PLAN)
    assert d['wps'].shape == (33, 3) and d['wp_t'].shape == (33,)     # start + 32 waypoints
    assert np.all(np.diff(d['wp_t']) > 0.2) and abs(d['wp_t'][-1] - d['total']) < 1e-6
    assert abs(d['ux']).max() <= 0.5 + 1e-9 and abs(d['uy']).max() <= 0.5 + 1e-9 and abs(d['uw']).max() <= 1.0 + 1e-9
    for k in range(1, 33):    # the planned path goes through every waypoint (radius 1.2 cm in the plan)
        i = np.argmin(abs(d['t'] - d['wp_t'][k]))
        assert np.hypot(d['x'][i] - d['wps'][k][0], d['y'][i] - d['wps'][k][1]) < 0.03
        assert abs(d['theta'][i] - d['wps'][k][2]) <= 0.25 + 1e-3
