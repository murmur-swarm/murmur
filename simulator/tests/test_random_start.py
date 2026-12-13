"""Tests of the additional-experiment code (random start, heading states)."""
import math

import numpy as np

from simulator.experiments import campaign
from simulator.experiments.ekf_ladder_diagnostic import build_runner
from simulator.experiments.random_start import best_rigid_fit, classical_mds, rot2, shared_assignment
from simulator.estimation.swarm_ekf_heading import heading_filter_like


def _layout(n=7, seed=3):
    rng = np.random.default_rng(seed)
    return rng.uniform(-3, 3, size=(n, 2))


def test_mds_recovers_shape_up_to_rotation_and_mirror():
    x = _layout()
    d = np.linalg.norm(x[:, None] - x[None], axis=2)
    y = classical_mds(d, 2)
    theta, mirrored, res = best_rigid_fit(y, x)
    assert res < 1e-9


def test_rigid_fit_finds_rotation_and_mirror():
    x = _layout()
    for theta in (0.3, 2.5, -1.7):
        for mirrored in (False, True):
            src = x * np.array([1.0, -1.0]) if mirrored else x
            dst = (src @ rot2(theta).T) + np.array([1.0, -2.0])
            got_theta, got_mirror, res = best_rigid_fit(x, dst)
            assert got_mirror == mirrored and res < 1e-9
            assert abs((got_theta - theta + math.pi) % (2 * math.pi) - math.pi) < 1e-9


def test_shared_assignment_identity_and_permutation():
    t = np.zeros((6, 3))
    t[:, :2] = _layout(6, seed=11)     # irregular: no symmetric re-labelling
    assert shared_assignment(t, t, 2) == list(range(6))
    perm = [2, 0, 1, 5, 3, 4]
    est = t[perm]                      # drone i sits at slot perm[i]
    assert shared_assignment(est, t, 2) == perm


def _heading_filter():
    case = campaign.make_case("layers:6", 1, 5.0, spacing_m=3.0, preset="paper")
    runner, engine = build_runner(case)
    f0 = engine.swarm_filters[0]
    init = np.asarray(runner.simulation_inputs.targets.desired_points, float)
    f = heading_filter_like(f0, initial_positions=init[:, :3], heading_std_rad=0.5, heading_walk=1e-3)
    rng = np.random.default_rng(1)
    f.x = f.x + 0.05 * rng.normal(size=f.x.size)
    f.accelerations = rng.normal(0, 0.3, size=f.accelerations.shape)
    return f0, f


def _pred(f, x, dt=0.05):
    g = f.copy()
    g.x = x.copy()
    g.filter_time_s = 0.0
    g._oc_pre_update_state = None
    g.predict_mean_to(dt)
    return g.x


def test_heading_generator_is_a_symmetry():
    _, f = _heading_filter()
    n = f.rotation_generator()
    eps = 1e-6
    d = (_pred(f, f.x + eps * n) - _pred(f, f.x)) / eps
    after = f.copy()
    after.x = _pred(f, f.x)
    assert np.linalg.norm(d - after.rotation_generator()) / np.linalg.norm(n) < 1e-6


def test_heading_transition_matches_finite_differences():
    _, f = _heading_filter()
    F0, Q0, B, Tz = f._gm_transition(0.05)
    F, _ = f._augment(F0, Q0, 0.05, f.x[f._core:].copy())
    J = np.zeros_like(F)
    for i in range(f.x.size):
        e = np.zeros(f.x.size)
        e[i] = 1e-6
        J[:, i] = (_pred(f, f.x + e) - _pred(f, f.x - e)) / 2e-6
    assert np.max(np.abs(J - F)) < 1e-6


def test_zero_headings_reproduce_base_filter_mean():
    f0, f = _heading_filter()
    f.x[f._core:] = 0.0
    base = f0.copy()
    base.x = f.x[: f._core].copy()
    base.accelerations = f.accelerations.copy()
    base.filter_time_s = 0.0
    base._oc_pre_update_state = None
    base.predict_mean_to(0.05)
    assert np.allclose(_pred(f, f.x)[: f._core], base.x, atol=1e-12)
