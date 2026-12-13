"""Checks behind the paper's error analysis of the interleaved exchange."""

from __future__ import annotations

from decimal import Decimal

import pytest

import ilv_error_analysis as ea

STATIC_I = ea.trajectory((0, 0, 0))


@pytest.mark.parametrize("k", range(ea.CAP))
@pytest.mark.parametrize(
    ("e_a", "e_b"), [("20e-6", "-15e-6"), ("10e-6", "10e-6"), ("-20e-6", "-20e-6")]
)
def test_drift_error_is_exact_and_independent_of_subslot(k, e_a, e_b):
    d = Decimal(7)
    ex = ea.simulate_exchange(
        k, STATIC_I, ea.trajectory((7, 0, 0)), e_a=Decimal(e_a), e_b=Decimal(e_b)
    )
    expected = ea.drift_estimate(d, Decimal(e_a), Decimal(e_b))
    assert abs(ex.estimate_m - expected) < Decimal("1e-12")


def test_no_drift_no_motion_is_exact():
    ex = ea.simulate_exchange(1, STATIC_I, ea.trajectory((3, 4, 0)))
    assert abs(ex.estimate_m - 5) < Decimal("1e-15")


@pytest.mark.parametrize("k", range(ea.CAP))
def test_range_refers_to_the_response_instant(k):
    ini = ea.trajectory((0, 0, 0), (4, 0, 0), (25, 0, 0))
    res = ea.trajectory((2, 0, 0), (-4, 3, 0), (0, -25, 0))
    ex = ea.simulate_exchange(k, ini, res, e_a=Decimal("5e-6"), e_b=Decimal("-5e-6"))

    at_response = ea.distance(ini.at(ex.t_response), res.at(ex.t_response))
    at_poll = ea.distance(ini.at(ex.t_poll), res.at(ex.t_poll))
    residual = abs(float(ex.estimate_m - at_response))

    # Drift contributes ~d * 0 here (e_a = -e_b); the rest is motion curvature.
    assert residual <= ea.motion_bound(35.0, 8.5, 2.0, 5e-3)
    # Referencing the poll instant instead would be wrong by centimetres.
    assert abs(float(ex.estimate_m - at_poll)) > 100 * residual
