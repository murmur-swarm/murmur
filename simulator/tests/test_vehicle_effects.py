import numpy as np

from simulator.core.vehicle_effects import VehicleEffects, VehicleEffectsConfig
from simulator.experiments import campaign


def test_glitch_is_continuous_and_settles():
    v = VehicleEffects(VehicleEffectsConfig(height_offset_std_m=0.3, glitch_times_s=((1, 1.0),),
                                            height_rebuild_tau_s=1e9), 3, 7)
    before = None
    zs = []
    for k in range(1000):
        t = k * 0.01
        v.advance(t, 0.01)
        z, ratio, _ = v.state()
        if before is not None:
            assert abs(z[1] - before) < 0.05          # no jump in the true height
        before = z[1]
        zs.append(z[1])
    assert abs(zs[-1]) < 0.02                         # corrected to the setpoint
    assert v.events and v.events[0][1] == 1


def test_tilt_drift_resets_and_metrics():
    base = dict(imu_sharing="report", acceleration_lag_tau_s=0.07, max_acceleration_mps2=3.6,
                dither_amplitude_m=0.05, true_tilt_rate_std_dps=0.2, true_tilt_reset_velocity_mps=2.0,
                vehicle_height_offset_std_m=0.2, vehicle_glitch_min_step_m=0.3)
    case = campaign.make_case("ring:4", 1, 12.0, **base)
    r = campaign.run_spec(campaign.RunSpec("t", "t", case, "hold"))
    assert r["attitude_resets"], "fast drift must hit the reset bound"
    assert r["vehicle_events"], "a reset snaps the own height"
    assert np.isfinite(r["frame_angle_max_deg"]) and np.isfinite(r["true_spin_max_dps"])


def test_reset_flag_and_widen_keep_filter_consistent():
    base = dict(imu_sharing="report", acceleration_lag_tau_s=0.07, max_acceleration_mps2=3.6,
                dither_amplitude_m=0.05, reset_flag_bias_std=0.5, tilt_widen_at_s=4.0)
    # without drift the remedies must not hurt a plain hold
    r = campaign.run_spec(campaign.RunSpec("t", "t", campaign.make_case("ring:4", 2, 12.0, **base), "hold"))
    assert not r["diverged"] and r["final_rms_m"] < 0.1
    # with fast drift the reset path runs (inflation in every copy) without errors
    drift = dict(base, true_tilt_deg=0.5, true_tilt_time_constant_s=20,
                 true_tilt_rate_std_dps=0.2, true_tilt_reset_velocity_mps=2.0)
    r = campaign.run_spec(campaign.RunSpec("t", "t", campaign.make_case("ring:4", 2, 8.0, **drift), "hold"))
    assert r["attitude_resets"]
    assert not r["failure"] or r["failure"].startswith("formation error")


def test_tilt_drift_leak_bounds_the_drift():
    # complementary/Mahony attitude: drift' = rate - drift / tau stays below rate * tau
    base = dict(imu_sharing="report", dither_amplitude_m=0.05, true_tilt_rate_std_dps=0.5,
                true_tilt_leak_tau_s=5.0)
    case = campaign.make_case("ring:4", 3, 30.0, **base)
    _, engine = campaign.build_runner(case)
    for _ in range(int(30.0 / engine.cfg.runtime.dt)):
        engine.step()
    em = engine.points[0].sensor_emulator
    for k in range(4):
        _, _, rate, drift, _ = em._attitude_errors[k]
        assert np.all(np.abs(drift) <= np.abs(rate) * 5.0 + 1e-12)
        assert np.all(np.abs(drift) >= 0.9 * np.abs(rate) * 5.0)   # near steady state after 6 tau
