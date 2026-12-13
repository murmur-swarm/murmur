"""Physical UWB link model (simulator/core/uwb_link.py) and sensor realism."""

from __future__ import annotations

import math
import unittest

import numpy as np

from simulator.config import SimulationConfig
from simulator.config.config_models import EstimatorStructure
from simulator.config.validation import _validate_simulation_config as validate_config
from simulator.core.uwb_link import (
    RADIO_SETTINGS,
    LinkChannel,
    LinkModel,
    aps011_bias_m,
    radio_setting,
)
from simulator.core.uwb_protocol import FrameLoss, InterleavedRangingProtocol, ProtocolTiming

DT = 0.01


def _quiet(**overrides) -> LinkModel:
    """Mean channel only: no shadowing, fading, outliers or bias."""
    values = dict(shadowing_std_db=0.0, fading_std_db=0.0, outlier_probability=0.0, rsl_bias="none")
    values.update(overrides)
    return LinkModel(**values)


class RadioSettingTest(unittest.TestCase):
    def test_airtime_matches_published_examples(self):
        # Qorvo forum: 6.8 Mbps, 64 symbols, 8-byte frame ~ 110 us.
        fast = RADIO_SETTINGS["6m8_p128"]
        sixty_four = type(fast)("x", 6.8e6, 64, -90.0, "test")
        self.assertAlmostEqual(sixty_four.airtime_s(6) * 1e6, 110.0, delta=15.0)

    def test_slow_settings_are_longer_and_more_sensitive(self):
        fast, slow = radio_setting("6m8_p128"), radio_setting("110k_p2048")
        self.assertGreater(slow.airtime_s(20) / fast.airtime_s(20), 15.0)
        self.assertLess(slow.sensitivity_dbm, fast.sensitivity_dbm - 10.0)

    def test_unknown_setting(self):
        with self.assertRaises(ValueError):
            radio_setting("2m")


class LinkBudgetTest(unittest.TestCase):
    def test_rsl_falls_with_distance_by_exponent(self):
        m = _quiet()
        drop = m.mean_rsl_dbm(1.0) - m.mean_rsl_dbm(10.0)
        self.assertAlmostEqual(drop, 10.0 * m.path_loss_exponent)

    def test_rsl_reaches_aps011_zero_near_bp400_measurement(self):
        # The Murmur boards reached RSL -77 dBm (APS011 zero) at about 4-5 m.
        self.assertAlmostEqual(_quiet().mean_rsl_dbm(4.5), -77.0, delta=1.0)

    def test_per_one_percent_at_sensitivity_one_decade_per_db(self):
        m = _quiet()
        s = m.radio.sensitivity_dbm
        self.assertAlmostEqual(m.packet_error_rate(s), 0.01)
        self.assertAlmostEqual(m.packet_error_rate(s + 1.0), 0.001)
        self.assertEqual(m.packet_error_rate(s - 2.5), 1.0)

    def test_range_for_margin_inverts_the_budget(self):
        m = _quiet()
        d = m.range_for_margin_m(6.0)
        self.assertAlmostEqual(m.margin_db(m.mean_rsl_dbm(d)), 6.0, places=6)

    def test_noise_grows_as_margin_shrinks(self):
        m = _quiet()
        near, far = m.noise_std_m(m.mean_rsl_dbm(1.0)), m.noise_std_m(m.mean_rsl_dbm(20.0))
        self.assertAlmostEqual(near, m.noise_floor_m, delta=0.003)
        self.assertGreater(far, 2.0 * near)
        self.assertAlmostEqual(m.noise_std_m(m.radio.sensitivity_dbm),
                               math.hypot(m.noise_floor_m, m.noise_at_sensitivity_m))

    def test_aps011_table(self):
        self.assertAlmostEqual(aps011_bias_m(-77.0), 0.0)
        self.assertAlmostEqual(aps011_bias_m(-61.0), -0.110)
        self.assertAlmostEqual(aps011_bias_m(-50.0), -0.110)   # clamped
        self.assertAlmostEqual(aps011_bias_m(-100.0), 0.081)   # clamped
        self.assertAlmostEqual(aps011_bias_m(-75.0), -0.0255)  # interpolated

    def test_invalid_parameters(self):
        with self.assertRaises(ValueError):
            LinkModel(rsl_bias="table")
        with self.assertRaises(ValueError):
            LinkModel(outlier_probability=1.5)
        with self.assertRaises(ValueError):
            LinkModel(shadowing_time_constant_s=0.0)


class LinkChannelTest(unittest.TestCase):
    def test_loss_negligible_inside_margin_total_beyond(self):
        m = LinkModel(outlier_probability=0.0)
        channel = LinkChannel(m, np.random.default_rng(1))
        near = sum(channel.frame_ok(0, 1, 3.0, k * 0.01) for k in range(2000))
        self.assertEqual(near, 2000)
        far_d = m.range_for_margin_m(-10.0)   # 5 shadowing sigmas below
        far = sum(channel.frame_ok(0, 2, far_d, k * 0.01) for k in range(2000))
        self.assertLess(far, 40)

    def test_loss_ratio_near_edge_matches_per(self):
        m = _quiet()
        d = m.range_for_margin_m(0.0)     # PER 1 % exactly
        channel = LinkChannel(m, np.random.default_rng(2))
        received = sum(channel.frame_ok(0, 1, d, 0.0) for _ in range(40000))
        self.assertAlmostEqual(1.0 - received / 40000, 0.01, delta=0.003)
        self.assertAlmostEqual(channel.stats.loss_ratio, 0.01, delta=0.003)

    def test_shadowing_is_symmetric_correlated_and_has_the_right_std(self):
        m = LinkModel(shadowing_std_db=2.0, shadowing_time_constant_s=2.0)
        channel = LinkChannel(m, np.random.default_rng(3))
        a = channel.shadowing_db(0, 1, 0.0)
        self.assertEqual(channel.shadowing_db(1, 0, 0.0), a)          # same pair, same time
        b = channel.shadowing_db(0, 1, 0.01)
        self.assertLess(abs(b - a), 1.0)                              # slow
        values = [channel.shadowing_db(0, 1, 10.0 * k) for k in range(1, 3000)]
        self.assertAlmostEqual(float(np.std(values)), 2.0, delta=0.15)

    def test_range_error_statistics(self):
        m = LinkModel(shadowing_std_db=0.0, outlier_probability=0.0, rsl_bias="aps011")
        channel = LinkChannel(m, np.random.default_rng(4))
        d = 2.0
        errors = np.asarray([channel.range_error_m(0, 1, d, 0.0) for _ in range(20000)])
        rsl = m.mean_rsl_dbm(d)
        self.assertAlmostEqual(float(errors.mean()), aps011_bias_m(rsl), delta=0.002)
        self.assertAlmostEqual(float(errors.std()), m.noise_std_m(rsl), delta=0.002)

    def test_corrected_bias_leaves_small_residual(self):
        m = LinkModel(shadowing_std_db=0.0, outlier_probability=0.0, noise_floor_m=0.0,
                      noise_at_sensitivity_m=0.0, rsl_bias="aps011_corrected", rsl_estimate_std_db=1.0)
        channel = LinkChannel(m, np.random.default_rng(5))
        errors = np.asarray([channel.range_error_m(0, 1, 1.5, 0.0) for _ in range(5000)])
        self.assertLess(abs(float(errors.mean())), 0.01)
        self.assertLess(float(errors.std()), 0.02)

    def test_outliers_are_positive_and_counted(self):
        m = _quiet(outlier_probability=0.2, noise_floor_m=0.0, noise_at_sensitivity_m=0.0)
        channel = LinkChannel(m, np.random.default_rng(6))
        errors = np.asarray([channel.range_error_m(0, 1, 3.0, 0.0) for _ in range(5000)])
        self.assertTrue(np.all(errors >= 0.0))
        self.assertAlmostEqual(float(np.mean(errors > 0.0)), 0.2, delta=0.02)
        self.assertEqual(channel.stats.outliers, int(np.sum(errors > 0.0)))


class RadioTimingTest(unittest.TestCase):
    def test_fast_setting_is_close_to_anchored_target(self):
        for n in (6, 10, 12):
            radio = ProtocolTiming.radio(n, radio_setting("6m8_p128"))
            anchored = ProtocolTiming.radio_anchored(n)
            self.assertAlmostEqual(radio.phase_s, anchored.phase_s, delta=0.0002)
            self.assertLess(radio.cycle_s, 1.1 * anchored.cycle_s)

    def test_cycle_grows_with_airtime(self):
        cycles = [ProtocolTiming.radio(8, s).cycle_s for s in
                  (radio_setting(n) for n in ("6m8_p128", "6m8_p512", "850k_p1024", "110k_p2048"))]
        self.assertEqual(cycles, sorted(cycles))

    def test_frames_fit_their_slots(self):
        for setting in RADIO_SETTINGS.values():
            for n in range(3, 13):
                t = ProtocolTiming.radio(n, setting)
                last_final = t.poll_offset_s + t.cap * t.phase_s + t.final_offset_s
                self.assertLess(last_final, t.slot_s)

    def test_preset_needs_setting(self):
        with self.assertRaises(ValueError):
            ProtocolTiming.preset("radio", 6)
        t = ProtocolTiming.preset("radio", 6, radio_setting("850k_p1024"))
        self.assertEqual(t, ProtocolTiming.radio(6, radio_setting("850k_p1024")))


def _ring(n: int, radius: float) -> np.ndarray:
    angles = 2.0 * np.pi * np.arange(n) / n
    return np.column_stack([radius * np.cos(angles), radius * np.sin(angles), np.zeros(n)])


class ProtocolWithLinkTest(unittest.TestCase):
    def _run(self, radius: float, model: LinkModel, duration_s: float = 3.0):
        n = 6
        channel = LinkChannel(model, np.random.default_rng(7))
        protocol = InterleavedRangingProtocol(
            n, ProtocolTiming.radio_anchored(n), FrameLoss(), np.random.default_rng(8),
            lambda _i, _j, d: d, link_channel=channel,
        )
        positions = _ring(n, radius)
        values = []
        for step in range(int(duration_s / DT) + 1):
            for delivery in protocol.advance(step * DT, positions):
                values.extend(delivery.ranges.items())
        return protocol, channel, values

    def test_compact_swarm_loses_nothing(self):
        protocol, channel, values = self._run(3.0, LinkModel(outlier_probability=0.0))
        self.assertEqual(protocol.stats.link_losses, 0)
        self.assertGreater(channel.stats.frames, 0)
        self.assertAlmostEqual(protocol.stats.ranging_ratio, 1.0)
        self.assertTrue(values)

    def test_swarm_beyond_range_loses_links(self):
        model = _quiet(radio=radio_setting("6m8_p128"))
        radius = 0.5 * model.range_for_margin_m(-1.0)    # diameter beyond the edge
        protocol, _channel, _values = self._run(radius, model)
        self.assertGreater(protocol.stats.link_losses, 0)
        self.assertLess(protocol.stats.ranging_ratio, 1.0)

    def test_ranges_carry_link_error(self):
        model = _quiet(rsl_bias="aps011", noise_floor_m=0.0, noise_at_sensitivity_m=0.0)
        _protocol, _channel, values = self._run(0.5, model)     # 0.5-1 m pairs: strong signal
        errors = []
        positions = _ring(6, 0.5)
        for (i, j), value in values:
            errors.append(value - float(np.linalg.norm(positions[i] - positions[j])))
        self.assertTrue(errors)
        self.assertLess(max(errors), -0.05)      # APS011: short at high RSL


class ConfigTest(unittest.TestCase):
    def _cfg(self) -> SimulationConfig:
        cfg = SimulationConfig()
        cfg.sensors.ranging_protocol = "interleaved"
        cfg.runtime.estimator_structure = EstimatorStructure.SWARM
        return cfg

    def test_link_model_needs_interleaved_protocol(self):
        cfg = SimulationConfig()
        cfg.sensors.ranging_link_model = True
        with self.assertRaises(ValueError):
            validate_config(cfg)

    def test_bad_values_are_rejected(self):
        for name, value in (("ranging_radio", "x"), ("ranging_rsl_bias", "x"),
                            ("ranging_timing", "x"), ("ranging_outlier_probability", 2.0),
                            ("attitude_accel_time_constant_s", 0.0), ("barometer_offset_std", -1.0)):
            cfg = self._cfg()
            setattr(cfg.sensors, name, value)
            with self.assertRaises(ValueError, msg=name):
                validate_config(cfg)


class EngineWiringTest(unittest.TestCase):
    """The case -> config -> engine path builds the link channel (no simulation)."""

    def test_link_model_reaches_the_protocol(self):
        from simulator.experiments.campaign import make_case
        from simulator.experiments.ekf_ladder_diagnostic import build_config, build_runner

        case = make_case("ring:6", 1, 2.0, ranging_timing="radio", link_model=True, radio="850k_p1024")
        validate_config(build_config(case))
        _runner, engine = build_runner(case)
        protocol = engine._build_ranging_protocol(0.0)
        self.assertIsNotNone(protocol.link_channel)
        self.assertEqual(protocol.link_channel.model.radio.name, "850k_p1024")
        self.assertEqual(protocol.timing, ProtocolTiming.radio(6, radio_setting("850k_p1024")))

    def test_default_case_has_no_link_channel(self):
        from simulator.experiments.campaign import make_case
        from simulator.experiments.ekf_ladder_diagnostic import build_runner

        _runner, engine = build_runner(make_case("ring:6", 1, 2.0))
        self.assertIsNone(engine._build_ranging_protocol(0.0).link_channel)

    def test_link_model_rejects_distance_bias_profile(self):
        from simulator.experiments.campaign import make_case
        from simulator.experiments.ekf_ladder_diagnostic import build_config

        case = make_case("ring:6", 1, 2.0, link_model=True, range_bias_profile="aps011_ch2_prf64")
        with self.assertRaises(ValueError):
            validate_config(build_config(case))


class SensorRealismTest(unittest.TestCase):
    def _emulator(self, **sensors):
        from simulator.core.sensors import SensorEmulator

        cfg = SimulationConfig()
        cfg.seed = 3
        for name, value in sensors.items():
            setattr(cfg.sensors, name, value)
        return SensorEmulator(point_index=0, cfg=cfg, rng=np.random.default_rng(0))

    def test_manoeuvre_tilt_follows_sustained_acceleration(self):
        emu = self._emulator(attitude_accel_coupling=0.5, attitude_accel_time_constant_s=2.0,
                             acceleration_update_rate_hz=40.0)
        a = np.array([2.0, 0.0, 0.0])
        first = emu._manoeuvre_tilt(0, a)
        for _ in range(40 * 20):            # 20 s = 10 time constants
            tilt = emu._manoeuvre_tilt(0, a)
        self.assertAlmostEqual(float(first[0]), -0.5 * 2.0 / 9.80665)
        self.assertAlmostEqual(float(tilt[0]), -0.5 * 2.0 / 9.80665, places=6)
        self.assertEqual(float(tilt[1]), 0.0)
        for _ in range(40):                 # 1 s after stopping: decays by exp(-0.5)
            tilt = emu._manoeuvre_tilt(0, np.zeros(3))
        self.assertAlmostEqual(float(tilt[0]), -0.5 * 2.0 / 9.80665 * math.exp(-0.5), places=4)

    def test_manoeuvre_tilt_off_by_default(self):
        self.assertIsNone(self._emulator()._manoeuvre_tilt(0, np.ones(3)))

    def test_barometer_offset_per_drone_reproducible(self):
        emu_a = self._emulator(barometer_offset_std=0.3)
        emu_b = self._emulator(barometer_offset_std=0.3)
        self.assertEqual(emu_a._barometer_offset(2), emu_b._barometer_offset(2))
        self.assertNotEqual(emu_a._barometer_offset(1), emu_a._barometer_offset(3))
        self.assertEqual(self._emulator()._barometer_offset(2), 0.0)

    def test_barometer_offset_walks(self):
        emu = self._emulator(barometer_offset_random_walk=0.05, barometer_update_rate_hz=25.0)
        values = [emu._barometer_offset(0) for _ in range(25 * 400)]
        self.assertEqual(values[0], 0.0)
        self.assertGreater(float(np.std(values)), 0.1)


if __name__ == "__main__":
    unittest.main()
