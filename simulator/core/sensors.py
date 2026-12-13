from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from simulator.config import SimulationConfig, SpatialDimension
from simulator.core.geometry import dynamic_range_bias

from .models import MeasurementId, MeasurementSample, Point, PointMeasurements

GRAVITY_MPS2 = 9.80665


def _interval_from_rate(rate_hz: float) -> float:
    return 1.0 / float(rate_hz)


def _sample_due(elapsed_s: float, interval_s: float) -> tuple[bool, float]:
    """Return whether one sample is due and carry any residual elapsed time.

    The scheduler still emits at most one sample per simulation step, but when
    the requested sampling period is not an integer multiple of ``dt`` we carry
    the overshoot forward instead of resetting elapsed time to zero. This keeps
    the long-run effective rate aligned with the requested rate while preserving
    the existing step-driven sensor behavior.
    """
    if elapsed_s + 1e-12 < interval_s:
        return False, elapsed_s
    return True, max(float(elapsed_s - interval_s), 0.0)


@dataclass(slots=True)
class SensorEmulator:
    point_index: int
    cfg: SimulationConfig
    rng: np.random.Generator
    distance_biases: np.ndarray | None = None
    communication_enabled_for_point: Callable[[int], bool] | None = None
    time_s: float = 0.0
    step_count: int = 0
    _distance_elapsed_s: float = field(init=False, default=0.0, repr=False)
    _acceleration_elapsed_s: float = field(init=False, default=0.0, repr=False)
    _barometer_elapsed_s: float = field(init=False, default=0.0, repr=False)
    _distance_period_elapsed_s: float = field(init=False, default=0.0, repr=False)
    # drone index -> (own generator, current bias); see _acceleration_bias.
    _acceleration_biases: dict = field(init=False, default_factory=dict, repr=False)
    # drone index -> (own generator, current tilt error [rad], roll/pitch).
    _attitude_errors: dict = field(init=False, default_factory=dict, repr=False)
    # drone index -> low-passed horizontal acceleration [m/s^2] (manoeuvre tilt).
    _manoeuvre_accel: dict = field(init=False, default_factory=dict, repr=False)
    # drone index -> (own generator, current barometer offset [m]).
    _barometer_offsets: dict = field(init=False, default_factory=dict, repr=False)
    # Per-drone thrust ratio f/g (vehicle_effects.py) scaling the reported
    # attitude-error term; None = 1 for every drone.
    tilt_report_scale: np.ndarray | None = field(init=False, default=None, repr=False)
    # (time [s], drone) of every attitude-filter reset (attitude_error_reset_velocity_mps).
    attitude_resets: list = field(init=False, default_factory=list, repr=False)

    def __post_init__(self) -> None:
        if self.distance_biases is None:
            if float(self.cfg.sensors.distance_bias_std) > 0.0:
                raise ValueError(
                    "distance_biases are required when distance_bias_std is positive"
                )
            return
        biases = np.asarray(self.distance_biases, dtype=float)
        if biases.ndim != 1 or not np.all(np.isfinite(biases)):
            raise ValueError("distance_biases must be a finite one-dimensional array")
        self.distance_biases = biases

    def get_measurements(
        self,
        points: list[Point],
    ) -> PointMeasurements:
        dt = float(self.cfg.runtime.dt)
        measurement_time_s = float(self.time_s)
        point = points[self.point_index]
        range_measurements: list[MeasurementSample] = []
        acceleration_measurements: list[MeasurementSample] = []
        barometer_measurements: list[MeasurementSample] = []
        point_communication_enabled = self._communication_enabled(self.point_index)

        # With a protocol model the engine produces the ranges (uwb_protocol.py).
        if self.cfg.sensors.ranging_protocol == "ideal" and self._range_batch_due():
            if point_communication_enabled:
                range_measurements = self._build_range_measurements(
                    point=point,
                    points=points,
                    timestamp_s=measurement_time_s,
                )

        acceleration_due, self._acceleration_elapsed_s = _sample_due(
            self._acceleration_elapsed_s,
            _interval_from_rate(self.cfg.sensors.acceleration_update_rate_hz),
        )
        if acceleration_due and point_communication_enabled:
            acceleration_measurements = self._build_acceleration_measurements(
                points,
                timestamp_s=measurement_time_s,
            )

        barometer_due, self._barometer_elapsed_s = _sample_due(
            self._barometer_elapsed_s,
            _interval_from_rate(self.cfg.sensors.barometer_update_rate_hz),
        )
        if barometer_due and point_communication_enabled:
            if self.cfg.spatial_dimension is SpatialDimension.THREE_D:
                barometer_measurements = self._build_barometer_measurements(
                    points,
                    timestamp_s=measurement_time_s,
                )
            else:
                # Preserve the pre-3D random-number stream without exposing
                # a barometer sample to planar estimation.
                self._build_barometer_measurement(
                    point,
                    timestamp_s=measurement_time_s,
                )

        self.time_s += dt
        self.step_count += 1
        self._distance_elapsed_s += dt
        self._acceleration_elapsed_s += dt
        self._barometer_elapsed_s += dt
        self._distance_period_elapsed_s += dt

        return PointMeasurements(
            range_measurements=range_measurements,
            acceleration_measurements=acceleration_measurements,
            barometer_measurements=barometer_measurements,
        )

    def _communication_enabled(self, point_index: int) -> bool:
        if self.communication_enabled_for_point is None:
            return True
        return bool(self.communication_enabled_for_point(int(point_index)))

    def _range_batch_due(self) -> bool:
        update_interval = _interval_from_rate(self.cfg.sensors.distance_update_rate_hz)
        # period = float(self.cfg.sensors.distance_measurement_period)
        period = 0.0 # For debugging, ignore the period and just use the update rate to trigger measurements
        due, next_distance_elapsed_s = _sample_due(self._distance_elapsed_s, update_interval)
        if period > 0.0:
            period_due, next_distance_period_elapsed_s = _sample_due(
                self._distance_period_elapsed_s,
                period,
            )
        else:
            period_due, next_distance_period_elapsed_s = True, self._distance_period_elapsed_s
        due = due and period_due
        if due:
            self._distance_elapsed_s = next_distance_elapsed_s
            self._distance_period_elapsed_s = next_distance_period_elapsed_s
        return due

    def _build_range_measurements(
        self,
        *,
        point: Point,
        points: list[Point],
        timestamp_s: float,
    ) -> list[MeasurementSample]:
        source = np.asarray(point.position, dtype=float)
        if self.distance_biases is not None and self.distance_biases.shape != (len(points),):
            raise ValueError(f"distance_biases must have shape ({len(points)},)")
        samples: list[MeasurementSample] = []
        for other_index, other in enumerate(points):
            if other_index <= int(self.point_index):
                continue
            if not self._communication_enabled(other_index):
                continue
            delta = np.asarray(other.position, dtype=float) - source
            distance = float(np.linalg.norm(delta))

            noise = float(self.rng.normal(0.0, float(self.cfg.sensors.distance_noise_std)))
            bias = (
                0.0
                if self.distance_biases is None
                else float(
                    self.distance_biases[self.point_index]
                    + self.distance_biases[other_index]
                )
            )
            range_bias = dynamic_range_bias(
                distance,
                profile=self.cfg.sensors.range_bias_profile,
            )

            samples.append(
                MeasurementSample(
                    measurement_id=MeasurementId(
                        kind="range",
                        source_index=int(self.point_index),
                        target_index=int(other_index),
                    ),
                    value=float(max(distance + bias + range_bias + noise, 0.0)),
                    timestamp=float(timestamp_s),
                )
            )
        return samples

    def _build_acceleration_measurements(
        self,
        points: list[Point],
        *,
        timestamp_s: float,
    ) -> list[MeasurementSample]:
        samples: list[MeasurementSample] = []

        for index, point in enumerate(points):
            if index < int(self.point_index):
                continue
            if not self._communication_enabled(index):
                continue

            acceleration = np.asarray(point.acceleration, dtype=float).copy()
            acceleration += np.asarray(
                self.rng.normal(
                    loc=0.0,
                    scale=float(self.cfg.sensors.acceleration_sensor_noise_std),
                    size=acceleration.shape,
                ),
                dtype=float,
            )
            acceleration += self._acceleration_bias(index, acceleration.shape[0])
            tilt = self._attitude_error(index, np.asarray(point.acceleration, dtype=float))
            if tilt is not None:
                scale = 1.0 if self.tilt_report_scale is None else float(self.tilt_report_scale[index])
                acceleration[:2] += GRAVITY_MPS2 * scale * tilt
            manoeuvre = self._manoeuvre_tilt(index, np.asarray(point.acceleration, dtype=float))
            if manoeuvre is not None:
                acceleration[:2] += GRAVITY_MPS2 * manoeuvre

            samples.append(
                MeasurementSample(
                    measurement_id=MeasurementId(
                        kind="acceleration",
                        source_index=index,
                    ),
                    value=acceleration,
                    timestamp=float(timestamp_s),
                )
            )

        return samples

    def _acceleration_bias(self, drone_index: int, axes: int) -> np.ndarray:
        """Current accelerometer bias of ``drone_index`` (advanced by one sample).

        Turn-on value N(0, bias_std^2) per axis plus a random walk with
        intensity ``bias_random_walk`` per sample interval. Each drone's bias
        has its own generator seeded from (seed, drone), so every emulator that
        samples drone ``drone_index`` at the same times sees the same bias, and
        the shared noise stream (ranges, barometer) is not touched.
        """
        std0 = float(self.cfg.sensors.acceleration_bias_std)
        walk = float(self.cfg.sensors.acceleration_bias_random_walk)
        if std0 == 0.0 and walk == 0.0:
            return np.zeros(axes)
        state = self._acceleration_biases.get(drone_index)
        if state is None:
            seed = 0 if self.cfg.seed is None else int(self.cfg.seed)
            rng = np.random.default_rng([0xACCB, seed, int(drone_index)])
            state = (rng, rng.normal(0.0, std0, size=axes))
        else:
            rng, bias = state
            interval = _interval_from_rate(self.cfg.sensors.acceleration_update_rate_hz)
            state = (rng, bias + rng.normal(0.0, walk * np.sqrt(interval), size=axes))
        self._acceleration_biases[drone_index] = state
        return state[1].copy()

    def _attitude_error(self, drone_index: int, true_acceleration: np.ndarray | None = None) -> np.ndarray | None:
        """Current horizontal tilt error of ``drone_index`` [rad] (advanced by one sample).

        A wrong attitude estimate rotates the measured specific force, so the
        gravity-removed acceleration the drone reports gains g * tilt on x/y
        (small angles). Per axis a first-order Gauss-Markov process (stationary
        std, time constant), started from its stationary distribution; own
        generator per (seed, drone) like the bias, so every emulator sees the
        same value and no other random stream changes. None = disabled.
        """
        std = np.radians(float(self.cfg.sensors.attitude_error_std_deg))
        rate_std = np.radians(float(self.cfg.sensors.attitude_error_rate_std_deg_s))
        if std == 0.0 and rate_std == 0.0:
            return None
        state = self._attitude_errors.get(drone_index)
        if state is None:
            seed = 0 if self.cfg.seed is None else int(self.cfg.seed)
            rng = np.random.default_rng([0x7117, seed, int(drone_index)])
            gm = rng.normal(0.0, std, size=2) if std > 0.0 else np.zeros(2)
            # drift rate from its own generator (the GM stream stays unchanged)
            rate = (
                np.random.default_rng([0x7118, seed, int(drone_index)]).normal(0.0, rate_std, size=2)
                if rate_std > 0.0 else np.zeros(2)
            )
            state = (rng, gm, rate, np.zeros(2), np.zeros(2))
        else:
            rng, gm, rate, drift, v_err = state
            interval = _interval_from_rate(self.cfg.sensors.acceleration_update_rate_hz)
            if std > 0.0:
                phi = float(np.exp(-interval / float(self.cfg.sensors.attitude_error_time_constant_s)))
                gm = phi * gm + np.sqrt(1.0 - phi * phi) * rng.normal(0.0, std, size=2)
            leak = float(self.cfg.sensors.attitude_error_leak_time_constant_s)
            if leak > 0.0:
                phi_l = float(np.exp(-interval / leak))
                drift = phi_l * drift + rate * leak * (1.0 - phi_l)
            else:
                drift = drift + rate * interval
            cap = np.radians(float(self.cfg.sensors.attitude_error_max_deg))
            if cap > 0.0:
                drift = np.clip(drift, -cap, cap)
            v_err = v_err + GRAVITY_MPS2 * (gm + drift) * interval
            bound = float(self.cfg.sensors.attitude_error_reset_velocity_mps)
            if bound > 0.0 and np.max(np.abs(v_err)) > bound:
                # The filter restarts level while the vehicle is tilted by
                # its current horizontal acceleration: the new error is
                # -a/g (zero in a still hover), whatever it was before.
                level = (
                    np.zeros(2) if true_acceleration is None
                    else -np.asarray(true_acceleration[:2], dtype=float) / GRAVITY_MPS2
                )
                drift = level - gm
                v_err = np.zeros(2)
                self.attitude_resets.append((float(self.time_s), int(drone_index)))
            state = (rng, gm, rate, drift, v_err)
        self._attitude_errors[drone_index] = state
        return (state[1] + state[3]).copy()

    def _manoeuvre_tilt(self, drone_index: int, true_acceleration: np.ndarray) -> np.ndarray | None:
        """Tilt error [rad] from manoeuvres (advanced by one sample), or None.

        Without GNSS velocity aiding the attitude filter levels itself on the
        specific force, so a sustained horizontal acceleration a tilts the
        estimate towards it: tilt = -coupling * lowpass(a_h) / g, with the
        filter's accelerometer correction time as time constant. The reported
        gravity-removed acceleration then under-reports sustained manoeuvres.
        Deterministic (no random stream).
        """
        coupling = float(self.cfg.sensors.attitude_accel_coupling)
        if coupling == 0.0:
            return None
        horizontal = np.asarray(true_acceleration[:2], dtype=float)
        previous = self._manoeuvre_accel.get(drone_index)
        if previous is None:
            filtered = horizontal.copy()
        else:
            interval = _interval_from_rate(self.cfg.sensors.acceleration_update_rate_hz)
            alpha = 1.0 - float(np.exp(-interval / float(self.cfg.sensors.attitude_accel_time_constant_s)))
            filtered = previous + alpha * (horizontal - previous)
        self._manoeuvre_accel[drone_index] = filtered
        return -coupling * filtered / GRAVITY_MPS2

    def _barometer_offset(self, drone_index: int) -> float:
        """Current barometer offset of ``drone_index`` [m] (advanced by one sample).

        Residual after a common ground zeroing, N(0, std^2) at turn-on, plus a
        random walk (temperature drift, downwash). Own generator per (seed,
        drone), so the shared noise stream is not touched.
        """
        std0 = float(self.cfg.sensors.barometer_offset_std)
        walk = float(self.cfg.sensors.barometer_offset_random_walk)
        if std0 == 0.0 and walk == 0.0:
            return 0.0
        state = self._barometer_offsets.get(drone_index)
        if state is None:
            seed = 0 if self.cfg.seed is None else int(self.cfg.seed)
            rng = np.random.default_rng([0xBA70, seed, int(drone_index)])
            state = (rng, float(rng.normal(0.0, std0)))
        else:
            rng, offset = state
            interval = _interval_from_rate(self.cfg.sensors.barometer_update_rate_hz)
            state = (rng, offset + float(rng.normal(0.0, walk * np.sqrt(interval))))
        self._barometer_offsets[drone_index] = state
        return state[1]

    def attitude_error_of(self, drone_index: int) -> np.ndarray | None:
        """Last tilt error [rad] applied to ``drone_index``'s samples (diagnostics), if any."""
        state = self._attitude_errors.get(int(drone_index))
        return None if state is None else (state[1] + state[3]).copy()

    def acceleration_bias_of(self, drone_index: int) -> np.ndarray | None:
        """Last bias applied to ``drone_index``'s samples (diagnostics), if any."""
        state = self._acceleration_biases.get(int(drone_index))
        return None if state is None else state[1].copy()

    def _build_barometer_measurement(self, point: Point, *, timestamp_s: float) -> MeasurementSample:
        position = np.asarray(point.position, dtype=float)
        if position.shape[0] < 3:
            raise ValueError("SensorEmulator.barometer measurement requires a 3D point position")

        height = float(position[2])
        height += float(self.rng.normal(0.0, float(self.cfg.sensors.barometer_noise_std)))
        height += self._barometer_offset(int(point.index))

        return MeasurementSample(
            measurement_id=MeasurementId(
                kind="barometer",
                source_index=int(point.index),
                target_index=None,
            ),
            value=float(height),
            timestamp=float(timestamp_s),
        )

    def _build_barometer_measurements(
        self,
        points: list[Point],
        *,
        timestamp_s: float,
    ) -> list[MeasurementSample]:
        """Return local and peer altitude samples for canonical owned pairs."""
        return [
            self._build_barometer_measurement(point, timestamp_s=timestamp_s)
            for index, point in enumerate(points)
            if index >= int(self.point_index) and self._communication_enabled(index)
        ]
