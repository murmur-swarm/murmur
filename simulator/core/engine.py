from __future__ import annotations

import logging
from dataclasses import dataclass
from math import ceil
from time import perf_counter_ns
from typing import Optional

import numpy as np

from simulator.config import (
    EstimatorStructure,
    GuidanceRuntimeBackend,
    GuidanceStateSource,
    SimulationConfig,
    SpatialDimension,
)
from simulator.core.geometry import indexed_pair_distances
from simulator.estimation.point_pair_estimation import (
    predict_point_pair_filters,
    update_point_pair_altitudes,
    update_point_pair_filters,
)
from simulator.estimation.relative_range_ekf import RelativeRangeEKF
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmFeedResult, broadcast_from_measurements
from simulator.estimation.cycle_swarm_estimator import CycleSwarmEstimator, pair_distance_divergence

from simulator.control.control_strategies import ControlStrategyContext, build_control_strategy
from simulator.control.relative_pair_guidance import (
    CollisionAvoidanceParams,
    LocalPairGuidanceInput,
    RelativePairController,
)
from simulator.scenarios.adapter import ManualControlCommand, ScenarioAdapter
from .dynamics import DynamicsModel
from .safety import DroneGeometry, SafetyMonitor
from .geometry import dynamic_range_bias
from .ranging_graph import rigid_ranging_pairs, subset_schedule
from .uwb_link import LinkChannel, LinkModel, radio_setting
from .uwb_protocol import (
    FrameLoss,
    InterleavedRangingProtocol,
    LinkRange,
    ProtocolTiming,
    RangeDelivery,
    quantize_range,
)
from .models import (
    PairKey,
    Point,
    PointMeasurements,
    clone_points_for_step,
    points_positions,
)

logger = logging.getLogger(__name__)

@dataclass(frozen=True, slots=True)
class PointRuntimeState:
    it: int
    positions: np.ndarray
    communication_enabled: np.ndarray
    pair_distances: np.ndarray | None = None


class SimulationEngine:

    def __init__(
        self,
        cfg: SimulationConfig,
        scenario_adapter: ScenarioAdapter,
        points: list[Point],
        rng: np.random.Generator,
        profile_backends: bool = False,
        swarm_filters: list[SwarmEKF] | None = None,
    ) -> None:
        """Initialize the engine and its per-point runtime helpers.

        ``swarm_filters`` (estimator_structure='swarm'): one swarm EKF copy per
        point, each fed the same broadcast data and read by its own point.
        """
        self.cfg = cfg
        self.scenario_adapter = scenario_adapter
        self.points: list[Point] = points
        self.rng = rng
        self._profile_backends = bool(profile_backends)
        self._ekf_elapsed_ns = 0
        self._ekf_event_count = 0
        self._guidance_elapsed_ns = 0
        self._guidance_update_count = 0
        self._point_clone_count = 0
        self._native_estimate_publish_count = 0
        self._native_readiness_sync_count = 0
        self._uses_native_guidance_runtime = (
            cfg.runtime.guidance_runtime_backend
            is GuidanceRuntimeBackend.C
        )
        self._uses_oracle_guidance_states = (
            cfg.runtime.guidance_state_source is GuidanceStateSource.ORACLE
        )
        # True states at the start of the current step (oracle diagnostics).
        self._step_source_points: list[Point] | None = None
        self._uses_swarm_estimator = (
            cfg.runtime.estimator_structure is EstimatorStructure.SWARM
            and not self._uses_oracle_guidance_states
        )
        if self._uses_swarm_estimator:
            if swarm_filters is None or len(swarm_filters) != len(points):
                raise ValueError("estimator_structure='swarm' requires one swarm EKF copy per point")
            if self._uses_native_guidance_runtime:
                raise ValueError("the swarm EKF requires the Python guidance runtime")
        self.swarm_filters: list[SwarmEKF] | None = swarm_filters
        # Frame-level ranging protocol (sensors.ranging_protocol='interleaved');
        # built on first use, once the sensor emulators exist.
        self.ranging_protocol: InterleavedRangingProtocol | None = None
        self.last_range_deliveries: list[RangeDelivery] | None = None
        runtime = cfg.runtime
        self.collision_avoidance = (
            CollisionAvoidanceParams(
                min_distance=float(runtime.collision_min_distance_m),
                safety_distance=float(runtime.collision_safety_distance_m),
                gain=float(runtime.collision_gain),
                uncertainty_sigmas=float(runtime.collision_uncertainty_sigmas),
                max_uncertainty_margin=float(runtime.collision_max_uncertainty_margin_m),
                emergency_distance=float(runtime.collision_emergency_distance_m),
                max_acceleration=float(runtime.collision_max_acceleration),
                damping=float(runtime.collision_damping),
                freeze_integral=bool(runtime.collision_freeze_integral),
                profile=str(runtime.collision_profile),
                emergency_acceleration=float(runtime.collision_emergency_acceleration),
                tangential=float(runtime.collision_tangential),
                share_among_neighbours=bool(runtime.collision_share_among_neighbours),
                braking_deceleration=float(runtime.collision_braking_deceleration),
                braking_latency_s=self._braking_latency_s(),
                braking_gain=float(runtime.collision_braking_gain),
                braking_max_acceleration=float(runtime.collision_braking_max_acceleration),
                braking_priority=bool(runtime.collision_braking_priority),
            )
            if runtime.collision_avoidance
            else None
        )
        # Latest raw range per pair as received by each point: (value, time).
        self._raw_ranges: list[dict[PairKey, tuple[float, float]]] = [{} for _ in points]
        self._raw_range_max_age_s = 0.5
        # Lost-link timeout (0 = off): at least 4 ranging cycles.
        self._lost_link_timeout_s = (
            max(float(runtime.lost_link_timeout_s), 4.0 * self._ranging_cycle_s())
            if runtime.lost_link_timeout_s > 0.0
            else 0.0
        )
        self._start_time_s: float | None = None
        self._guidance_t0_s: float | None = None
        # Membership (0 = off): per copy, when each drone was last heard and
        # which drones this copy has declared absent.
        self._member_timeout_s = max(float(getattr(runtime, "member_timeout_s", 0.0)), 0.0)
        self._last_heard: list[dict[int, float]] | None = None
        self.absent_members: list[frozenset[int]] = [frozenset() for _ in points]
        self.membership_changes = 0
        # Rejoin by state transfer (0 = off): a copy that received no range
        # for this long is replaced, when ranges return, by a copy of a
        # neighbour's filter (a dead-reckoned copy can diverge on reconnect).
        self._rejoin_after_s = (
            max(float(runtime.rejoin_state_transfer_after_s), 4.0 * self._ranging_cycle_s())
            if runtime.rejoin_state_transfer_after_s > 0.0
            else 0.0
        )
        self._last_range_time = [None for _ in points]   # per copy: last range received
        # Isolated drone holds course (runtime.isolated_hold_course): drone ->
        # (velocity at isolation, integrated IMU drift since then).
        self._isolation_timeout_s = max(
            float(runtime.rejoin_state_transfer_after_s) or 0.5, 4.0 * self._ranging_cycle_s()
        )
        self._holding: dict[int, tuple[np.ndarray, np.ndarray]] = {}
        self.rejoin_transfers = 0
        # swarm_update_mode='cycle' (R4): one cycle-synchronous estimator per
        # copy, built on first use; inter-copy divergence diagnostics.
        self.cycle_estimators: list[CycleSwarmEstimator] | None = None
        self.copy_divergence_max_m = 0.0
        self.copy_divergence_sq_sum = 0.0
        self.copy_divergence_samples = 0
        self._divergence_every = 10
        self.safety_monitor = SafetyMonitor(
            len(points),
            DroneGeometry(runtime.drone_radius_m, runtime.drone_half_height_m),
            near_miss_distance_m=float(runtime.collision_min_distance_m),
            safety_distance_m=float(runtime.collision_safety_distance_m),
            dt_s=float(runtime.dt),
        )
        # Last tilt feedforward added to each point's command (x/y, diagnostics).
        self.tilt_feedforward_applied = np.zeros((len(points), 2))

        self.dynamics = DynamicsModel(cfg, rng)
        self.dynamics.initialize_lag_taus(len(self.points))
        initial_communication_enabled = self._read_communication_enabled_mask()
        self.controllers = [
            RelativePairController(
                backend=cfg.runtime.guidance_backend,
                runtime_backend=cfg.runtime.guidance_runtime_backend,
            )
            for _ in self.points
        ]
        for point_index, (controller, point) in enumerate(
            zip(self.controllers, self.points, strict=True)
        ):
            controller.initialize_native_runtime(
                point_index=point_index,
                point_count=len(self.points),
                spatial_dimension=self.cfg.spatial_dimension.axis_count,
                desired_distances=point.desired_distances,
                desired_relative_altitudes=point.desired_relative_altitudes,
                communication_enabled=initial_communication_enabled,
            )
            if controller.uses_native_runtime:
                self.refresh_native_readiness(point_index)
        self.control_strategy = build_control_strategy(
            cfg.control_algorithm,
            ControlStrategyContext(
                controllers=self.controllers,
                point_ekfs_ready=self.point_ekfs_ready,
                build_guidance_input=self._build_guidance_input,
            ),
        )

        self.min_dist = float("inf")
        self._iteration = 0
        self._current_step_state: Optional[PointRuntimeState] = None
        self._control_update_interval_s = 1.0 / float(self.cfg.runtime.control_update_rate_hz)
        self._algorithm_control_elapsed_s = np.full(
            len(self.points),
            self._control_update_interval_s,
            dtype=float,
        )
        self._communication_enabled = initial_communication_enabled.copy()
        self._last_communication_enabled = initial_communication_enabled.copy()
        self._recovering_points = np.zeros(len(self.points), dtype=bool)
        self._recovery_release_pending = np.zeros(len(self.points), dtype=bool)
        self._recovery_ramp_steps = np.full(
            len(self.points),
            -1,
            dtype=int,
        )
        self._recovery_filter_update_counts: dict[PairKey, int] = {}
        self._guidance_enabled = initial_communication_enabled.copy()

    def step(self) -> list[Point]:
        """Advance the simulation by one iteration for all points."""
        self._communication_enabled = self._read_communication_enabled_mask()
        self._reset_readiness_for_communication_changes(
            self._communication_enabled,
        )
        self._advance_recovery_ramps()
        self._activate_pending_recoveries()
        source_points = self.points
        self._step_source_points = source_points
        updated_points = clone_points_for_step(source_points)
        if self._profile_backends:
            self._point_clone_count += len(updated_points)
        self.points = updated_points
        
        swarm_measurements = None
        if self._uses_swarm_estimator:
            # Every copy needs the whole swarm's data before anyone controls.
            swarm_measurements = []
            for point_index, point in enumerate(updated_points):
                self._update_point_goal(point_index, point)
                swarm_measurements.append(self._measure_point(point, source_points))
            self._update_swarm_estimators(swarm_measurements, updated_points)

        # Speed limit relative to the formation's mean velocity (start of step).
        reference_velocity = (
            np.mean([np.asarray(p.velocity, dtype=float) for p in source_points], axis=0)
            if self.cfg.runtime.speed_limit_reference == "formation"
            else None
        )
        for point_index, point in enumerate(updated_points):
            if swarm_measurements is None:
                self._update_point_goal(point_index, point)
                measurements = self._measure_point(point, source_points)
                self._update_point_estimator(point, measurements, updated_points)
            self._update_point_control(point_index, point)

            updated_points[point_index] = self.dynamics.integrate_point_dynamics(
                point, reference_velocity
            )

        self._finalize_step(updated_points)
        return updated_points

    @staticmethod
    def _measure_point(point: Point, source_points: list[Point]) -> PointMeasurements:
        if point.sensor_emulator is None:
            raise RuntimeError("Point sensor_emulator must be initialized before stepping the engine")
        return point.sensor_emulator.get_measurements(source_points)

    def _update_swarm_estimators(
        self,
        measurements_by_point: list[PointMeasurements],
        updated_points: list[Point],
    ) -> None:
        """Feed every swarm EKF copy the same broadcast batch of this step."""
        assert self.swarm_filters is not None
        timestamp = float(updated_points[0].sensor_emulator.time_s) - float(self.cfg.runtime.dt)
        accelerations, ranges, barometers = broadcast_from_measurements(
            measurements_by_point,
            self.cfg.spatial_dimension.axis_count,
        )
        deliveries = self._advance_ranging_protocol(timestamp, updated_points)
        rejoining = []
        for point_index in range(len(updated_points)):
            received = ranges if deliveries is None else deliveries[point_index].ranges
            store = self._raw_ranges[point_index]
            for key, value in received.items():
                store[key] = (float(value), timestamp)
            if received:
                last = self._last_range_time[point_index]
                if (
                    self._rejoin_after_s > 0.0
                    and last is not None
                    and timestamp - last > self._rejoin_after_s
                ):
                    rejoining.append(point_index)
                self._last_range_time[point_index] = timestamp
        for point_index in rejoining:
            self._transfer_state_to(point_index, timestamp)
        if self.cfg.runtime.swarm_update_mode == "cycle":
            self._update_cycle_estimators(
                timestamp, updated_points, accelerations, barometers, deliveries
            )
            return
        for point_index, point in enumerate(updated_points):
            if not bool(self._communication_enabled[point_index]):
                continue
            copy_accelerations, copy_barometers = self._shared_for_copy(
                point_index, accelerations, barometers
            )
            result = self._feed_swarm_copy(
                point_index,
                timestamp,
                accelerations=copy_accelerations,
                ranges=ranges if deliveries is None else deliveries[point_index].ranges,
                barometers=copy_barometers,
            )
            self._mark_swarm_readiness(point, point_index, result)
        self._record_copy_divergence()

    def _transfer_state_to(self, point_index: int, timestamp: float) -> None:
        """Rejoin: replace ``point_index``'s copy by a neighbour's (state transfer).

        The donor is the lowest-index drone whose own copy received ranges
        within the rejoin time (it has kept tracking the swarm). In the real
        system this is one larger frame from that neighbour after the
        rejoining drone hears the beacon again.
        """
        donor = None
        for k, last in enumerate(self._last_range_time):
            if k != point_index and last is not None and timestamp - last <= self._rejoin_after_s:
                donor = k
                break
        if donor is None or self.swarm_filters is None:
            return
        if self.cycle_estimators is not None:
            import copy as _copy

            self.cycle_estimators[point_index] = _copy.deepcopy(self.cycle_estimators[donor])
            self.swarm_filters[point_index] = self.cycle_estimators[point_index].control
        else:
            self.swarm_filters[point_index] = self.swarm_filters[donor].copy()
        self.rejoin_transfers += 1

    def _update_cycle_estimators(
        self,
        timestamp: float,
        updated_points: list[Point],
        accelerations: dict,
        barometers: dict,
        deliveries: list[RangeDelivery] | None,
    ) -> None:
        """R4: buffer, fuse closed cycles at their range instants, propagate for control."""
        assert self.swarm_filters is not None and deliveries is not None
        assert self.ranging_protocol is not None
        if self.cycle_estimators is None:
            self.cycle_estimators = [CycleSwarmEstimator(f) for f in self.swarm_filters]
        closed = self.ranging_protocol.pop_closed_cycles(timestamp)
        report_mode = self.cfg.runtime.swarm_imu_sharing == "report"
        reports = (
            self._build_state_reports(timestamp, accelerations, barometers, deliveries)
            if report_mode
            else {}
        )
        for point_index, point in enumerate(updated_points):
            if not bool(self._communication_enabled[point_index]):
                continue
            estimator = self.cycle_estimators[point_index]
            delivery = deliveries[point_index]
            self._update_membership(point_index, timestamp, delivery, report_mode, estimator)
            if report_mode:
                # R2: the other drones' (and the own) inertial/baro data arrive
                # only with the REPORTs, as window means held from the window start.
                for sender in sorted(delivery.reports, key=lambda j: (reports[j][0], j)):
                    t_sample, acc_mean, baro_mean, t_baro = reports[sender]
                    if acc_mean is not None:
                        estimator.push(t_sample, accelerations={sender: acc_mean}, barometers={},
                                       ranges={}, instants={}, cycles={})
                    if baro_mean is not None:
                        # one common time per cycle: the barometers are fused as
                        # differences, so they must form one batch
                        estimator.push(t_baro, accelerations={}, barometers={sender: baro_mean},
                                       ranges={}, instants={}, cycles={})
                estimator.push(
                    None,
                    accelerations={},
                    barometers={},
                    ranges=delivery.ranges,
                    instants=delivery.instants,
                    cycles=delivery.cycles,
                )
            else:
                copy_accelerations, copy_barometers = self._shared_for_copy(
                    point_index, accelerations, barometers
                )
                estimator.push(
                    timestamp,
                    accelerations=copy_accelerations,
                    barometers=copy_barometers,
                    ranges=delivery.ranges,
                    instants=delivery.instants,
                    cycles=delivery.cycles,
                )
            fused = estimator.close_cycles(closed)
            feed = estimator.sync_control()
            self.swarm_filters[point_index] = (
                estimator.control_at(timestamp) if report_mode else estimator.control
            )
            self._mark_swarm_readiness(
                point,
                point_index,
                SwarmFeedResult(
                    acceleration_drones=feed.acceleration_drones,
                    range_pairs=fused,
                    barometer_drones=feed.barometer_drones,
                ),
            )
        self._record_copy_divergence()

    def _update_membership(self, point_index, timestamp, delivery, report_mode, estimator) -> None:
        """Declare drones absent that this copy has not heard for the member timeout.

        Heard = a REPORT from the drone reached this copy (report sharing) or,
        otherwise, a range involving it. Decided per copy from what it
        received; with the timeout much longer than a cycle, copies agree
        except during the cycles around the decision.
        """
        if self._member_timeout_s <= 0.0:
            return
        n = len(self.points)
        now = float(timestamp)
        if self._last_heard is None:
            self._last_heard = [{k: now for k in range(n)} for _ in range(n)]
        heard = self._last_heard[point_index]
        heard[point_index] = now
        if report_mode:
            for sender in delivery.reports:
                heard[int(sender)] = now
        else:
            for a, b in delivery.ranges:
                heard[int(a)] = now
                heard[int(b)] = now
        absent = frozenset(
            k for k in range(1, n)
            if k != point_index and now - heard[k] > self._member_timeout_s
        )
        if absent != self.absent_members[point_index]:
            self.absent_members[point_index] = absent
            self.membership_changes += 1
        for f in (estimator.shared, estimator.control):
            f.set_inactive_members(absent)

    def _build_state_reports(
        self,
        timestamp: float,
        accelerations: dict,
        barometers: dict,
        deliveries: list[RangeDelivery],
    ) -> dict[int, tuple[float, np.ndarray | None, float | None, float]]:
        """R2 state reports sent during this step: sender -> (window start, mean
        acceleration, mean barometer altitude, barometer time) of the sender's
        OWN samples since its previous REPORT (None if it had none). The
        barometer time is common to all REPORTs of a cycle (middle of its
        ranging blocks). A drone's own copy always receives its own REPORT, so
        that delivery marks the send.
        """
        if not hasattr(self, "_r2_samples"):
            n = len(self.points)
            self._r2_samples = [[] for _ in range(n)]       # (t, acc) per drone
            self._r2_baro = [[] for _ in range(n)]          # (t, altitude) per drone
            self._r2_last_report = [None] * n
        for k, value in accelerations.items():
            self._r2_samples[int(k)].append((timestamp, np.asarray(value, dtype=float)))
        for k, value in barometers.items():
            self._r2_baro[int(k)].append((timestamp, float(value)))
        timing = self.ranging_protocol.timing
        cycle_s = float(timing.cycle_s)
        n_points = len(self.points)
        out: dict[int, tuple[float, np.ndarray | None, float | None, float]] = {}
        for sender, delivery in enumerate(deliveries):
            if sender not in delivery.reports:
                continue
            _, t_report = delivery.reports[sender]
            start = self._r2_last_report[sender]
            if start is None:
                start = t_report - cycle_s
            acc = [v for t, v in self._r2_samples[sender] if t <= t_report]
            self._r2_samples[sender] = [(t, v) for t, v in self._r2_samples[sender] if t > t_report]
            baro = [v for t, v in self._r2_baro[sender] if t <= t_report]
            self._r2_baro[sender] = [(t, v) for t, v in self._r2_baro[sender] if t > t_report]
            cycle_start = t_report - self.ranging_protocol.report_offset(sender)
            t_baro = cycle_start + timing.beacon_s + 0.5 * (n_points - 1) * timing.block_s
            out[sender] = (
                float(start),
                np.mean(np.vstack(acc), axis=0) if acc else None,
                float(np.mean(baro)) if baro else None,
                float(t_baro),
            )
            self._r2_last_report[sender] = float(t_report)
        return out

    def _record_copy_divergence(self) -> None:
        if self._iteration % self._divergence_every != 0 or self.swarm_filters is None:
            return
        value = pair_distance_divergence(self.swarm_filters)
        self.copy_divergence_max_m = max(self.copy_divergence_max_m, value)
        self.copy_divergence_sq_sum += value * value
        self.copy_divergence_samples += 1

    @property
    def copy_divergence_rms_m(self) -> float:
        if not self.copy_divergence_samples:
            return 0.0
        return float(np.sqrt(self.copy_divergence_sq_sum / self.copy_divergence_samples))

    def _advance_ranging_protocol(
        self,
        timestamp: float,
        points: list[Point],
    ) -> list[RangeDelivery] | None:
        """Run the protocol model to ``timestamp``; None in 'ideal' mode.

        Every copy receives only the ranges whose REPORT reached it, so copies
        can differ under report loss (review item R4).
        """
        if self.cfg.sensors.ranging_protocol == "ideal":
            return None
        if self.ranging_protocol is None:
            self.ranging_protocol = self._build_ranging_protocol(timestamp)
        positions = np.asarray([np.asarray(p.position, dtype=float) for p in points])
        deliveries = self.ranging_protocol.advance(
            timestamp,
            positions,
            np.asarray(self._communication_enabled, dtype=bool),
        )
        self.last_range_deliveries = deliveries
        return deliveries

    def _build_ranging_protocol(self, start_time_s: float) -> InterleavedRangingProtocol:
        sensors = self.cfg.sensors
        count = len(self.points)
        emulator = self.points[0].sensor_emulator
        biases = None if emulator is None else emulator.distance_biases
        noise_rng = np.random.default_rng(
            [0x0B0E, 0 if self.cfg.seed is None else int(self.cfg.seed), 1]
        )
        loss_rng = np.random.default_rng(
            [0x0B0E, 0 if self.cfg.seed is None else int(self.cfg.seed), 2]
        )
        # With the physical link model the protocol adds noise, RSL bias and
        # outliers itself (uwb_link.LinkChannel); here only the node antenna
        # delays and the firmware encoding remain.
        link_model = bool(sensors.ranging_link_model)
        noise_std = 0.0 if link_model else float(sensors.distance_noise_std)
        setting = radio_setting(sensors.ranging_radio)
        channel = None
        if link_model:
            channel = LinkChannel(
                LinkModel(
                    radio=setting,
                    tx_power_dbm=float(sensors.ranging_tx_power_dbm),
                    path_loss_1m_db=float(sensors.ranging_path_loss_1m_db),
                    path_loss_exponent=float(sensors.ranging_path_loss_exponent),
                    shadowing_std_db=float(sensors.ranging_shadowing_std_db),
                    shadowing_time_constant_s=float(sensors.ranging_shadowing_time_constant_s),
                    fading_std_db=float(sensors.ranging_fading_std_db),
                    deep_fade_probability=float(sensors.ranging_deep_fade_probability),
                    deep_fade_db=float(sensors.ranging_deep_fade_db),
                    per_slope_decades_per_db=float(sensors.ranging_per_slope_decades_per_db),
                    noise_floor_m=float(sensors.ranging_noise_floor_m),
                    noise_at_sensitivity_m=float(sensors.ranging_noise_at_sensitivity_m),
                    rsl_bias=str(sensors.ranging_rsl_bias),
                    rsl_estimate_std_db=float(sensors.ranging_rsl_estimate_std_db),
                    outlier_probability=float(sensors.ranging_outlier_probability),
                    outlier_min_m=float(sensors.ranging_outlier_min_m),
                    outlier_max_m=float(sensors.ranging_outlier_max_m),
                ),
                np.random.default_rng([0x0B0E, 0 if self.cfg.seed is None else int(self.cfg.seed), 3]),
            )

        def measure(i: int, j: int, distance: float) -> float:
            value = distance + (float(noise_rng.normal(0.0, noise_std)) if noise_std > 0.0 else 0.0)
            if biases is not None:
                value += float(biases[i] + biases[j])
            value += dynamic_range_bias(distance, profile=sensors.range_bias_profile)
            return quantize_range(max(value, 0.0), sensors.ranging_quantization)

        return InterleavedRangingProtocol(
            count,
            self._ranging_timing(),
            FrameLoss(
                beacon=sensors.ranging_loss_beacon,
                poll=sensors.ranging_loss_poll,
                response=sensors.ranging_loss_response,
                final=sensors.ranging_loss_final,
                final_late=sensors.ranging_late_final,
                report=sensors.ranging_loss_report,
            ),
            loss_rng,
            measure,
            holdover=bool(sensors.ranging_holdover),
            responder_without_beacon=bool(sensors.ranging_responder_without_beacon),
            start_time_s=start_time_s,
            link_range=LinkRange(
                max_range_m=(
                    float(sensors.ranging_max_range_m)
                    if sensors.ranging_max_range_m > 0
                    else float("inf")
                ),
                soft_fraction=float(sensors.ranging_range_soft_fraction),
            ),
            link_channel=channel,
            schedule=self._ranging_schedule(),
        )

    def _feed_swarm_copy(
        self,
        point_index: int,
        timestamp: float,
        *,
        accelerations: dict,
        ranges: dict,
        barometers: dict,
    ) -> SwarmFeedResult:
        """Apply one broadcast batch to ``point_index``'s copy (hook for diagnostics)."""
        assert self.swarm_filters is not None
        return self.swarm_filters[point_index].apply_broadcast(
            timestamp,
            accelerations=accelerations,
            ranges=ranges,
            barometers=barometers,
        )

    def _mark_swarm_readiness(self, point: Point, point_index: int, result: SwarmFeedResult) -> None:
        """Mark the point's own pairs fresh from what its copy just fused."""
        three_d = self.cfg.spatial_dimension is SpatialDimension.THREE_D
        for other_index in range(len(self.points)):
            if other_index == point_index:
                continue
            pair_key = (min(point_index, other_index), max(point_index, other_index))
            if other_index in result.acceleration_drones:
                point.ekf_acceleration_ready_by_pair[pair_key] = True
            if pair_key in result.range_pairs:
                point.ekf_range_ready_by_pair[pair_key] = True
            if three_d and {point_index, other_index} <= result.barometer_drones:
                point.ekf_barometer_ready_by_pair[pair_key] = True
            point.ekf_ready_by_pair[pair_key] = self._pair_measurements_ready(point, pair_key)

    def point_ekfs_ready(self, point_index: int) -> bool:
        """Return whether all active pairs have the measurements required by the mode."""
        if self._uses_oracle_guidance_states:
            return True
        controller = self.controllers[point_index]
        if self._uses_native_guidance_runtime:
            return controller.native_runtime_is_ready()
        if self._uses_swarm_estimator and not self.cfg.runtime.guidance_requires_fresh_pairs:
            return True   # the copy always holds a predicted whole-swarm estimate
        point = self.points[point_index]
        return all(
            self._pair_measurements_ready(point, pair_key)
            for pair_key in self._active_pair_keys(point_index)
        )

    @property
    def current_step_state(self) -> PointRuntimeState | None:
        """Return the latest per-step snapshot, if one was recorded."""
        return self._current_step_state

    def _update_point_estimator(
        self,
        point: Point,
        measurements: PointMeasurements,
        updated_points: list[Point],
    ) -> None:
        """Run estimator predict/update and mark refreshed pairs as ready."""
        if self._uses_oracle_guidance_states:
            # Oracle diagnostics: guidance reads true states, no estimator.
            return
        observer = self._record_ekf_backend_call if self._profile_backends else None
        predicted_pairs = predict_point_pair_filters(
            point,
            measurements.acceleration_measurements,
            backend_call_observer=observer,
        )
        updated_pairs = update_point_pair_filters(
            point,
            measurements.range_measurements,
            backend_call_observer=observer,
        )
        altitude_updated_pairs = update_point_pair_altitudes(
            point,
            measurements.barometer_measurements,
            backend_call_observer=observer,
        )
        self._record_recovery_filter_updates(updated_pairs)
        for pair_key in predicted_pairs:
            self._mark_pair_measurement_ready(
                updated_points,
                pair_key,
                measurement_kind="acceleration",
            )
        for pair_key in updated_pairs:
            self._mark_pair_measurement_ready(
                updated_points,
                pair_key,
                measurement_kind="range",
            )
        for pair_key in altitude_updated_pairs:
            self._mark_pair_measurement_ready(
                updated_points,
                pair_key,
                measurement_kind="barometer",
            )

    def _update_point_goal(self, point_index: int, point: Point) -> None:
        """Refresh the point's desired-distance row from the scenario adapter."""
        point.desired_distances = self.scenario_adapter.desired_distances_for_point(
            point_index=point_index,
        )
        altitude_target_getter = getattr(
            self.scenario_adapter,
            "desired_relative_altitudes_for_point",
            None,
        )
        if altitude_target_getter is None:
            if self.cfg.spatial_dimension.value == "3d":
                raise ValueError(
                    "3d guidance requires desired_relative_altitudes_for_point"
                )
            point.desired_relative_altitudes = np.zeros_like(
                point.desired_distances,
                dtype=float,
            )
        else:
            point.desired_relative_altitudes = altitude_target_getter(
                point_index=point_index
            )
        controller = self.controllers[point_index]
        if self._uses_native_guidance_runtime:
            controller.configure_native_runtime(
                point.desired_distances,
                point.desired_relative_altitudes,
            )

    def _update_point_control(self, point_index: int, point: Point) -> None:
        """Compute the point's desired acceleration from the active control mode."""
        if not self.scenario_adapter.requires_algorithm_control(point_index):
            self._arm_algorithm_control_update(point_index)
            point.desired_acceleration = self._manual_desired_acceleration(point_index, point)
            return
        if bool(self._recovering_points[point_index]):
            self._arm_algorithm_control_update(point_index)
            point.desired_acceleration = -np.asarray(
                point.velocity,
                dtype=float,
            ) / float(self.cfg.runtime.dt)
            return

        if self._hold_course(point_index, point):
            return
        if self._before_guidance_start(point):
            point.desired_acceleration = np.zeros_like(np.asarray(point.velocity, dtype=float))
            return
        if not self._algorithm_control_update_due(point_index):
            return

        guidance_started_at = perf_counter_ns() if self._profile_backends else None
        try:
            desired_acceleration = self.control_strategy.compute_desired_acceleration(
                point_index,
                point,
            )
        finally:
            if guidance_started_at is not None:
                self._guidance_elapsed_ns += perf_counter_ns() - guidance_started_at
                self._guidance_update_count += 1
        if desired_acceleration is None:
            return
        point.desired_acceleration = np.asarray(desired_acceleration, dtype=float)
        self._apply_tilt_feedforward(point_index, point)

    def _before_guidance_start(self, point: Point) -> bool:
        """True before runtime.guidance_start_s (firmware pre-start hover)."""
        start = float(self.cfg.runtime.guidance_start_s)
        if start <= 0.0 or point.sensor_emulator is None:
            return False
        now = float(point.sensor_emulator.time_s)
        if self._guidance_t0_s is None:
            self._guidance_t0_s = now
        return now - self._guidance_t0_s < start

    def _apply_tilt_feedforward(self, point_index: int, point: Point) -> None:
        """Add the own copy's estimated relative tilt acceleration (WP2 step 5).

        The thrust of a drone with attitude-estimate error tilt is off by
        -g * tilt; its swarm EKF copy estimates g * (tilt_k - tilt_0) as the
        Gauss-Markov bias states, so adding that estimate cancels everything
        except a part common to all drones (see SwarmEKF.tilt_feedforward).
        """
        reference = self.cfg.runtime.guidance_tilt_feedforward
        if reference == "off" or not self._uses_swarm_estimator:
            return
        assert self.swarm_filters is not None
        own = self.swarm_filters[point_index]
        if not own.has_tilt_states:
            return  # no tilt model -> nothing to feed forward
        ff = own.tilt_feedforward(point_index, reference)
        command = np.asarray(point.desired_acceleration, dtype=float).copy()
        command[:2] += ff
        point.desired_acceleration = command
        self.tilt_feedforward_applied[point_index] = ff

    def _record_ekf_backend_call(self, elapsed_ns: int) -> None:
        """Accumulate one observed EKF predict/update backend call."""
        self._ekf_elapsed_ns += max(int(elapsed_ns), 0)
        self._ekf_event_count += 1

    def backend_performance_snapshot(self) -> dict[str, int | float | bool]:
        """Return cumulative backend-only timing counters for the web profiler."""
        return {
            "profiling_enabled": self._profile_backends,
            "ekf_elapsed_seconds": self._ekf_elapsed_ns / 1_000_000_000.0,
            "ekf_event_count": self._ekf_event_count,
            "guidance_elapsed_seconds": self._guidance_elapsed_ns / 1_000_000_000.0,
            "guidance_update_count": self._guidance_update_count,
            "point_clone_count": self._point_clone_count,
            "native_estimate_publish_count": self._native_estimate_publish_count,
            "native_readiness_sync_count": self._native_readiness_sync_count,
        }

    def _manual_desired_acceleration(self, point_index: int, point: Point) -> np.ndarray:
        """Resolve one manual control command into a desired acceleration vector."""
        command = self.scenario_adapter.manual_control_command(
            point_index,
            point_i=np.asarray(point.position, dtype=float),
            prev_velocity=np.asarray(point.velocity, dtype=float),
            cfg=self.cfg,
        )
        return self._acceleration_from_manual_command(point=point, command=command)

    def _acceleration_from_manual_command(
        self,
        *,
        point: Point,
        command: ManualControlCommand,
    ) -> np.ndarray:
        """Convert one manual control command into the acceleration used by dynamics."""
        if command.kind == "acceleration":
            return np.asarray(command.value, dtype=float)
        return self._acceleration_for_desired_velocity(
            point=point,
            desired_velocity=np.asarray(command.value, dtype=float),
        )

    def _build_guidance_input(self, point_index: int, point: Point | None = None) -> LocalPairGuidanceInput:
        """Assemble EKF-based local guidance input for one point."""
        if point is None:
            point = self.points[int(point_index)]
        ekf_filters = self._ekf_filters_for_point(point_index)
        return LocalPairGuidanceInput(
            point_index=point_index,
            dimension=point.position.shape[0],
            spatial_dimension=self.cfg.spatial_dimension.axis_count,
            speed_coef=effective_speed_coef(self.cfg.runtime, len(self.points)),
            current_velocity=np.asarray(point.velocity, dtype=float).copy(),
            dt=float(self.cfg.runtime.dt),
            desired_distances=point.desired_distances,
            desired_relative_altitudes=point.desired_relative_altitudes,
            relative_altitude_weight=float(
                self.cfg.runtime.relative_altitude_weight
            ),
            position_gain=float(self.cfg.runtime.guidance_position_gain),
            velocity_gain=float(self.cfg.runtime.guidance_velocity_gain),
            integral_gain=float(self.cfg.runtime.guidance_integral_gain),
            integral_state=(
                self.controllers[point_index].integral_state
                if self.cfg.runtime.guidance_integral_gain > 0
                else None
            ),
            control_interval_s=self._control_update_interval_s,
            integral_error_band_m=effective_integral_band(self.cfg.runtime, point.desired_distances),
            integral_limit=float(self.cfg.runtime.guidance_integral_limit),
            oracle_relative_states=(
                self._oracle_relative_states(point_index)
                if self._uses_oracle_guidance_states
                else None
            ),
            ekf_filters=ekf_filters,
            ekf_ready_by_pair=point.ekf_ready_by_pair,
            ekf_acceleration_ready_by_pair=point.ekf_acceleration_ready_by_pair,
            ekf_range_ready_by_pair=point.ekf_range_ready_by_pair,
            ekf_barometer_ready_by_pair=point.ekf_barometer_ready_by_pair,
            communication_enabled=self._guidance_mask(point_index),
            pair_weights=self._pair_recovery_weights(tuple(ekf_filters)),
            collision_avoidance=self.collision_avoidance,
            raw_ranges=self._fresh_raw_ranges(point_index),
            close_counts=self._close_counts(point_index),
            stale_pairs=self._stale_pairs(point_index),
            formation_max_acceleration=float(self.cfg.runtime.guidance_formation_max_acceleration),
            formation_error_saturation_m=float(self.cfg.runtime.guidance_formation_error_saturation_m),
            require_fresh_pairs=not (
                self._uses_swarm_estimator and not self.cfg.runtime.guidance_requires_fresh_pairs
            ),
        )

    def _guidance_mask(self, point_index: int) -> np.ndarray:
        """Drones this drone's guidance acts on: communicating and not absent."""
        mask = np.asarray(self._guidance_enabled, dtype=bool).copy()
        for k in self.absent_members[point_index]:
            mask[int(k)] = False
        return mask

    def _hold_course(self, point_index: int, point: Point) -> bool:
        """Isolated drone (no range for the isolation timeout): hold its velocity.

        Its copy of the swarm is dead-reckoned and its formation command would
        steer on a drifting picture of the others (S5/F: a silent drone flew
        into a neighbour). Instead it keeps the velocity it had when it became
        isolated, from its own IMU: v_est = v + drift, where drift integrates
        its accelerometer bias and g x tilt error since then. The others
        predict it with zero acceleration (no data), i.e. at constant velocity,
        which is what it now does. Returns True while holding.
        """
        if not self.cfg.runtime.isolated_hold_course:
            return False
        emulator = point.sensor_emulator
        now = float(emulator.time_s) if emulator is not None else 0.0
        last = self._last_range_time[point_index]
        isolated = last is not None and now - last > self._isolation_timeout_s
        if not isolated:
            self._holding.pop(point_index, None)
            return False
        velocity = np.asarray(point.velocity, dtype=float)
        state = self._holding.get(point_index)
        if state is None:
            state = (velocity.copy(), np.zeros_like(velocity))
        v_loss, drift = state
        drift_acc = np.zeros_like(velocity)
        if emulator is not None:
            bias = emulator.acceleration_bias_of(point_index)
            if bias is not None:
                drift_acc[: bias.shape[0]] += bias
            tilt = emulator.attitude_error_of(point_index)
            if tilt is not None:
                drift_acc[:2] += 9.80665 * tilt
        drift = drift + drift_acc * float(self.cfg.runtime.dt)
        self._holding[point_index] = (v_loss, drift)
        command = -float(self.cfg.runtime.isolated_hold_gain) * (velocity + drift - v_loss)
        norm = float(np.linalg.norm(command))
        cap = float(self.cfg.runtime.collision_max_acceleration)
        if norm > cap > 0.0:
            command *= cap / norm
        point.desired_acceleration = command
        self._arm_algorithm_control_update(point_index)
        return True

    def _ranging_schedule(self) -> list[tuple[int, list[int]]] | None:
        """Blocks of the ranging schedule; None = all pairs (Algorithm 1).

        "rigid": nearest-neighbour pairs of the current target formation (the
        targets at the time of the first call; computed once).
        """
        if self.cfg.sensors.ranging_pairs != "rigid":
            return None
        cached = getattr(self, "_schedule_cache", None)
        if cached is not None:
            return cached
        rows_d = [np.asarray(p.desired_distances, dtype=float) for p in self.points]
        n = len(self.points)
        if any(r.shape != (n,) for r in rows_d):
            return None                       # targets not known yet
        rows_h = [
            np.zeros(n) if getattr(p, "desired_relative_altitudes", None) is None
            else np.asarray(p.desired_relative_altitudes, dtype=float)
            for p in self.points
        ]
        distances = np.vstack(rows_d)
        heights = np.vstack(rows_h) if all(r.shape == (n,) for r in rows_h) else None
        pairs = rigid_ranging_pairs(
            0.5 * (distances + distances.T),
            None if heights is None else 0.5 * (np.abs(heights) + np.abs(heights.T)),
            min_neighbours=int(self.cfg.sensors.ranging_min_neighbours),
            redundant=bool(self.cfg.sensors.ranging_redundant_rigidity),
        )
        self._schedule_cache = subset_schedule(n, pairs)
        self.ranged_pairs = pairs
        return self._schedule_cache

    def _ranging_timing(self) -> ProtocolTiming:
        sensors = self.cfg.sensors
        schedule = self._ranging_schedule()
        return ProtocolTiming.preset(
            sensors.ranging_timing,
            len(self.points),
            radio_setting(sensors.ranging_radio),
            turnaround_s=float(sensors.ranging_turnaround_s),
            cap=None if schedule is None else max(1, max(len(r) for _, r in schedule)),
        )

    def _ranging_cycle_s(self) -> float:
        """Nominal time between two ranges of one pair [s]."""
        sensors = self.cfg.sensors
        if sensors.ranging_protocol == "interleaved":
            return self._ranging_timing().cycle_s
        return 1.0 / float(sensors.distance_update_rate_hz)

    def _braking_latency_s(self) -> float:
        """Braking latency: configured, or ranging cycle + control period (0 = auto)."""
        runtime = self.cfg.runtime
        if runtime.collision_braking_latency_s > 0.0:
            return float(runtime.collision_braking_latency_s)
        return self._ranging_cycle_s() + 1.0 / float(runtime.control_update_rate_hz)

    def _stale_pairs(self, point_index: int) -> frozenset | None:
        """Pairs without a fresh range at this drone for the lost-link timeout."""
        timeout = self._lost_link_timeout_s
        if timeout <= 0.0:
            return None
        emulator = self.points[0].sensor_emulator
        now = float(emulator.time_s) if emulator is not None else 0.0
        if self._start_time_s is None:
            self._start_time_s = now
        if now - self._start_time_s <= timeout:
            return frozenset()              # start-up grace
        store = self._raw_ranges[point_index]
        n = len(self.points)
        stale = []
        for other in range(n):
            if other == point_index:
                continue
            key = (min(point_index, other), max(point_index, other))
            entry = store.get(key)
            if entry is None or now - entry[1] > timeout:
                stale.append(key)
        return frozenset(stale)

    def _silenced(self) -> frozenset:
        """Drones whose radio is off and whose IMU data therefore stops flowing."""
        if not self.cfg.runtime.silent_radio_blocks_imu_sharing or self.ranging_protocol is None:
            return frozenset()
        return frozenset(int(k) for k in self.ranging_protocol.silenced)

    def _shared_for_copy(self, point_index: int, accelerations: dict, barometers: dict) -> tuple[dict, dict]:
        """IMU/barometer data that reaches ``point_index``'s copy over the radio.

        A silenced drone's data reaches no other copy (it is predicted with
        zero acceleration there); a silenced drone hears only itself.
        """
        silent = self._silenced()
        if not silent:
            return accelerations, barometers
        if point_index in silent:
            keep = {point_index}
            acc = {k: (v if k in keep else np.zeros_like(np.asarray(v, dtype=float))) for k, v in accelerations.items()}
            return acc, {k: v for k, v in barometers.items() if k in keep}
        acc = {k: (np.zeros_like(np.asarray(v, dtype=float)) if k in silent else v) for k, v in accelerations.items()}
        return acc, {k: v for k, v in barometers.items() if k not in silent}

    def _close_counts(self, point_index: int) -> np.ndarray | None:
        """Per drone, the number of drones inside d_s, as this drone estimates it.

        Swarm estimator: from the drone's own copy (identical on every drone
        while the copies agree). Oracle guidance: from the true positions.
        Per-pair filters have no whole-swarm estimate: None (no sharing).
        """
        params = self.collision_avoidance
        if params is None or not params.share_among_neighbours:
            return None
        if self._uses_oracle_guidance_states:
            positions = np.asarray([p.position for p in self.points], dtype=float)
        elif self._uses_swarm_estimator and self.swarm_filters is not None:
            own = self.swarm_filters[point_index]
            positions = np.vstack([own.position_of(k) for k in range(len(self.points))])
        else:
            return None
        delta = positions[:, None, :] - positions[None, :, :]
        close = np.linalg.norm(delta, axis=-1) < params.safety_distance
        np.fill_diagonal(close, False)
        return close.sum(axis=1)

    def _fresh_raw_ranges(self, point_index: int) -> dict[PairKey, float] | None:
        """Raw ranges younger than the age limit (emergency fallback input)."""
        if self.collision_avoidance is None:
            return None
        now = float(self.points[0].sensor_emulator.time_s) if self.points[0].sensor_emulator else 0.0
        limit = self._raw_range_max_age_s
        return {
            key: value
            for key, (value, stamp) in self._raw_ranges[point_index].items()
            if now - stamp <= limit
        }

    def _oracle_relative_states(
        self,
        point_index: int,
    ) -> dict[PairKey, tuple[np.ndarray, np.ndarray]]:
        """Return true canonical (p_b - p_a, v_b - v_a) for the point's pairs.

        Uses the start-of-step states for every point so that both endpoints
        of a pair see the same relative state within one step.
        """
        points = (
            self.points
            if self._step_source_points is None
            else self._step_source_points
        )
        states: dict[PairKey, tuple[np.ndarray, np.ndarray]] = {}
        for pair_key in self._active_pair_keys(point_index):
            first, second = points[pair_key[0]], points[pair_key[1]]
            states[pair_key] = (
                np.asarray(second.position, dtype=float)
                - np.asarray(first.position, dtype=float),
                np.asarray(second.velocity, dtype=float)
                - np.asarray(first.velocity, dtype=float),
            )
        return states

    def _mark_pair_ready(self, points: list[Point], pair_key: PairKey) -> None:
        """Backward-compatible helper that marks all required measurements ready."""
        self._mark_pair_measurement_ready(
            points,
            pair_key,
            measurement_kind="acceleration",
        )
        self._mark_pair_measurement_ready(
            points,
            pair_key,
            measurement_kind="range",
        )
        if self.cfg.spatial_dimension is SpatialDimension.THREE_D:
            self._mark_pair_measurement_ready(
                points,
                pair_key,
                measurement_kind="barometer",
            )

    def _mark_pair_measurement_ready(
        self,
        points: list[Point],
        pair_key: PairKey,
        *,
        measurement_kind: str,
    ) -> None:
        """Mark one measurement type fresh for both endpoints of a pair."""
        if self._uses_native_guidance_runtime:
            pair_filter = points[pair_key[0]].ekf_filters.get(pair_key)
            if pair_filter is None:
                raise RuntimeError(f"Missing EKF filter for pair {pair_key}")
            for point_index in pair_key:
                if self._profile_backends:
                    self._native_estimate_publish_count += 1
                self.controllers[
                    point_index
                ].publish_native_runtime_estimate(
                    pair_key,
                    pair_filter,
                    measurement_kind=measurement_kind,
                )
            return

        for point_index in pair_key:
            point = points[point_index]
            if measurement_kind == "acceleration":
                point.ekf_acceleration_ready_by_pair[pair_key] = True
            elif measurement_kind == "range":
                point.ekf_range_ready_by_pair[pair_key] = True
            elif measurement_kind == "barometer":
                point.ekf_barometer_ready_by_pair[pair_key] = True
            else:
                raise ValueError(f"Unsupported EKF readiness kind: {measurement_kind}")
            point.ekf_ready_by_pair[pair_key] = self._pair_measurements_ready(
                point,
                pair_key,
            )

    def _pair_measurements_ready(self, point: Point, pair_key: PairKey) -> bool:
        has_split_readiness = (
            pair_key in point.ekf_acceleration_ready_by_pair
            or pair_key in point.ekf_range_ready_by_pair
        )
        if not has_split_readiness:
            return bool(point.ekf_ready_by_pair.get(pair_key, False))
        ready = bool(
            point.ekf_acceleration_ready_by_pair.get(pair_key, False)
        ) and bool(point.ekf_range_ready_by_pair.get(pair_key, False))
        if self.cfg.spatial_dimension is SpatialDimension.THREE_D:
            ready = ready and bool(
                point.ekf_barometer_ready_by_pair.get(pair_key, False)
            )
        return ready

    def _active_pair_keys(self, point_index: int) -> tuple[PairKey, ...]:
        communication_enabled = self._guidance_enabled
        if not bool(communication_enabled[point_index]):
            return ()
        return tuple(
            (min(point_index, other_index), max(point_index, other_index))
            for other_index in range(len(self.points))
            if other_index != point_index and bool(communication_enabled[other_index])
        )

    def _read_communication_enabled_mask(self) -> np.ndarray:
        try:
            mask = np.asarray(
                self.scenario_adapter.communication_enabled_mask(),
                dtype=bool,
            )
        except (AttributeError, RuntimeError):
            return np.ones(len(self.points), dtype=bool)
        if mask.shape != (len(self.points),):
            raise ValueError(
                "ScenarioAdapter communication mask must match the point count"
            )
        return mask.copy()

    def _reset_readiness_for_communication_changes(
        self,
        current_mask: np.ndarray | None = None,
    ) -> None:
        if current_mask is None:
            current_mask = self._read_communication_enabled_mask()
            self._communication_enabled = current_mask
        changed_indices = np.flatnonzero(
            current_mask != self._last_communication_enabled
        )
        if changed_indices.size == 0:
            return

        for index in changed_indices:
            point_index = int(index)
            reconnected = bool(current_mask[point_index])
            self._recovering_points[point_index] = reconnected
            self._recovery_release_pending[point_index] = False
            self._recovery_ramp_steps[point_index] = -1
            self._reset_recovery_counts_for_point(point_index)

        self._clear_readiness_for_changed_points(
            {int(index) for index in changed_indices}
        )
        self._last_communication_enabled = current_mask.copy()
        self._evaluate_recovery_release_candidates()
        self._sync_guidance_communication()

    def _record_recovery_filter_updates(
        self,
        updated_pairs: list[PairKey],
    ) -> None:
        """Count fresh range updates and release fully warmed recovered points."""
        if not bool(np.any(self._recovering_points)):
            return

        recovering_indices = set(np.flatnonzero(self._recovering_points).tolist())
        for pair_key in updated_pairs:
            if recovering_indices.isdisjoint(pair_key):
                continue
            self._recovery_filter_update_counts[pair_key] = min(
                self._recovery_filter_update_counts.get(pair_key, 0) + 1,
                self._reconnect_filter_update_threshold,
            )

        self._evaluate_recovery_release_candidates()

    @property
    def _reconnect_filter_update_threshold(self) -> int:
        """Return the configured warm-up duration in range-update counts."""
        return int(
            ceil(
                float(self.cfg.runtime.reconnect_filter_warmup_s)
                * float(self.cfg.sensors.distance_update_rate_hz)
            )
        )

    @property
    def _recovery_ramp_total_steps(self) -> int:
        """Return the integer number of simulation steps in one ramp."""
        return max(
            1,
            int(
                ceil(
                    float(self.cfg.runtime.reconnect_ramp_duration_s)
                    / float(self.cfg.runtime.dt)
                )
            ),
        )

    def _evaluate_recovery_release_candidates(self) -> None:
        """Mark recovering points ready when their relevant pairs are warm."""
        for index in np.flatnonzero(self._recovering_points):
            point_index = int(index)
            relevant_pairs = self._communicating_pair_keys(point_index)
            if not relevant_pairs or all(
                self._recovery_filter_update_counts.get(pair_key, 0)
                >= self._reconnect_filter_update_threshold
                for pair_key in relevant_pairs
            ):
                self._recovery_release_pending[point_index] = True

    def _activate_pending_recoveries(self) -> None:
        """Release warmed points together at the next iteration boundary."""
        releasable = np.logical_and(
            self._recovery_release_pending,
            self._communication_enabled,
        )
        if not bool(np.any(releasable)):
            return
        released_points = set(np.flatnonzero(releasable).tolist())
        self._recovering_points[releasable] = False
        self._recovery_release_pending[releasable] = False
        self._recovery_ramp_steps[releasable] = 0
        self._sync_guidance_communication(
            preserve_readiness_for=released_points,
        )

    def _advance_recovery_ramps(self) -> None:
        """Advance active recovery ramps by one simulation time step."""
        ramping = self._recovery_ramp_steps >= 0
        if not bool(np.any(ramping)):
            return
        self._recovery_ramp_steps[ramping] += 1
        completed = self._recovery_ramp_steps >= self._recovery_ramp_total_steps
        self._recovery_ramp_steps[completed] = -1

    def _point_recovery_weight(self, point_index: int) -> float:
        """Return one point's current contribution multiplier."""
        step = int(self._recovery_ramp_steps[point_index])
        if step < 0:
            return 1.0
        progress = min(
            max(step / self._recovery_ramp_total_steps, 0.0),
            1.0,
        )
        return float(
            float(self.cfg.runtime.reconnect_ramp_initial_weight)
            + (1.0 - float(self.cfg.runtime.reconnect_ramp_initial_weight))
            * progress
        )

    def _pair_recovery_weights(
        self,
        pair_keys: tuple[PairKey, ...] | list[PairKey],
    ) -> dict[PairKey, float]:
        """Return symmetric pair weights using the less-recovered endpoint."""
        return {
            pair_key: min(
                self._point_recovery_weight(pair_key[0]),
                self._point_recovery_weight(pair_key[1]),
            )
            for pair_key in pair_keys
        }

    def _communicating_pair_keys(self, point_index: int) -> tuple[PairKey, ...]:
        """Return filters currently relevant to one physically connected point."""
        if not bool(self._communication_enabled[point_index]):
            return ()
        return tuple(
            (min(point_index, other_index), max(point_index, other_index))
            for other_index in range(len(self.points))
            if other_index != point_index
            and bool(self._communication_enabled[other_index])
        )

    def _reset_recovery_counts_for_point(self, point_index: int) -> None:
        """Reset every pair counter involving a point whose link state changed."""
        for other_index in range(len(self.points)):
            if other_index == point_index:
                continue
            pair_key = (
                (point_index, other_index)
                if point_index < other_index
                else (other_index, point_index)
            )
            self._recovery_filter_update_counts[pair_key] = 0

    def _sync_guidance_communication(
        self,
        *,
        preserve_readiness_for: set[int] | None = None,
    ) -> None:
        """Apply the communication mask visible to guidance backends."""
        preserve_readiness_for = preserve_readiness_for or set()
        guidance_enabled = np.logical_and(
            self._communication_enabled,
            np.logical_not(self._recovering_points),
        )
        changed = set(
            np.flatnonzero(guidance_enabled != self._guidance_enabled).tolist()
        )
        if not changed:
            return

        if self._uses_native_guidance_runtime:
            native_readiness = {
                (point_index, pair_key): (
                    bool(point.ekf_acceleration_ready_by_pair[pair_key]),
                    bool(point.ekf_range_ready_by_pair[pair_key]),
                )
                for point_index, point in enumerate(self.points)
                for pair_key in point.ekf_ready_by_pair
                if not preserve_readiness_for.isdisjoint(pair_key)
            }
            for point_index, controller in enumerate(self.controllers):
                controller.set_native_runtime_communication(guidance_enabled)
            for (point_index, pair_key), (acceleration_ready, range_ready) in (
                native_readiness.items()
            ):
                pair_filter = self.points[pair_key[0]].ekf_filters.get(pair_key)
                if pair_filter is None:
                    continue
                if acceleration_ready:
                    self.controllers[point_index].publish_native_runtime_estimate(
                        pair_key,
                        pair_filter,
                        measurement_kind="acceleration",
                    )
                if range_ready:
                    self.controllers[point_index].publish_native_runtime_estimate(
                        pair_key,
                        pair_filter,
                        measurement_kind="range",
                    )
            for point_index in range(len(self.controllers)):
                self.refresh_native_readiness(point_index)
        else:
            for point in self.points:
                for pair_key in point.ekf_ready_by_pair:
                    if (
                        changed.isdisjoint(pair_key)
                        or not preserve_readiness_for.isdisjoint(pair_key)
                    ):
                        continue
                    point.ekf_ready_by_pair[pair_key] = False
                    point.ekf_acceleration_ready_by_pair[pair_key] = False
                    point.ekf_range_ready_by_pair[pair_key] = False
                    point.ekf_barometer_ready_by_pair[pair_key] = False

        self._guidance_enabled = guidance_enabled

    def _clear_readiness_for_changed_points(
        self,
        changed: set[int],
    ) -> None:
        """Clear stale measurements for pairs affected by a physical link change."""
        for point_index, point in enumerate(self.points):
            for pair_key in point.ekf_ready_by_pair:
                if changed.isdisjoint(pair_key):
                    continue
                if self._uses_native_guidance_runtime:
                    if point_index not in pair_key:
                        continue
                    self.controllers[
                        point_index
                    ].clear_native_runtime_pair_readiness(pair_key)
                else:
                    point.ekf_ready_by_pair[pair_key] = False
                    point.ekf_acceleration_ready_by_pair[pair_key] = False
                    point.ekf_range_ready_by_pair[pair_key] = False
                    point.ekf_barometer_ready_by_pair[pair_key] = False

        if self._uses_native_guidance_runtime:
            for point_index in range(len(self.points)):
                self.refresh_native_readiness(point_index)

    def refresh_native_readiness(self, point_index: int) -> None:
        """Refresh Python diagnostic mirrors from the native runtime, if used."""
        if not self._uses_native_guidance_runtime:
            return
        if self._profile_backends:
            self._native_readiness_sync_count += 1
        point = self.points[point_index]
        self.controllers[point_index].sync_native_runtime_readiness_maps(
            ekf_ready_by_pair=point.ekf_ready_by_pair,
            ekf_acceleration_ready_by_pair=(
                point.ekf_acceleration_ready_by_pair
            ),
            ekf_range_ready_by_pair=point.ekf_range_ready_by_pair,
            ekf_barometer_ready_by_pair=point.ekf_barometer_ready_by_pair,
        )

    def _algorithm_control_update_due(self, point_index: int) -> bool:
        """Return whether the algorithm-driven desired acceleration should refresh now."""
        elapsed = float(self._algorithm_control_elapsed_s[point_index])
        update_due = elapsed + 1e-12 >= self._control_update_interval_s
        if update_due:
            elapsed -= self._control_update_interval_s
        elapsed += float(self.cfg.runtime.dt)
        self._algorithm_control_elapsed_s[point_index] = elapsed
        return update_due

    def _arm_algorithm_control_update(self, point_index: int) -> None:
        """Force the next algorithm-control step to refresh immediately."""
        self._algorithm_control_elapsed_s[point_index] = self._control_update_interval_s

    def _ekf_filters_for_point(self, point_index: int) -> dict[PairKey, RelativeRangeEKF]:
        """Collect the pairwise EKF filters relevant to one point.

        In swarm mode these are per-pair views of the point's OWN copy.
        """
        local_filters: dict[PairKey, RelativeRangeEKF] = {}
        if self._uses_swarm_estimator:
            assert self.swarm_filters is not None
            own = self.swarm_filters[point_index]
            for other_index in range(len(self.points)):
                if other_index != point_index:
                    pair_key = (min(point_index, other_index), max(point_index, other_index))
                    local_filters[pair_key] = own.pair_view(*pair_key)
            return local_filters
        for other_index in range(len(self.points)):
            if other_index == point_index:
                continue
            pair_key = (point_index, other_index) if point_index < other_index else (other_index, point_index)
            pair_filter = self.points[pair_key[0]].ekf_filters.get(pair_key)
            if pair_filter is not None:
                local_filters[pair_key] = pair_filter
        return local_filters

    def _finalize_step(self, updated_points: list[Point]) -> None:
        """Commit updated points and advance scenario state for the next iteration."""
        self.points = updated_points
        if self._uses_native_guidance_runtime:
            for point_index in range(len(updated_points)):
                self.refresh_native_readiness(point_index)
        positions = np.asarray(points_positions(updated_points), dtype=float).copy()
        point_count = int(positions.shape[0])
        upper_i, upper_j = np.triu_indices(point_count, k=1)
        pair_distances = indexed_pair_distances(
            positions,
            upper_i,
            upper_j,
        )
        self._current_step_state = PointRuntimeState(
            it=int(self._iteration),
            positions=positions,
            communication_enabled=self._communication_enabled.copy(),
            pair_distances=np.asarray(pair_distances, dtype=float),
        )
        self._update_min_distance(pair_distances)
        self.safety_monitor.update(positions)
        self.scenario_adapter.advance_all(self._iteration)
        self._iteration += 1

    def _acceleration_for_desired_velocity(
        self,
        *,
        point: Point,
        desired_velocity: np.ndarray,
    ) -> np.ndarray:
        """Convert a desired velocity command into an acceleration command."""
        dt = self.cfg.runtime.dt

        desired_velocity = np.asarray(desired_velocity, dtype=float)
        current_velocity = np.asarray(point.velocity, dtype=float)
        noise_std = float(self.cfg.runtime.guidance_velocity_noise_std)
        if noise_std != 0.0:
            current_velocity = current_velocity + np.asarray(
                self.rng.normal(loc=0.0, scale=noise_std, size=desired_velocity.shape),
                dtype=float,
            )
        return (desired_velocity - current_velocity) / dt

    def _update_min_distance(self, pair_distances: np.ndarray) -> None:
        if pair_distances.size == 0:
            return
        self.min_dist = min(
            float(self.min_dist),
            float(np.min(pair_distances)),
        )


def effective_integral_band(runtime, desired_distances) -> float:
    """Integrator freeze band: max(band, factor * largest target distance)."""
    band = float(runtime.guidance_integral_error_band)
    factor = float(getattr(runtime, "guidance_integral_error_band_factor", 0.0) or 0.0)
    if factor > 0.0 and desired_distances is not None:
        d = np.asarray(desired_distances, dtype=float)
        if d.size and np.all(np.isfinite(d)):
            band = max(band, factor * float(np.max(d)))
    return band


def effective_speed_coef(runtime, n_points: int) -> float:
    """speed_coef scaled by speed_coef_ref_neighbours / (N - 1) when set."""
    ref = float(getattr(runtime, "speed_coef_ref_neighbours", 0.0) or 0.0)
    coef = float(runtime.speed_coef)
    return coef * ref / (n_points - 1) if ref > 0.0 and n_points > 1 else coef
