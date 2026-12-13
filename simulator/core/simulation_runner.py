"""Execution-only main simulation loop for simulator."""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING, Callable, Optional, TypeAlias

import numpy as np

from simulator.estimation import RelativeRangeEKF, RelativeRangeEKFConfig
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig, build_replicated_swarm_ekfs
from simulator.estimation.relative_range_ekf_initialization import (
    EKFInitialStateMap,
    RelativeEKFInitialState,
    build_mds_positions,
    initialize_relative_state,
    resolve_random_half_range,
)
from simulator.config import EkfInitializationMode, EstimatorStructure, EvaluationMetric
from simulator.core.geometry import (
    point_error_evaluation_from_pair_errors,
    indexed_pair_distances,
    relative_altitude_rmse,
    sample_point_distance_biases,
    validate_distances,
)
from simulator.core.setup import SimulationInputs
from simulator.core.engine import SimulationEngine
from simulator.core.models import PairKey, Point, SimulationResult, points_positions
from simulator.core.sensors import SensorEmulator

logger = logging.getLogger(__name__)

if TYPE_CHECKING:
    from simulator.core.engine import PointRuntimeState

EngineCallback: TypeAlias = Callable[[np.ndarray, float], None]
StateCallback: TypeAlias = Callable[["PointRuntimeState", float], None]
StopPredicate: TypeAlias = Callable[[], bool]
PauseWaiter: TypeAlias = Callable[[], None]
IterationCallback: TypeAlias = Callable[[int], None]


class SimulationSummaryResult:
    """Compact aggregate produced without retaining per-frame histories."""

    __slots__ = (
        "final_evaluation_value",
        "minimum_evaluation_value",
        "mean_evaluation_value",
        "relative_altitude_rmse_m",
        "iteration_count",
    )

    def __init__(
        self,
        final_evaluation_value: float | None,
        minimum_evaluation_value: float | None,
        mean_evaluation_value: float | None,
        iteration_count: int,
        relative_altitude_rmse_m: float | None = None,
    ) -> None:
        self.final_evaluation_value = final_evaluation_value
        self.minimum_evaluation_value = minimum_evaluation_value
        self.mean_evaluation_value = mean_evaluation_value
        self.relative_altitude_rmse_m = relative_altitude_rmse_m
        self.iteration_count = int(iteration_count)


class SimulationRunner:
    """Owner of the full simulation run lifecycle."""

    def __init__(
        self,
        simulation_inputs: SimulationInputs,
        callback: Optional[EngineCallback] = None,
        state_callback: Optional[StateCallback] = None,
        should_stop: Optional[StopPredicate] = None,
        wait_if_paused: Optional[PauseWaiter] = None,
        compute_point_error: bool = True,
        profile_backends: bool = False,
        collect_ekf_diagnostics: bool = True,
        retain_metric_histories: bool = True,
    ) -> None:
        """Initialize runner dependencies and prepare the first simulation state."""
        self.simulation_inputs = simulation_inputs
        self.cfg = simulation_inputs.cfg
        self.rng = np.random.default_rng(self.cfg.seed)
        self.adapter = self.simulation_inputs.scenario_adapter
        self.num_points = self.adapter.num_points
        self._distance_biases = sample_point_distance_biases(
            self.num_points,
            distance_bias_std=float(self.cfg.sensors.distance_bias_std),
            rng=self.rng,
        )
        self._pair_i, self._pair_j = np.triu_indices(self.num_points, k=1)
        desired_distances = np.asarray(
            self.simulation_inputs.targets.desired_distances,
            dtype=float,
        )
        validate_distances(desired_distances, self.num_points)
        self._desired_pair_distances = np.asarray(
            desired_distances[self._pair_i, self._pair_j],
            dtype=float,
        )
        self._desired_relative_altitudes = np.asarray(
            self.simulation_inputs.targets.desired_relative_altitudes,
            dtype=float,
        )
        self.profile_backends = bool(profile_backends)
        self.collect_ekf_diagnostics = bool(collect_ekf_diagnostics)
        self.retain_metric_histories = bool(retain_metric_histories)
        self._initialize_points()
        self.engine = self._create_simulation_engine()
        self.positions_history: list[np.ndarray] = []
        self.loss_history: list[float] = []
        self.evaluation_histories: dict[str, list[float]] = {
            EvaluationMetric.MAE.value: [],
            EvaluationMetric.RMSE.value: [],
        }
        self.point_error_histories: dict[str, list[np.ndarray]] = {
            EvaluationMetric.MAE.value: [],
            EvaluationMetric.RMSE.value: [],
        }
        self.point_error_stddev_history: list[np.ndarray] = []
        self.communication_history: list[np.ndarray] = []
        self.latest_evaluation_metrics: dict[str, float] = {}
        self.latest_point_errors_by_metric: dict[str, np.ndarray] = {}
        self.latest_point_error_stddevs: np.ndarray | None = None
        self.latest_point_error_summaries: dict[str, float] = {}
        self.latest_point_errors: np.ndarray | None = None
        self.latest_mean_point_error: float | None = None
        self.callback = callback
        self.state_callback = state_callback
        self.should_stop = should_stop
        self.wait_if_paused = wait_if_paused
        self.compute_point_error = bool(compute_point_error)
        self._state_callback_count = 0
        self._iteration_callback_count = 0

    def run(self) -> SimulationResult:
        """Execute the simulation and retain its frame-level histories."""
        self._reset_run_tracking()

        for it in range(int(self.cfg.runtime.max_iterations)):
            # Check for cancellation after a pause so a cancelled run cannot
            # advance by one more step when it resumes.
            self._wait_if_paused()
            if self._should_stop():
                break

            self.points = self.engine.step()

            # Record the completed frame and notify interested consumers.
            self._publish_iteration(it)

        # This also supplies the current state when no iteration was completed.
        return self._build_simulation_result()

    def _build_history_arrays(self) -> tuple[np.ndarray, np.ndarray]:
        """Convert retained frame histories to the public result layout."""
        positions_history = (
            np.stack(self.positions_history, axis=1)
            if self.positions_history
            else np.asarray(points_positions(self.points), dtype=float)[:, None, :]
        )
        communication_history = (
            np.asarray(self.communication_history, dtype=bool)
            if self.communication_history
            else self.adapter.communication_enabled_mask()[None, :]
        )
        return positions_history, communication_history

    def _build_simulation_result(self) -> SimulationResult:
        """Build the public result from the histories retained during a run."""
        positions_history, communication_history = self._build_history_arrays()
        return SimulationResult(
            positions_history=positions_history,
            loss_history=np.asarray(self.loss_history, dtype=float),
            spatial_dimension=self.cfg.spatial_dimension.value,
            communication_history=communication_history,
            evaluation_histories={
                name: np.asarray(history, dtype=float)
                for name, history in self.evaluation_histories.items()
            },
            point_error_histories={
                name: (
                    np.asarray(history, dtype=float)
                    if history
                    else np.empty((0, self.num_points), dtype=float)
                )
                for name, history in self.point_error_histories.items()
            } if self.compute_point_error else {},
            point_error_stddev_history=(
                np.asarray(self.point_error_stddev_history, dtype=float)
                if self.point_error_stddev_history
                else np.empty((0, self.num_points), dtype=float)
            ) if self.compute_point_error else None,
        )

    def run_summary(
        self,
        *,
        iteration_callback: IterationCallback | None = None,
    ) -> SimulationSummaryResult:
        """Execute the simulation and return aggregate loss statistics only."""
        self._reset_run_tracking()
        iteration_count = 0
        # Preallocate only the loss values needed for the final aggregates.
        loss_values = np.empty(int(self.cfg.runtime.max_iterations), dtype=float)

        for it in range(int(self.cfg.runtime.max_iterations)):
            # Match the cooperative pause and cancellation order used by run().
            self._wait_if_paused()
            if self._should_stop():
                break

            self.points = self.engine.step()
            state = self.engine.current_step_state
            if state is None:
                raise RuntimeError(
                    "SimulationEngine.step() did not record a current_step_state"
                )
            frame_loss = self._compute_frame_loss(state.positions)
            loss_values[iteration_count] = frame_loss
            iteration_count += 1
            self._emit_iteration_callback(
                iteration_callback,
                iteration_count=iteration_count,
            )
            self._log_iteration(it)

        # Ignore unused capacity when the run stopped before max_iterations.
        completed_losses = loss_values[:iteration_count]
        final_relative_altitude_rmse = relative_altitude_rmse(
            points_positions(self.points),
            self._desired_relative_altitudes,
        )
        if iteration_count == 0:
            return SimulationSummaryResult(
                None,
                None,
                None,
                0,
                final_relative_altitude_rmse,
            )
        return SimulationSummaryResult(
            final_evaluation_value=float(completed_losses[-1]),
            minimum_evaluation_value=float(np.min(completed_losses)),
            mean_evaluation_value=float(np.mean(completed_losses)),
            iteration_count=iteration_count,
            relative_altitude_rmse_m=final_relative_altitude_rmse,
        )

    def _reset_run_tracking(self) -> None:
        self.positions_history = []
        self.loss_history = []
        self.evaluation_histories = {
            EvaluationMetric.MAE.value: [],
            EvaluationMetric.RMSE.value: [],
        }
        self.point_error_histories = {
            EvaluationMetric.MAE.value: [],
            EvaluationMetric.RMSE.value: [],
        }
        self.point_error_stddev_history = []
        self.communication_history = []
        self.latest_evaluation_metrics = {}
        self.latest_point_errors_by_metric = {}
        self.latest_point_error_stddevs = None
        self.latest_point_error_summaries = {}
        self.latest_point_errors = None
        self.latest_mean_point_error = None
        self._state_callback_count = 0
        self._iteration_callback_count = 0

    def performance_snapshot(self) -> dict[str, int | float | bool]:
        """Return opt-in backend counters plus retained-runner work units."""
        snapshot = self.engine.backend_performance_snapshot()
        snapshot.update(
            {
                "stored_position_frame_count": len(self.positions_history),
                "stored_communication_frame_count": len(self.communication_history),
                "stored_metric_frame_count": len(self.loss_history),
                "state_callback_count": self._state_callback_count,
                "iteration_callback_count": self._iteration_callback_count,
            }
        )
        return snapshot


    @property
    def ekf_initialization(self) -> EkfInitializationMode:
        """Return the configured EKF initialization strategy."""
        return self.cfg.runtime.ekf_initialization

    def _initialize_points(self):
        """Create runtime points and attach their per-point helpers."""
        self.points = []
        for i in range(self.num_points):
            initial_values = self.adapter.get_initial_values(i)
            point = Point(
                index=i,
                position=initial_values.position,
                velocity=initial_values.velocity,
                acceleration=initial_values.acceleration,
                desired_acceleration=initial_values.desired_acceleration,
                desired_distances=initial_values.desired_distances,
                desired_relative_altitudes=initial_values.desired_relative_altitudes,
            )
            self.points.append(point)

        self._initialize_point_ekf_ready_maps()
        self._initialize_point_ekf_filters()
        self._initialize_point_sensor_emulators()

    def _create_simulation_engine(self):
        """Build the simulation engine around the initialized points."""
        return SimulationEngine(
            self.cfg,
            self.adapter,
            self.points,
            rng=self.rng,
            profile_backends=self.profile_backends,
            swarm_filters=self._build_swarm_filters(),
        )

    def _build_swarm_filters(self) -> list[SwarmEKF] | None:
        """One swarm EKF copy per point, initialized from the commanded formation (R3)."""
        if self.cfg.runtime.estimator_structure is not EstimatorStructure.SWARM:
            return None
        return build_replicated_swarm_ekfs(
            self.num_points,
            initial_positions=np.asarray(self.simulation_inputs.targets.desired_points, dtype=float),
            spatial_dimension=self.cfg.spatial_dimension.axis_count,
            cfg=SwarmEKFConfig.from_simulation_config(self.cfg),
        )

    def build_ekf_initialization_data(self) -> EKFInitialStateMap:
        """Build the pairwise EKF initial-state map for the active mode."""
        positions = np.stack([np.asarray(point.position, dtype=float) for point in self.points], axis=0)
        velocities = np.stack([np.asarray(point.velocity, dtype=float) for point in self.points], axis=0)

        match self.ekf_initialization:
            case EkfInitializationMode.MDS:
                return self._build_mds_ekf_initialization_data(positions=positions)
            case EkfInitializationMode.TRUE_STATE:
                return self._build_true_state_ekf_initialization_data(positions=positions, velocities=velocities)
            case EkfInitializationMode.RANDOM:
                return self._build_random_ekf_initialization_data(zero_velocity=False)
            case EkfInitializationMode.RANDOM_POSITION_ZERO_VELOCITY:
                return self._build_random_ekf_initialization_data(zero_velocity=True)
        raise ValueError(f"Unsupported EKF initialization mode: {self.ekf_initialization}")

    def _build_mds_ekf_initialization_data(self, *, positions: np.ndarray) -> EKFInitialStateMap:
        """Build pairwise EKF initial states from one MDS-derived layout."""
        mds_positions = build_mds_positions(
            positions=positions,
            cfg=self.cfg,
            rng=self.rng,
            distance_biases=self._distance_biases,
        )
        if mds_positions is None:
            raise ValueError("MDS positions could not be built for EKF initialization")
        return self._build_pairwise_ekf_initialization_data_from_absolute(
            mds_positions
        )

    def _build_true_state_ekf_initialization_data(
        self,
        *,
        positions: np.ndarray,
        velocities: np.ndarray,
    ) -> EKFInitialStateMap:
        """Build pairwise EKF initial states from the true relative motion state."""
        initialization_data: EKFInitialStateMap = {}
        dimension = self.cfg.spatial_dimension.axis_count
        for i_idx in range(self.num_points):
            for j_idx in range(i_idx + 1, self.num_points):
                initialization_data[(i_idx, j_idx)] = RelativeEKFInitialState(
                    initial_relative_position=np.asarray(
                        positions[j_idx, :dimension] - positions[i_idx, :dimension],
                        dtype=float,
                    ),
                    initial_relative_velocity=np.asarray(
                        velocities[j_idx, :dimension] - velocities[i_idx, :dimension],
                        dtype=float,
                    ),
                )
        return initialization_data

    def _build_random_ekf_initialization_data(self, *, zero_velocity: bool) -> EKFInitialStateMap:
        """Build pairwise EKF initial states from bounded random samples."""
        bound = resolve_random_half_range(self.cfg)
        dimension = self.cfg.spatial_dimension.axis_count
        initialization_data: EKFInitialStateMap = {}
        for i_idx in range(self.num_points):
            for j_idx in range(i_idx + 1, self.num_points):
                initial_velocity = np.zeros(dimension, dtype=float) if zero_velocity else np.asarray(
                    self.rng.uniform(-bound, bound, size=dimension),
                    dtype=float,
                )
                initialization_data[(i_idx, j_idx)] = RelativeEKFInitialState(
                    initial_relative_position=np.asarray(
                        self.rng.uniform(-bound, bound, size=dimension),
                        dtype=float,
                    ),
                    initial_relative_velocity=initial_velocity,
                )
        return initialization_data

    def _build_pairwise_ekf_initialization_data_from_absolute(
        self,
        positions: np.ndarray,
    ) -> EKFInitialStateMap:
        """Convert absolute positions into pairwise EKF initial states."""
        initialization_data: EKFInitialStateMap = {}
        positions = np.asarray(positions, dtype=float)
        for i_idx in range(self.num_points):
            for j_idx in range(i_idx + 1, self.num_points):
                initialization_data[(i_idx, j_idx)] = RelativeEKFInitialState(
                    initial_relative_position=np.asarray(
                        positions[j_idx] - positions[i_idx],
                        dtype=float,
                    ),
                    initial_relative_velocity=np.zeros(positions.shape[1], dtype=float),
                )
        return initialization_data

    def _build_pairwise_ekf_initialization_data_from_absolute_xy(
        self,
        positions_xy: np.ndarray,
    ) -> EKFInitialStateMap:
        """Backward-compatible wrapper for planar initialization tests."""
        return self._build_pairwise_ekf_initialization_data_from_absolute(
            np.asarray(positions_xy, dtype=float)
        )

    def _initialize_point_ekf_ready_maps(self) -> None:
        """Populate each point's EKF readiness map for all relevant pairs."""
        for point_index, point in enumerate(self.points):
            ready_map = self._get_relevant_pair_keys_for_point(point_index)
            point.ekf_ready_by_pair = dict(ready_map)
            point.ekf_acceleration_ready_by_pair = dict(ready_map)
            point.ekf_range_ready_by_pair = dict(ready_map)
            point.ekf_barometer_ready_by_pair = dict(ready_map)

    def _initialize_point_ekf_filters(self) -> None:
        """Populate each point's owned EKF filters from one shared init map."""
        ekf_initial_state = self.build_ekf_initialization_data()
        
        for point_index, point in enumerate(self.points):
            point.ekf_filters = self._build_ekf_filters_for_point(
                point_index,
                ekf_initial_state=ekf_initial_state,
            )

    def _initialize_point_sensor_emulators(self) -> None:
        """Attach a sensor emulator instance to every runtime point."""
        for point_index, point in enumerate(self.points):
            point.sensor_emulator = self._get_sensor_emulator_for_point(point_index)

    def _get_relevant_pair_keys_for_point(self, point_index: int) -> dict[PairKey, bool]:
        """Return all pair keys that participate in one point's local EKF state."""
        if point_index < 0 or point_index >= self.num_points:
            raise ValueError("point_index must reference an existing point")
        ready_by_pair: dict[PairKey, bool] = {}
        for other_index in range(self.num_points):
            if other_index == point_index:
                continue
            pair_key = (min(int(point_index), int(other_index)), max(int(point_index), int(other_index)))
            ready_by_pair[pair_key] = False
        return ready_by_pair
        
    def _build_ekf_filters_for_point(
        self,
        point_index: int,
        *,
        ekf_initial_state: EKFInitialStateMap,
    ) -> dict[PairKey, RelativeRangeEKF]:
        """Build the EKF filters owned by one point from precomputed pair states."""
        if self.points[point_index] is None:
            raise ValueError("Point must be initialized before creating EKF filters")

        filters: dict[PairKey, RelativeRangeEKF] = {}
        for j_idx in range(point_index + 1, self.num_points):
            init_position, init_velocity = initialize_relative_state(
                i_idx=point_index,
                j_idx=j_idx,
                ekf_initial_state=ekf_initial_state,
            )
            pair_key = (point_index, int(j_idx))
            filters[pair_key] = RelativeRangeEKF(
                initial_relative_position=init_position,
                initial_relative_velocity=init_velocity,
                spatial_dimension=self.cfg.spatial_dimension.axis_count,
                cfg=RelativeRangeEKFConfig.from_simulation_config(self.cfg),
                backend=self.cfg.runtime.ekf_backend,
                collect_diagnostics=getattr(
                    self,
                    "collect_ekf_diagnostics",
                    True,
                ),
            )

        return filters

    def _get_sensor_emulator_for_point(self, point_index: int):
        """Create the sensor emulator assigned to one point."""
        return SensorEmulator(
            point_index=int(point_index),
            cfg=self.cfg,
            rng=self.rng,
            distance_biases=self._distance_biases,
            communication_enabled_for_point=self.adapter.communication_enabled_for_point,
        )

    def _publish_iteration(self, iteration: int) -> None:
        """Dispatch per-iteration side effects after one engine step."""
        state = self.engine.current_step_state
        if state is None:
            raise RuntimeError("SimulationEngine.step() did not record a current_step_state")
        self.positions_history.append(state.positions)
        self.communication_history.append(
            np.asarray(state.communication_enabled, dtype=bool).copy()
        )
        frame_loss = self._compute_frame_loss(state.positions)
        if self.retain_metric_histories:
            self.loss_history.append(frame_loss)
            for name, value in self.latest_evaluation_metrics.items():
                self.evaluation_histories[name].append(float(value))
            if self.compute_point_error:
                for name, point_errors in self.latest_point_errors_by_metric.items():
                    self.point_error_histories[name].append(
                        np.asarray(point_errors, dtype=float).copy()
                    )
                if self.latest_point_error_stddevs is not None:
                    self.point_error_stddev_history.append(
                        np.asarray(self.latest_point_error_stddevs, dtype=float).copy()
                    )
        self._emit_callback(positions=state.positions, frame_loss=frame_loss)
        self._emit_state_callback(state=state, frame_loss=frame_loss)
        self._log_iteration(iteration)

    def _compute_frame_loss(self, positions: np.ndarray) -> float:
        """Compute one loss value and cache the per-point decomposition."""
        state = self.engine.current_step_state
        if state is not None and state.pair_distances is not None:
            current_pair_distances = np.asarray(state.pair_distances, dtype=float)
        else:
            current_pair_distances = self._compute_current_pair_distances(positions)
        pair_errors = current_pair_distances - self._desired_pair_distances
        evaluation = point_error_evaluation_from_pair_errors(
            pair_errors,
            point_count=self.num_points,
            pair_i=self._pair_i,
            pair_j=self._pair_j,
            compute_point_errors=self.compute_point_error,
        )
        self.latest_evaluation_metrics = evaluation.metrics
        self.latest_point_errors_by_metric = evaluation.point_errors
        self.latest_point_error_summaries = evaluation.summaries
        selected_metric = self.cfg.runtime.evaluation_metric.value
        self.latest_point_error_stddevs = (
            evaluation.point_error_stddevs.copy()
            if selected_metric == EvaluationMetric.MAE.value and self.compute_point_error
            else None
        )
        if not self.compute_point_error:
            self.latest_point_errors = None
            self.latest_mean_point_error = None
            return float(self.latest_evaluation_metrics[selected_metric])
        self.latest_point_errors = self.latest_point_errors_by_metric[
            selected_metric
        ].copy()
        self.latest_mean_point_error = self.latest_point_error_summaries[
            selected_metric
        ]
        return float(self.latest_evaluation_metrics[selected_metric])

    def _compute_current_pair_distances(self, positions: np.ndarray) -> np.ndarray:
        """Compute strict-upper-triangle distances in cached pair order."""
        point_positions = np.asarray(positions, dtype=float)
        return indexed_pair_distances(
            point_positions,
            self._pair_i,
            self._pair_j,
        )

    def _compute_current_distances(self, positions: np.ndarray) -> np.ndarray:
        """Compute the distance matrix for the current true positions once."""
        point_positions = np.asarray(positions, dtype=float)
        n = point_positions.shape[0]
        current_distances = np.zeros((n, n), dtype=float)
        pair_distances = self._compute_current_pair_distances(point_positions)
        current_distances[self._pair_i, self._pair_j] = pair_distances
        current_distances[self._pair_j, self._pair_i] = pair_distances
        return current_distances

    def _emit_callback(self, *, positions: np.ndarray, frame_loss: float) -> None:
        """Send the latest point positions and frame loss to the optional callback."""
        if self.callback is None:
            return

        try:
            self.callback(np.asarray(positions, dtype=float).copy(), float(frame_loss))
        except Exception:
            logger.exception("Visualization callback raised an exception")

    def _emit_state_callback(self, *, state: "PointRuntimeState", frame_loss: float) -> None:
        """Send the full latest runtime frame to state-aware consumers."""
        if self.state_callback is None:
            return

        try:
            if self.profile_backends:
                self._state_callback_count += 1
            self.state_callback(
                type(state)(
                    it=int(state.it),
                    positions=np.asarray(state.positions, dtype=float).copy(),
                    communication_enabled=np.asarray(
                        state.communication_enabled,
                        dtype=bool,
                    ).copy(),
                    pair_distances=(
                        None
                        if state.pair_distances is None
                        else np.asarray(state.pair_distances, dtype=float).copy()
                    ),
                ),
                float(frame_loss),
            )
        except Exception:
            logger.exception("Simulation state callback raised an exception")

    def _emit_iteration_callback(
        self,
        callback: IterationCallback | None,
        *,
        iteration_count: int,
    ) -> None:
        if callback is None:
            return
        try:
            if self.profile_backends:
                self._iteration_callback_count += 1
            callback(int(iteration_count))
        except Exception:
            logger.exception("Simulation iteration callback raised an exception")

    def _should_stop(self) -> bool:
        """Return whether one external caller requested a cooperative stop."""
        if self.should_stop is None:
            return False

        try:
            return bool(self.should_stop())
        except Exception:
            logger.exception("Simulation stop predicate raised an exception")
            return False

    def _wait_if_paused(self) -> None:
        """Block cooperatively while one external caller keeps the run paused."""
        if self.wait_if_paused is None:
            return

        try:
            self.wait_if_paused()
        except Exception:
            logger.exception("Simulation pause waiter raised an exception")

    def _log_iteration(self, iteration: int) -> None:
        """Write debug logging for the current simulation iteration."""
        logger.debug(
            "Iteration = %d | Simulation time = %.2f | min pairwise distance: %.4f",
            iteration,
            iteration * self.cfg.runtime.dt,
            self.engine.min_dist,
        )
