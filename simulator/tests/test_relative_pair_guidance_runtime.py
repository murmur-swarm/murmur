from __future__ import annotations

import unittest

import numpy as np

from simulator.estimation import RelativeRangeEKF
from simulator.control import (
    LocalPairGuidanceInput,
    RelativePairController,
    calculate_relative_pair_acceleration,
)


def _ready_filter(
    relative_position_xy: np.ndarray,
    relative_velocity_xy: np.ndarray | None = None,
) -> RelativeRangeEKF:
    ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray(relative_position_xy, dtype=float))
    if relative_velocity_xy is not None:
        ekf._ekf.x[2:] = np.asarray(relative_velocity_xy, dtype=float)
    ekf.ready = True
    return ekf


def _filter_3d(relative_position: np.ndarray) -> RelativeRangeEKF:
    return RelativeRangeEKF(
        initial_relative_position=np.asarray(relative_position, dtype=float),
        spatial_dimension=3,
    )


class RelativePairAccelerationLawTests(unittest.TestCase):
    """a_i = sum_j w_ij s (k_p e_ij r_ij/|r_ij| + k_p lambda e_h,ij e_z + k_v v_ij)."""

    @staticmethod
    def _guidance_input(
        *,
        point_index: int,
        dimension: int,
        desired_distances: np.ndarray,
        ekf_filters: dict[tuple[int, int], RelativeRangeEKF],
        ekf_ready_by_pair: dict[tuple[int, int], bool],
        current_velocity: np.ndarray | None = None,
        dt: float = 0.5,
        pair_weights: dict[tuple[int, int], float] | None = None,
        spatial_dimension: int = 2,
        desired_relative_altitudes: np.ndarray | None = None,
        relative_altitude_weight: float = 1.0,
        position_gain: float = 1.0,
        velocity_gain: float = 1.0,
        oracle_relative_states=None,
    ) -> LocalPairGuidanceInput:
        return LocalPairGuidanceInput(
            point_index=point_index,
            dimension=dimension,
            speed_coef=0.25,
            current_velocity=np.zeros(dimension, dtype=float) if current_velocity is None else np.asarray(current_velocity, dtype=float),
            dt=dt,
            desired_distances=np.asarray(desired_distances, dtype=float),
            ekf_filters=ekf_filters,
            ekf_ready_by_pair=ekf_ready_by_pair,
            pair_weights=pair_weights,
            spatial_dimension=spatial_dimension,
            desired_relative_altitudes=desired_relative_altitudes,
            relative_altitude_weight=relative_altitude_weight,
            position_gain=position_gain,
            velocity_gain=velocity_gain,
            oracle_relative_states=oracle_relative_states,
        )

    def test_three_dimensional_law_adds_range_and_altitude_terms(self) -> None:
        guidance_input = LocalPairGuidanceInput(
            point_index=0,
            dimension=3,
            spatial_dimension=3,
            speed_coef=0.25,
            current_velocity=np.zeros(3, dtype=float),
            dt=0.1,
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): _filter_3d([0.0, 0.0, 2.0])},
            ekf_ready_by_pair={(0, 1): True},
            ekf_barometer_ready_by_pair={(0, 1): True},
        )

        acceleration = calculate_relative_pair_acceleration(guidance_input)

        # range: 1 * (2 - 1) * e_z; altitude: 1 * 1 * (2 - 0) * e_z
        np.testing.assert_allclose(acceleration, [0.0, 0.0, 0.75], atol=1e-12)
        self.assertFalse(guidance_input.ekf_barometer_ready_by_pair[(0, 1)])

    def test_altitude_term_corrects_z_when_range_is_already_exact(self) -> None:
        acceleration = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=0,
            dimension=3,
            spatial_dimension=3,
            desired_distances=np.asarray([0.0, 2.0]),
            desired_relative_altitudes=np.asarray([0.0, 0.0]),
            ekf_filters={(0, 1): _filter_3d([np.sqrt(3.0), 0.0, 1.0])},
            ekf_ready_by_pair={(0, 1): True},
        ))

        np.testing.assert_allclose(acceleration, [0.0, 0.0, 0.25], atol=1e-12)

    def test_altitude_term_is_opposite_at_both_endpoints(self) -> None:
        pair_filter = _filter_3d([np.sqrt(3.0), 0.0, 1.0])
        first = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=0,
            dimension=3,
            spatial_dimension=3,
            desired_distances=np.asarray([0.0, 2.0]),
            desired_relative_altitudes=np.asarray([0.0, 0.5]),
            ekf_filters={(0, 1): pair_filter},
            ekf_ready_by_pair={(0, 1): True},
        ))
        second = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=1,
            dimension=3,
            spatial_dimension=3,
            desired_distances=np.asarray([2.0, 0.0]),
            desired_relative_altitudes=np.asarray([-0.5, 0.0]),
            ekf_filters={(0, 1): pair_filter},
            ekf_ready_by_pair={(0, 1): True},
        ))

        np.testing.assert_allclose(first, [0.0, 0.0, 0.125], atol=1e-12)
        np.testing.assert_allclose(second, -first, atol=1e-12)

    def test_satisfied_3d_target_returns_zero_acceleration(self) -> None:
        guidance_input = self._guidance_input(
            point_index=0,
            dimension=3,
            spatial_dimension=3,
            desired_distances=np.asarray([0.0, 2.0]),
            desired_relative_altitudes=np.asarray([0.0, 1.0]),
            ekf_filters={(0, 1): _filter_3d([np.sqrt(3.0), 0.0, 1.0])},
            ekf_ready_by_pair={(0, 1): True},
        )

        desired_acceleration = RelativePairController().step(guidance_input)

        np.testing.assert_allclose(desired_acceleration, np.zeros(3), atol=1e-12)
        self.assertFalse(guidance_input.ekf_ready_by_pair[(0, 1)])

    def test_zero_altitude_weight_leaves_range_term_only(self) -> None:
        relative_position = np.asarray([np.sqrt(3.0), 0.0, 1.0])
        acceleration = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=0,
            dimension=3,
            spatial_dimension=3,
            desired_distances=np.asarray([0.0, 1.0]),
            desired_relative_altitudes=np.asarray([0.0, -10.0]),
            relative_altitude_weight=0.0,
            ekf_filters={(0, 1): _filter_3d(relative_position)},
            ekf_ready_by_pair={(0, 1): True},
        ))

        np.testing.assert_allclose(acceleration, 0.25 * relative_position / 2.0, atol=1e-12)

    def test_2d_law_ignores_altitude_targets(self) -> None:
        acceleration = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=0,
            dimension=3,
            spatial_dimension=2,
            desired_distances=np.asarray([0.0, 1.0]),
            desired_relative_altitudes=np.asarray([0.0, 100.0]),
            relative_altitude_weight=5.0,
            ekf_filters={(0, 1): _ready_filter(np.asarray([2.0, 0.0]))},
            ekf_ready_by_pair={(0, 1): True},
        ))

        np.testing.assert_allclose(acceleration, [0.25, 0.0, 0.0], atol=1e-12)

    def test_sums_pair_terms(self) -> None:
        acceleration = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=0,
            dimension=3,
            desired_distances=np.asarray([0.0, 1.0, 1.0], dtype=float),
            ekf_filters={
                (0, 1): _ready_filter(np.asarray([2.0, 0.0])),
                (0, 2): _ready_filter(np.asarray([0.0, 3.0])),
            },
            ekf_ready_by_pair={(0, 1): True, (0, 2): True},
        ))

        np.testing.assert_allclose(acceleration, [0.25, 0.5, 0.0], atol=1e-12)

    def test_uses_target_point_desired_distances_row(self) -> None:
        acceleration = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=0,
            dimension=3,
            desired_distances=np.asarray([0.0, 123.0], dtype=float),
            ekf_filters={(0, 1): _ready_filter(np.asarray([2.0, 0.0]))},
            ekf_ready_by_pair={(0, 1): True},
        ))

        np.testing.assert_allclose(acceleration, [0.25 * (2.0 - 123.0), 0.0, 0.0], atol=1e-12)

    def test_higher_index_endpoint_receives_opposite_term(self) -> None:
        pair_01 = _ready_filter(np.asarray([2.0, 0.0]), np.asarray([0.2, -0.4]))
        readiness = {(0, 1): True}

        first = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=0,
            dimension=3,
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): pair_01},
            ekf_ready_by_pair={(0, 1): True},
        ))
        second = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=1,
            dimension=3,
            desired_distances=np.asarray([1.0, 0.0], dtype=float),
            ekf_filters={(0, 1): pair_01},
            ekf_ready_by_pair=readiness,
        ))

        np.testing.assert_allclose(first, [0.3, -0.1, 0.0], atol=1e-12)
        np.testing.assert_allclose(second, -first, atol=1e-12)
        self.assertEqual(readiness, {(0, 1): False})

    def test_velocity_term_uses_relative_velocity_not_own_velocity(self) -> None:
        pair_01 = _ready_filter(np.asarray([1.0, 0.0]), np.asarray([0.2, 0.4]))

        def acceleration(current_velocity, velocity_gain):
            return calculate_relative_pair_acceleration(self._guidance_input(
                point_index=0,
                dimension=3,
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                ekf_filters={(0, 1): pair_01},
                ekf_ready_by_pair={(0, 1): True},
                current_velocity=np.asarray(current_velocity, dtype=float),
                velocity_gain=velocity_gain,
            ))

        np.testing.assert_allclose(acceleration([0, 0, 0], 2.0), [0.1, 0.2, 0.0], atol=1e-12)
        np.testing.assert_allclose(acceleration([9, -9, 9], 2.0), [0.1, 0.2, 0.0], atol=1e-12)
        np.testing.assert_allclose(acceleration([0, 0, 0], 0.0), np.zeros(3), atol=1e-12)

    def test_forces_are_equal_and_opposite_across_the_swarm(self) -> None:
        rng = np.random.default_rng(3)
        n_points = 5
        positions = rng.normal(scale=4.0, size=(n_points, 3))
        velocities = rng.normal(size=(n_points, 3))
        desired = np.abs(rng.normal(size=(n_points, n_points))) + 2.0
        desired = 0.5 * (desired + desired.T)
        np.fill_diagonal(desired, 0.0)
        heights = rng.normal(size=n_points)
        states = {
            (a, b): (positions[b] - positions[a], velocities[b] - velocities[a])
            for a in range(n_points)
            for b in range(a + 1, n_points)
        }
        weights = {pair_key: float(rng.uniform(0.2, 1.0)) for pair_key in states}

        accelerations = np.asarray([
            calculate_relative_pair_acceleration(self._guidance_input(
                point_index=i,
                dimension=3,
                spatial_dimension=3,
                desired_distances=desired[i],
                desired_relative_altitudes=heights - heights[i],
                relative_altitude_weight=0.7,
                position_gain=1.3,
                velocity_gain=0.9,
                pair_weights=weights,
                ekf_filters={},
                ekf_ready_by_pair={},
                current_velocity=velocities[i],
                oracle_relative_states=states,
            ))
            for i in range(n_points)
        ])

        np.testing.assert_allclose(accelerations.sum(axis=0), np.zeros(3), atol=1e-12)

    def test_oracle_states_replace_ekf_estimates(self) -> None:
        acceleration = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=1,
            dimension=3,
            desired_distances=np.asarray([1.0, 0.0], dtype=float),
            ekf_filters={},
            ekf_ready_by_pair={},
            oracle_relative_states={
                (0, 1): (np.asarray([0.0, 3.0, 0.0]), np.asarray([0.0, 0.4, 0.0]))
            },
        ))

        np.testing.assert_allclose(acceleration, [0.0, -0.25 * (2.0 + 0.4), 0.0], atol=1e-12)

    def test_oracle_requires_state_for_every_active_pair(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "Missing oracle relative state"):
            calculate_relative_pair_acceleration(self._guidance_input(
                point_index=0,
                dimension=3,
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                ekf_filters={},
                ekf_ready_by_pair={},
                oracle_relative_states={},
            ))

    def test_rejects_negative_or_non_finite_gains(self) -> None:
        for kwargs in (
            {"position_gain": -1.0},
            {"velocity_gain": -0.1},
            {"velocity_gain": np.nan},
        ):
            with self.assertRaisesRegex(ValueError, "gain must be finite"):
                calculate_relative_pair_acceleration(self._guidance_input(
                    point_index=0,
                    dimension=3,
                    desired_distances=np.asarray([0.0, 1.0], dtype=float),
                    ekf_filters={(0, 1): _ready_filter(np.asarray([2.0, 0.0]))},
                    ekf_ready_by_pair={(0, 1): True},
                    **kwargs,
                ))

    def test_rejects_point_index_out_of_range(self) -> None:
        with self.assertRaisesRegex(ValueError, "point_index"):
            calculate_relative_pair_acceleration(
                self._guidance_input(
                    point_index=1,
                    dimension=3,
                    desired_distances=np.asarray([0.0], dtype=float),
                    ekf_filters={},
                    ekf_ready_by_pair={},
                )
            )

    def test_rejects_fewer_than_two_points(self) -> None:
        with self.assertRaisesRegex(ValueError, "at least two points"):
            calculate_relative_pair_acceleration(
                self._guidance_input(
                    point_index=0,
                    dimension=3,
                    desired_distances=np.asarray([0.0], dtype=float),
                    ekf_filters={},
                    ekf_ready_by_pair={},
                )
            )

    def test_rejects_dimension_below_xy_plane(self) -> None:
        with self.assertRaisesRegex(ValueError, "at least x/y coordinates"):
            calculate_relative_pair_acceleration(
                self._guidance_input(
                    point_index=0,
                    dimension=1,
                    desired_distances=np.asarray([0.0, 1.0], dtype=float),
                    ekf_filters={},
                    ekf_ready_by_pair={},
                )
            )

    def test_raises_when_required_filter_is_missing(self) -> None:
        with self.assertRaisesRegex(RuntimeError, "Missing EKF filter"):
            calculate_relative_pair_acceleration(
                self._guidance_input(
                    point_index=0,
                    dimension=3,
                    desired_distances=np.asarray([0.0, 1.0], dtype=float),
                    ekf_filters={},
                    ekf_ready_by_pair={(0, 1): False},
                )
            )

    def test_raises_when_filter_is_not_ready(self) -> None:
        pair_01 = RelativeRangeEKF(initial_relative_position_xy=np.asarray([2.0, 0.0], dtype=float))

        with self.assertRaisesRegex(RuntimeError, "not ready"):
            calculate_relative_pair_acceleration(
                self._guidance_input(
                    point_index=0,
                    dimension=3,
                    desired_distances=np.asarray([0.0, 1.0], dtype=float),
                    ekf_filters={(0, 1): pair_01},
                    ekf_ready_by_pair={(0, 1): False},
                )
            )

    def test_converged_pair_returns_zero_and_consumes_readiness(self) -> None:
        readiness = {(0, 1): True}

        acceleration = calculate_relative_pair_acceleration(
            self._guidance_input(
                point_index=0,
                dimension=3,
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                ekf_filters={(0, 1): _ready_filter(np.asarray([1.0, 0.0]))},
                ekf_ready_by_pair=readiness,
            )
        )

        np.testing.assert_allclose(acceleration, np.zeros(3), atol=1e-12)
        self.assertEqual(readiness, {(0, 1): False})

    def test_pair_weights_scale_contributions(self) -> None:
        acceleration = calculate_relative_pair_acceleration(self._guidance_input(
            point_index=0,
            dimension=3,
            desired_distances=np.asarray([0.0, 1.0, 1.0], dtype=float),
            ekf_filters={
                (0, 1): _ready_filter(np.asarray([2.0, 0.0])),
                (0, 2): _ready_filter(np.asarray([0.0, 2.0])),
            },
            ekf_ready_by_pair={(0, 1): True, (0, 2): True},
            pair_weights={(0, 1): 1.0, (0, 2): 0.25},
        ))

        np.testing.assert_allclose(acceleration, [0.25, 0.0625, 0.0], atol=1e-12)

    def test_pair_weights_must_be_finite_and_in_range(self) -> None:
        for invalid_weight in (0.0, -0.1, 1.1, np.nan):
            guidance_input = self._guidance_input(
                point_index=0,
                dimension=3,
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                ekf_filters={
                    (0, 1): _ready_filter(np.asarray([2.0, 0.0], dtype=float))
                },
                ekf_ready_by_pair={(0, 1): True},
                pair_weights={(0, 1): invalid_weight},
            )

            with self.assertRaisesRegex(ValueError, r"weight.*\(0, 1\]"):
                calculate_relative_pair_acceleration(guidance_input)

    def test_controller_step_returns_law_acceleration(self) -> None:
        guidance_input = self._guidance_input(
            point_index=0,
            dimension=3,
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): _ready_filter(np.asarray([2.0, 0.0]))},
            ekf_ready_by_pair={(0, 1): True},
            current_velocity=np.asarray([0.1, 0.0, 0.0], dtype=float),
            dt=0.5,
        )

        desired_acceleration = RelativePairController().step(guidance_input)

        np.testing.assert_allclose(desired_acceleration, [0.25, 0.0, 0.0], atol=1e-12)

    def test_disconnected_pairs_are_excluded(self) -> None:
        guidance_input = self._guidance_input(
            point_index=0,
            dimension=3,
            desired_distances=np.asarray([0.0, 1.0, 100.0], dtype=float),
            ekf_filters={(0, 1): _ready_filter(np.asarray([2.0, 0.0]))},
            ekf_ready_by_pair={(0, 1): True, (0, 2): False},
        )
        guidance_input.communication_enabled = np.asarray(
            [True, True, False],
            dtype=bool,
        )

        acceleration = calculate_relative_pair_acceleration(guidance_input)

        np.testing.assert_allclose(acceleration, [0.25, 0.0, 0.0], atol=1e-12)
        self.assertEqual(guidance_input.ekf_ready_by_pair[(0, 2)], False)

    def test_controller_failsafe_stops_without_active_pairs(self) -> None:
        guidance_input = self._guidance_input(
            point_index=0,
            dimension=3,
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={},
            ekf_ready_by_pair={(0, 1): False},
            current_velocity=np.asarray([2.0, -1.0, 0.5], dtype=float),
            dt=0.5,
        )
        guidance_input.communication_enabled = np.asarray(
            [True, False],
            dtype=bool,
        )

        desired_acceleration = RelativePairController().step(guidance_input)

        np.testing.assert_allclose(
            desired_acceleration,
            np.asarray([-4.0, 2.0, -1.0], dtype=float),
        )

    def test_consuming_guidance_resets_both_measurement_readiness_maps(self) -> None:
        guidance_input = self._guidance_input(
            point_index=0,
            dimension=3,
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): _ready_filter(np.asarray([2.0, 0.0]))},
            ekf_ready_by_pair={(0, 1): True},
        )
        guidance_input.ekf_acceleration_ready_by_pair = {(0, 1): True}
        guidance_input.ekf_range_ready_by_pair = {(0, 1): True}

        calculate_relative_pair_acceleration(guidance_input)

        self.assertFalse(guidance_input.ekf_ready_by_pair[(0, 1)])
        self.assertFalse(guidance_input.ekf_acceleration_ready_by_pair[(0, 1)])
        self.assertFalse(guidance_input.ekf_range_ready_by_pair[(0, 1)])


if __name__ == "__main__":
    unittest.main()
