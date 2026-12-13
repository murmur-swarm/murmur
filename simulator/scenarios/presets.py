from __future__ import annotations

from simulator.core.structures import StructureType
from .models import (
    ConstantVelocity,
    ExceptFor,
    InitialStateSpec,
    IterationAt,
    LinearAcceleration,
    PointPlan,
    RadialAcceleration,
    Scenario,
    SetMode,
    TransitionRule,
    UpdateManualMotion,
)


def algorithm_only_scenario(half_range: float = 12.0) -> Scenario:
    return Scenario(
        name="algorithm_only",
        structure=StructureType.Predefined("hexagram"),
        initialization=InitialStateSpec(mode="random_uniform", half_range=half_range),
        defaults=PointPlan(initial_mode="algorithm"),
    )


def algorithm_only_flat_scenario(half_range: float = 12.0) -> Scenario:
    return Scenario(
        name="algorithm_only_flat",
        structure=StructureType.Predefined("hexagram"),
        initialization=InitialStateSpec(mode="random_uniform_flat", half_range=half_range),
        defaults=PointPlan(initial_mode="algorithm"),
    )


def mixed_control_scenario() -> Scenario:
    return Scenario(
        name="mixed_control_demo",
        structure=StructureType.Predefined("square"),
        initialization=InitialStateSpec(
            mode="explicit",
            points=[
                [0.0, 0.0, 0.0],
                [8.0, -2.0, 1.0],
                [2.0, 5.0, 0.0],
                [-3.0, 4.0, 2.0],
            ],
        ),
        defaults=PointPlan(initial_mode="algorithm"),
        point_overrides=[
            PointPlan(
                point_index=0,
                initial_mode="frozen",
            ),
            PointPlan(
                point_index=[1, 2],
                initial_mode="manual",
                transitions=[
                    TransitionRule(
                        when=IterationAt(300),
                        then=UpdateManualMotion(
                            manual_motion=ConstantVelocity([0.05, 0.0, 0.0])
                        ),
                    ),
                    TransitionRule(
                        when=IterationAt(500),
                        then=SetMode(mode="algorithm"),
                    ),
                ],
            ),
            PointPlan(
                point_index=3,
                initial_mode="algorithm",
                transitions=[
                    TransitionRule(
                        when=IterationAt(300),
                        then=SetMode(
                            mode="manual",
                            manual_motion=ConstantVelocity([0.0, -0.04, 0.0]),
                            duration=300,
                            release="back_to_algorithm",
                        ),
                    )
                ],
            ),
        ],
    )


def defaults_with_overrides_scenario() -> Scenario:
    return Scenario(
        name="defaults_with_overrides",
        structure=StructureType.Predefined("square"),
        initialization=InitialStateSpec(mode="random_uniform", half_range=8.0),
        defaults=PointPlan(initial_mode="manual", manual_motion=ConstantVelocity([0.0, 0.02, 0.0])),
        point_overrides=[
            PointPlan(point_index=0, initial_mode="algorithm"),
            PointPlan(point_index=1, initial_mode="frozen"),
        ],
    )


def multiple_point_assignment_scenario() -> Scenario:
    return Scenario(
        name="multiple_point_assignment",
        structure=StructureType.Predefined("square"),
        initialization=InitialStateSpec(mode="random_uniform", half_range=6.0),
        defaults=PointPlan(initial_mode="algorithm"),
        point_overrides=[
            PointPlan(
                point_index=[0, 1, 2],
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.0, 0.03, 0.0]),
            )
        ],
    )


def custom_scenario1() -> Scenario:
    return Scenario(
        name="custom_scenario1",
        structure=StructureType.RegularPolygon(10),
        initialization=InitialStateSpec(mode="random_uniform_flat"),
        point_overrides=[
            PointPlan(
                point_index=ExceptFor([9]),
                initial_mode="manual",
                manual_motion=LinearAcceleration(a=[0.0, 0.3, 0.0]),
                transitions=[
                    TransitionRule(
                        when=IterationAt(500),
                        then=SetMode(
                            mode="algorithm",
                        ),
                    )
                ],
            ),
            PointPlan(
                point_index=[9],
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.0, 0.3, 0.0]),
                transitions=[
                    TransitionRule(
                        when=IterationAt(500),
                        then=SetMode(
                            mode="manual",
                            manual_motion=RadialAcceleration(
                                acceleration=1.0,
                                center=[0.0, 0.0, 0.0],
                                axis=[0.0, 0.0, 1.0],
                            ),
                        ),
                    ),
                    TransitionRule(
                        when=IterationAt(8000),
                        then=SetMode(
                            mode="algorithm",
                        ),
                    ),
                ],
            ),
        ],
    )


def custom_scenario2() -> Scenario:
    return Scenario(
        name="custom_scenario2",
        structure=StructureType.Predefined("hexagram"),
        initialization=InitialStateSpec(mode="random_uniform_flat"),
        point_overrides=[
            PointPlan(
                point_index=ExceptFor([9]),
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.0, 0.3, 0.0]),
                transitions=[
                    TransitionRule(
                        when=IterationAt(100),
                        then=SetMode(
                            mode="algorithm",
                        ),
                    )
                ],
            ),
            PointPlan(
                point_index=[9],
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.0, 0.3, 0.0]),
                transitions=[
                    TransitionRule(
                        when=IterationAt(100),
                        then=SetMode(
                            mode="manual",
                            manual_motion=ConstantVelocity([1.0, 0.0, 0.0]),
                        ),
                    ),
                    TransitionRule(
                        when=IterationAt(8000),
                        then=SetMode(
                            mode="algorithm",
                        ),
                    ),
                ],
            ),
        ],
    )
