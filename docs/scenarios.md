# Scenario System

The `simulator.scenarios` package adds a declarative layer for defining how a simulation run starts and how each point behaves over time.

It keeps scenario definition separate from the simulation engine:
- Definition: dataclasses such as `Scenario`, `PointPlan`, and `TransitionRule`
- Validation and normalization: `validate_scenario(...)` and `normalize_scenario(...)` in `simulator.scenarios.compiler`
- Runtime assembly: `compile_scenario(...)` and `prepare_simulation_inputs_for_scenario(...)`

## Core Concepts

### `Scenario`
Top-level object for one run.

Every `Scenario` must include:
- `name`
- `structure`
- `initialization`
- optional `defaults`
- optional `point_overrides`

`structure` is a `StructureType`, for example `StructureType.Predefined("hexagram")`.

### `InitialStateSpec`
How initial points are created.

Supported modes:
- `mode="random_uniform"`: random 3D initialization inside `[-half_range, half_range]`
- `mode="random_uniform_flat"`: random XY initialization with `z = 0`
- `mode="explicit"`: explicit `(n_points, 3)` positions
- `mode="desired"`: start exactly from the structure's desired points

Notes:
- `half_range` is optional for random modes and falls back to `cfg.runtime.uniform_half_range`
- `points` is required only for `explicit`

### `PointPlan`
Per-point control plan.

Supported initial modes:
- `initial_mode="algorithm"`
- `initial_mode="manual"`
- `initial_mode="frozen"`

Manual plans can be defined with either:
- `manual_motion=...`
- `manual_velocity=[vx, vy, vz]`

`manual_velocity` is shorthand for `manual_motion=ConstantVelocity([...])`.

`frozen` is normalized internally to manual mode with zero velocity.

Use `defaults=PointPlan(...)` for the baseline behavior of all points, and `point_overrides=[...]` for exceptions.

### Point selection
`point_index` supports:
- a single index: `point_index=3`
- many indices: `point_index=[1, 2, 5]`
- inverse selection: `point_index=ExceptFor([0, 4])`

### Manual motion models
The current manual motion models are:
- `ConstantVelocity([vx, vy, vz])`
- `LinearAcceleration(a=[ax, ay, az])`
- `RadialAcceleration(acceleration=..., center=..., axis=..., speed_magnitude=...)`

A plain 3-vector is also accepted and is normalized as constant velocity.

### `TransitionRule`
Condition-action transition.

Currently supported condition:
- `when=IterationAt(k)`

Currently supported actions:
- `then=SetMode(...)`
- `then=UpdateManualMotion(...)`
- `then=SetCommunication(enabled=...)`

Action semantics:
- `SetMode(...)` changes the point control mode
- `UpdateManualMotion(...)` keeps the current mode unchanged and only updates manual motion
- `SetCommunication(enabled=False)` simulates a node communication failure
- `SetCommunication(enabled=True)` restores communication without changing control mode

### `SetMode`
`SetMode` supports:
- `mode="algorithm"`
- `mode="manual"`
- `mode="frozen"`

For temporary manual bursts it also supports:
- `duration=<iterations>`
- `release="stay"` or `release="back_to_algorithm"`

If `mode="manual"`, you must provide `manual_motion` or `manual_velocity`.

### `UpdateManualMotion`
`UpdateManualMotion(manual_motion=...)` updates the active manual motion model without changing control mode.

It is valid only when the point is already in manual mode at trigger time.

### `SetCommunication`

`SetCommunication` controls whether one or more points can exchange sensor
data. All points start with communication enabled. Its optional `point_index`
uses the same selectors as `PointPlan`: one index, a list, or `ExceptFor(...)`.

This means a communication-only failure can be defined directly in the default
plan without creating a point override:

```python
defaults=PointPlan(
    initial_mode="algorithm",
    transitions=[
        TransitionRule(
            when=IterationAt(100),
            then=SetCommunication(enabled=False, point_index=3),
        ),
        TransitionRule(
            when=IterationAt(250),
            then=SetCommunication(enabled=True, point_index=3),
        ),
    ],
)
```

If `point_index` is omitted, the action applies to the points selected by the
containing `PointPlan`. This preserves the original point-override workflow.

While communication is disabled:

- no range, acceleration, or barometer measurements are emitted by the point
- other points cannot range to it or receive its acceleration
- pairwise EKFs involving the point receive neither predict nor update events
- algorithm-controlled points exclude unavailable pairs and keep controlling
  the remaining connected sub-formation
- an algorithm-controlled point with no connected peers requests zero velocity
  and slows down through the normal dynamics limits
- manual points continue their configured manual motion
- the point, label, and trail are hidden in the web and matplotlib point views

After recovery, a pair is not used for guidance until both a fresh range sample
and fresh acceleration data have arrived. Readiness is tracked independently
for the two endpoints, so each endpoint can consume the same pair update once.

A temporary multi-point failure can also use a list selector:

```python
from simulator.scenarios import SetCommunication

transitions=[
    TransitionRule(
        when=IterationAt(100),
        then=SetCommunication(enabled=False, point_index=[1, 3]),
    ),
    TransitionRule(
        when=IterationAt(250),
        then=SetCommunication(enabled=True, point_index=[1, 3]),
    ),
]
```

The canonical JSON action is:

```json
{
  "type": "set_communication",
  "enabled": false,
  "point_selector": {"type": "single", "index": 3}
}
```

### When to use `point_overrides`

Use a point override when selected points need a different initial control plan
or manual motion—for example, one frozen anchor, several manually driven
points, or control-mode transitions that apply only to a subset. A point
override is no longer necessary just to choose which node loses communication;
`SetCommunication.point_index` can select that node directly.

## Examples

### 1) Algorithm-only scenario

```python
from simulator.core.structures import StructureType
from simulator.scenarios import InitialStateSpec, PointPlan, Scenario

scenario = Scenario(
    name="algorithm_only",
    structure=StructureType.Predefined("hexagram"),
    initialization=InitialStateSpec(mode="random_uniform", half_range=10.0),
    defaults=PointPlan(initial_mode="algorithm"),
)
```

### 2) Mixed control scenario

```python
from simulator.core.structures import StructureType
from simulator.scenarios import (
    ConstantVelocity,
    InitialStateSpec,
    IterationAt,
    PointPlan,
    Scenario,
    SetMode,
    TransitionRule,
    UpdateManualMotion,
)

scenario = Scenario(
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
        PointPlan(point_index=0, initial_mode="frozen"),
        PointPlan(
            point_index=[1, 2],
            initial_mode="manual",
            manual_motion=ConstantVelocity([0.0, 0.05, 0.0]),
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
                ),
            ],
        ),
    ],
)
```

### 3) Defaults plus overrides

```python
from simulator.core.structures import StructureType
from simulator.scenarios import ConstantVelocity, InitialStateSpec, PointPlan, Scenario

scenario = Scenario(
    name="defaults_with_overrides",
    structure=StructureType.Predefined("square"),
    initialization=InitialStateSpec(mode="random_uniform", half_range=8.0),
    defaults=PointPlan(
        initial_mode="manual",
        manual_motion=ConstantVelocity([0.0, 0.02, 0.0]),
    ),
    point_overrides=[
        PointPlan(point_index=0, initial_mode="algorithm"),
        PointPlan(point_index=1, initial_mode="frozen"),
    ],
)
```

### 4) Multiple-point assignment

```python
from simulator.core.structures import StructureType
from simulator.scenarios import ConstantVelocity, InitialStateSpec, PointPlan, Scenario

scenario = Scenario(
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
```

### 5) `ExceptFor(...)` selector

```python
from simulator.core.structures import StructureType
from simulator.scenarios import ConstantVelocity, ExceptFor, InitialStateSpec, PointPlan, Scenario

scenario = Scenario(
    name="except_for_demo",
    structure=StructureType.RegularPolygon(10),
    initialization=InitialStateSpec(mode="random_uniform_flat"),
    point_overrides=[
        PointPlan(
            point_index=ExceptFor([9]),
            initial_mode="manual",
            manual_motion=ConstantVelocity([0.0, 0.3, 0.0]),
        ),
    ],
)
```

## Running a Scenario

```python
from simulator.config import ControlAlgorithm, EkfInitializationMode, SimulationConfig
from simulator.core.runner import SimulationRunConfiguration
from simulator.core.simulation_runner import SimulationRunner
from simulator.scenarios import prepare_simulation_inputs_for_scenario

cfg = SimulationConfig(seed=42)
cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
cfg.visualization.plot = False

simulation_inputs = prepare_simulation_inputs_for_scenario(
    run_config=SimulationRunConfiguration(
        cfg=cfg,
        scenario=scenario,
    ),
)

history = SimulationRunner(simulation_inputs).run()
```

The default runnable entry point in the repo builds this same style of scenario-driven configuration in `simulator/main.py`.

## Built-in Presets

`simulator.scenarios` currently exports these preset builders:
- `algorithm_only_scenario(...)`
- `algorithm_only_flat_scenario(...)`
- `mixed_control_scenario()`
- `defaults_with_overrides_scenario()`
- `multiple_point_assignment_scenario()`
- `custom_scenario1()`
- `custom_scenario2()`

## Web Scenario Editor

The simulator dashboard includes a `Scenario Editor` tab. It can start from an
empty scenario or clone any built-in or saved scenario, then save the result
under a new globally unique name.

The editor supports the complete declarative model described above, including
parameterized structures, explicit initial points, point selectors, all manual
motion models, communication failure/recovery actions, and any number of
iteration-based transitions.

Saved scenarios use canonical JSON and become available in the run preset
selector immediately:

- `simulator/scenarios/local/` stores workstation-only scenarios and is ignored
  by Git.
- `simulator/scenarios/saved/` stores project scenarios that may be committed.

Built-in scenarios are always protected. Local and project scenarios can be
overwritten after explicit confirmation in the editor, and may be moved between
the two storage scopes during that overwrite. User-created scenarios may also
be permanently deleted from the editor after confirmation; built-ins cannot be
deleted.

## Common Validation Errors

- Invalid structure:
  - `scenario.structure must be a StructureType`
- Invalid initialization mode:
  - `scenario.initialization.mode must be one of {'random_uniform', 'random_uniform_flat', 'explicit', 'desired'}`
- Explicit initialization shape mismatch:
  - `scenario.initialization.points must have shape (n_points, 3)`
  - `Scenario '<name>' explicit initialization has shape ..., expected ...`
- Invalid point selection:
  - `scenario.point_overrides[i].point_index is required`
  - `scenario.point_overrides[i].point_index contains out-of-range index ...`
  - `scenario.point_overrides[i].point_index contains duplicates`
- Mode and motion mismatch:
  - `...initial_mode must be one of {'algorithm', 'manual', 'frozen'}`
  - `...manual_motion is required when initial_mode='manual'`
  - `...manual_motion must be omitted when initial_mode='algorithm'`
  - `...manual_motion must be omitted when initial_mode='frozen'`
  - `...cannot define both manual_motion and manual_velocity`
- Invalid transition action:
  - `...then must be a SetMode, UpdateManualMotion, or SetCommunication`
  - `...then.enabled must be a boolean`
  - `...then.duration is supported only for manual/frozen actions`
  - `...then.release requires duration to be set`
  - `...then.release must be one of {'stay', 'back_to_algorithm'}`
  - `...manual_motion.velocity must have shape (3,)`

## Runtime Errors

- `UpdateManualMotion` triggered while the point is not in manual mode raises:
  - `UpdateManualMotion requires manual mode at trigger-time (...)`
