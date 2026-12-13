# CrazySim helpers (Phase A: lockstep, Phase B: UWB radio, Phase C: protocol)

Murmur's simulation runs the real Crazyflie firmware in CrazySim (MuJoCo
backend) with the simulator driving the firmware clock ("lockstep"), so runs
are repeatable and independent of PC load. Design and wire format:
`CrazySim/crazyflie-firmware/sitl_make/LOCKSTEP.md`, branch `murmur/lockstep`
of CrazySim, its firmware and its `tools/crazyflie-simulation`.

Expected layout: `<swarm>/CrazySim` and `<swarm>/murmur` side by side
(on the lab PC: `D:\swarm`, i.e. `/mnt/d/swarm` in WSL).

| Script | Purpose |
|---|---|
| `run_headless.sh N T [args]` | N firmware instances + CrazySim without viewer |
| `determinism_check.sh [N] [seed]` | replay a recorded flight twice, require identical trajectories |
| `smoke_flight.py [uri]` | cflib takeoff/hover/land, prints estimated height |
| `fixtures/takeoff_hover_land_1cf.jsonl` | recorded cflib commands (sim time, packet) |
| `build_cf2_uwb.sh` | build the firmware with the virtual DW1000 and SITL apps (Phase B) |
| `uwb_medium.py` | UWB radio medium plugin for CrazySim (Phase B), see `UWB_MEDIUM.md` |
| `validate_uwb.py` | Phase B validation scenarios (DS-TWR test app vs theory and uwb_link) |
| `results/phase_b_validation.jsonl` | validation results of Oct 24, 2026 (17/17 pass) |
| `validate_protocol.py` | Phase C validation: the Murmur protocol (`firmware/murmur_uwb`) vs the paper and the Python model |
| `results/phase_c_validation.jsonl` | validation results of Oct 25, 2026 |
| `build_cf2_swarm.sh` | Phase D build: everything above + `firmware/murmur_swarm` + `firmware/murmur_app`, Kalman with barometer |
| `run_swarm.py` | Phase D: closed-loop GNSS-denied formation flight (scenarios hold/shrink/swap, frame loss), scored like the Python campaign |
| `results/phase_d_golden.jsonl` | C library vs Python reference (golden and closed-loop lockstep replay) |
| `results/phase_d_sitl.jsonl` | Phase D CrazySim closed-loop runs of Oct 25, 2026 |

Recording a new command file: run CrazySim with `--lockstep --record-cflib
FILE` (real time, no `--fast`) while a cflib script flies; replay with
`--lockstep --fast --replay FILE`.

## Phase C scenarios (`validate_protocol.py SCEN... | all`)

| Scenario | Checks |
|---|---|
| `ideal4`, `ideal6` | anchored timing (Table I): every pair every cycle, schedule = Algorithm 1, mm-level range error, beacon period, frame times vs Eq. (4), Lemma 1 gap, eta vs truth |
| `firmware6` | same with the firmware timing preset (T_cyc 132 ms) |
| `loss6`, `noholdover6` | B 20%, P/Q/G/D 5% loss: rho, delta within the Python model 95% band; partial/abandoned blocks vs the firmware-semantics expectation |
| `realistic6` | uwb_link noise/bias: per-pair std and bias |
| `determinism` | same seed, identical logs and radio trace |
| `motion4` | 4 drones flying (relative speed up to 2.3 m/s): the range refers to the RESPONSE instant (Prop. 2) |

Run: `CF2_UWB_BIN=<build>/cf2 python3 validate_protocol.py all --out DIR`.

## Phase D: closed-loop formation flight (`run_swarm.py`)

Every drone runs the ranging core plus the swarm app (`firmware/murmur_app`):
own cycle-synchronous swarm EKF copy fed by the REPORTs (with the R2
acceleration/baro extension), formation guidance, roll/pitch setpoints.
CrazySim runs with `--no-pose --baro-offset 100 --sensor-noise` (IMU + baro
only). Example:

    CF2_SWARM_BIN=<build>/cf2 python3 run_swarm.py --n 6 --spacing 3 --seconds 45 \
        --medium realistic [--scenario shrink --param 0.5 --switch 25] [--loss 0.05]
    # 3-D: the simulator's layers:N (two staggered rings, smallest pair = spacing),
    # MURMUR_D=3, lowest layer at --z; start after the slewed take-off
    ... run_swarm.py --structure layers --n 6 --spacing 3 --start 10 --seconds 55

Score: formation RMS of the pair-distance errors from the true trajectories
minus the known dither offsets, final = median of the last 20 % of the guided
phase, converged <= 5 cm (3-D for layers: distances plus relative heights,
as `simulator/experiments/campaign.py`; rows before
Oct 25 13:00 were re-scored, `scoring: v2`). Dither amplitude 5 cm by default
(`--dither`), see `firmware/murmur_app/README.md`. Diagnostics: `--env MURMUR_LOG_R2=1`
(own R2 windows), `--env MURMUR_DUMP=1` (every estimator input, for an offline
replay through the Python reference). CrazySim changes (fork, branch
`murmur/devices`): `--no-pose`, `--baro-offset`; firmware SITL enqueues the
barometer when built with `KALMAN_USE_BARO_UPDATE`.
