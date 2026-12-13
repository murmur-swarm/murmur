# Murmur: distributed UWB-based relative localization for GNSS-denied drone swarms

Code accompanying the paper *Murmur: Distributed UWB-Based Relative Localization for
GNSS-Denied Drone Swarms*. A swarm holds its formation shape from inter-drone
ultra-wideband (UWB) ranges and inertial sensing alone: a collision-free protocol ranges
every drone pair and delivers every range, with its instant, to all drones each cycle;
every drone runs an identical copy of one estimator for the whole swarm; and a small known
motion of each drone (the "murmur") keeps the formation's rotation observable.

## Repository layout

| Path | Contents |
|---|---|
| `simulator/` | Python network and flight simulator: ranging protocol model (`core/uwb_protocol.py`), replicated swarm EKF (`estimation/`), formation guidance and collision avoidance (`control/`), experiment campaigns (`experiments/`) and their results (`experiments/results/`) |
| `firmware/murmur_uwb/` | Murmur's ranging protocol in C (schedule, radio-anchored timing, DS-TWR, reports) |
| `firmware/murmur_swarm/` | Swarm EKF, cycle estimator, excitation and guidance in C (bit-compatible with the Python reference in double precision) |
| `firmware/murmur_app/` | Crazyflie application: report, estimator, guidance, take-off/landing, flight without a position source |
| `firmware/crazyflie/` | Out-of-tree build for the Crazyflie 2.1 with a Loco deck |
| `firmware/sitl/`, `sim/crazysim/` | Firmware-in-the-loop: virtual DW1000, UWB radio medium, lockstep runs in CrazySim, validation and closed-loop scripts with results |
| `third_party/crazysim/` | Patches to CrazySim, its Crazyflie firmware and simulation (lockstep, device channel, GNSS-denied sensing) |
| `BPHero_UWB_BP400_Location/` | Firmware of the earlier STM32 + DW1000 test platform; its DW1000 driver and schedule code are used by the firmware builds |
| `logger/`, `scripts/`, `uart_protocol/` | PC tooling of the test platform, build helpers |
| `baselines/srv-baseline/` | SRv2 and IEEE 802.15.4z baselines: SRv2's firmware in a host UWB medium and in CrazySim, protocol-level and closed-loop comparisons (GPL-3.0) |
| `tests/`, `simulator/tests/` | Test suites (run in CI) |

The SRv2 and IEEE 802.15.4z baselines of the paper are in `baselines/srv-baseline/`
(GPL-3.0, because they build SRv2's firmware code; see the README there).

Interactive 3-D replays of fourteen representative runs (supplement, Section S8):
https://murmur-swarm.github.io/murmur/simulations/ (files in `docs/simulations/`).

## Python simulator

Python 3.10 or newer:

```bash
pip install -r requirements.txt -r simulator/requirements.txt
python scripts/build_relative_range_ekf.py      # optional native library
python -m pytest simulator/tests -q --ignore=simulator/tests/test_web_ui_playwright.py
```

One configuration over several seeds, with the paper's Crazyflie preset (one JSON row per run):

```bash
python -m simulator.experiments.vehicle_sweep --tag demo --structure ring:6 --scenario swap \
    --seeds 1-5 --duration 140 --spacing 3 --preset paper --out demo.jsonl
python -m simulator.experiments.summarize_sweep demo.jsonl
```

`--scenario` is `hold`, `shrink` or `swap`; `--spacing 1.2` is the flight spacing;
`key=value` arguments override campaign settings (e.g. `dither_amplitude_m=0.1`).
Further campaigns: `campaign.py` (`--experiment`), `random_start.py` (random start,
heading errors, drop-out), `run_small_swarms.py` and `run_small_swarms_fixes.py` (three to
five drones). The simulator's own documentation is in `simulator/README.md`.

## Firmware in the loop (CrazySim)

Expected layout: `<dir>/CrazySim` and `<dir>/murmur` side by side. Apply the patches in
`third_party/crazysim/` as described there, then (Ubuntu or WSL):

```bash
bash sim/crazysim/build_cf2_swarm.sh
python3 sim/crazysim/run_swarm.py --n 6 --spacing 3 --scenario swap --seconds 100 --seed 1
```

`sim/crazysim/README.md` lists the validation scripts (protocol, radio, golden replay) and
their stored results.

## License

Apache License 2.0 (`LICENSE`), except `baselines/srv-baseline/` (GPL-3.0, its own `LICENSE`)
and third-party code under its own license (ST and ARM drivers, the DW1000 driver, CrazySim patches).
