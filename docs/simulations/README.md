# Visual simulations

Self-explaining, interactive 3-D replays of Murmur runs from both simulators.
Open them online at https://murmur-swarm.github.io/murmur/simulations/, or open
[`index.html`](index.html) in a browser after downloading the folder (GitHub shows HTML as source). Each page is a single self-contained file that works offline: drag
to rotate, wheel to zoom, space to play. A caption box narrates what happens at each stage.

| ID | Simulator | Scenario |
|---|---|---|
| C1 | CrazySim + Crazyflie firmware | Take-off and hold, 6 drones, 3-m ring |
| C2 | CrazySim + Crazyflie firmware | Swap of two neighbours, 10 drones |
| C3 | CrazySim + Crazyflie firmware | Shrink 3 m → 1.5 m, 12 drones (simulator build only) |
| C4 | CrazySim + Crazyflie firmware | 3-D two-layer formation, 6 drones, shrink |
| L1 | Python, follow the leader | GNSS leader at 1 m/s, 6 drones follow with UWB + IMU only |
| L2 | Python, follow the leader | GNSS leader at 0.5 m/s, 10 drones |
| L3 | Python, control | No leader: the shape holds, the formation drifts |
| P1 | Python (paper preset) | Converge and hold, 6 drones, with drone 1's estimate |
| P2 | Python | Swap across a 10-drone ring |
| P3 | Python | Shrink a 12-drone ring to half size |
| P4 | Python | 3-D two-layer formation, 8 drones, shrink |
| P5 | Python | 10 % UWB frame loss |
| P6 | Python | Member drop-out: one drone's radio goes silent |
| P7 | Python | Tight swap through a 1.2-m ring, drone bodies to scale |

`summary.json` lists each page's seed, size, duration, final formation error (median over
the last 20 % of the run), closest approach and body contacts. The runs are single seeds
chosen to show each behaviour; the statistics over many seeds are in the paper.

## What the pages show

- **True positions** of the drones, with trails, drop lines to the ground and shadows.
- **Target places** (dashed circles), fitted to the swarm by translation and rotation, because
  only the shape is controlled.
- **Drone 1's estimate** (× marks, optional): where drone 1's swarm-filter copy places every drone.
- **UWB links** (optional): ranges that reached drone 1's filter in the current frame.
- **Safety rings** of radius d_s/2 (overlap = pair inside the safety distance) and the closest pair.
- A panel with formation error, closest pair, pairs inside the safety distance, contacts, near
  misses, ranging success ratio and filter-copy divergence, plus a log-scale error timeline.

## Regenerating

```bash
# Python scenarios only (about 15 min on 2 cores)
python scripts/make_visual_simulations.py --python-only --jobs 2

# Drone-simulator scenarios: needs the CrazySim build (srv-baseline/setup_crazysim.sh or
# sim/crazysim/build_cf2_swarm.sh); about 30 min on 2 cores
CF2_SWARM_BIN=<CrazySim>/crazyflie-firmware/sitl_make/build_swarm/cf2 \
  python scripts/make_visual_simulations.py --crazysim-only

# One scenario
python scripts/make_visual_simulations.py P4
```

The pages come from `simulator/experiments/replay_export.py --lang en` (Python) and
`simulator/experiments/replay_leader.py` (follow the leader) and
`sim/crazysim/replay_crazysim.py` (CrazySim), all with the template
`simulator/experiments/templates/replay_template_en.html`. The scenario list and the narration
are in `scripts/make_visual_simulations.py`.
