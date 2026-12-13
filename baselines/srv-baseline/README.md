# SRv1 / SRv2 swarm-ranging baseline (host simulation)

Baselines of the Murmur paper: SRv2 random-access swarm ranging and IEEE 802.15.4z scheduled
ranging, at protocol level and in closed loop. This folder (`baselines/srv-baseline` of the Murmur
repository) is licensed under GPL-3.0 (`LICENSE` here), because it builds SRv2's firmware code;
the rest of the repository is Apache-2.0. Run its scripts from this folder.

Runs the SEU-NetSI swarm-ranging firmware code **unmodified** inside a discrete-event
UWB medium, one shared-library instance per simulated drone.

* `upstream/srv2/` – `swarm_ranging.c/.h` from github.com/SEU-NetSI/crazyflie-firmware,
  branch `SR-optimal3` (14b17fb, 2025-01-06, Hou Yunxi): SRv2 with compensatory ranging
  (Hou, Shan et al., INFOCOM 2026).
* `upstream/srv1/` – same files from `master` (SRv1 / ToN 2022 state machine).
* `shim/` – host stand-ins for FreeRTOS, adhocdeck, DW3000 timestamp reads and logging;
  `host_driver.c` includes the upstream `.c` and exposes build-TX / TX-done / RX calls.
* `build.sh <srv1|srv2> <period_ms> [ext|ext1024]` – the only source changes are made at build
  time and are configuration only: `RANGING_PERIOD` made overridable; `ext` enables the
  256-byte extended-PHR frames (SRv2 ships with them); `ext1024` uses the header's
  commented-out 1024-byte limit so all 24 neighbours fit in one message at N = 25.
* `srbaseline/medium.py` – DW3000 ch5 / PRF64 / PLEN128 / 6.8 Mbps airtime, overlap
  collisions, half duplex, capture probability, per-drone clock offset, ranging noise.
* `experiments/fig13_dense.py` – reproduction of the paper's Fig. 13 (static, 4 x 4 m,
  periods uniform 40–80 ms).

Run everything on all cores (Linux/WSL, needs gcc, python3, numpy):

    ./run_fig13.sh 5 0.7

Licence: the upstream firmware is GPL-3.0, so this baseline is distributed under GPL-3.0
(see LICENSE); keep it separate from the Apache-2.0 Murmur repository.

## Murmur vs SRv2 in the same medium

* `srbaseline/murmur_tdma.py` – Murmur's interleaved DS-TWR (balanced schedule = Algorithm 1,
  "radio" timing preset; cycle times identical to murmur/simulator/core/uwb_protocol.py) through
  the same airtime / collision / capture / clock / noise model.
* `experiments/compare_protocols.py` – static or moving (1 m/s) swarm, N = 5..25; metrics:
  own-pair update rate, share of all pairs known at a drone, age of information, error at the
  label instant and at use time, airtime, frame loss. `./run_compare.sh 10 30` runs it on all cores.

## Closed loop (Phase 2)

* `srbaseline/closed_loop.py` – `SRv2Protocol`: SRv2 in the shared medium behind the interface of
  Murmur's protocol model, so Murmur's estimator and controller run on SRv2 ranges
  (variants `local` = own distances only, `shared` = distances piggybacked, bytes counted).
* `experiments/closed_loop_compare.py`, `./run_closed_loop.sh 10 60` – uses the Murmur
  repository this folder is in (`../..`) or `MURMUR_PATH`.

## CrazySim (firmware-in-the-loop)

`./setup_crazysim.sh <swarm dir>` rebuilds Murmur's CrazySim (MuJoCo backend) from upstream
plus the patches in `murmur/third_party/crazysim` and builds the Phase D firmware.
Use a Linux-side folder (e.g. `~/swarm`, with `murmur` cloned there): building on /mnt/c is slow.

## SRv2 inside CrazySim (Stage 1, firmware-in-the-loop)

SRv2 (`upstream/srv2/swarm_ranging.c`, unmodified) runs inside the real Crazyflie firmware in CrazySim,
as the only protocol on Murmur's virtual DW1000 and `uwb_medium.py`. Drones fly their formation point
from their true pose (CrazySim's external pose, as Lighthouse in the SRv2 flights); ranges are logged and
scored against the ground truth (`traj.csv`). Stage 2 (SRv2 ranges into an estimator) is not done.

* `crazysim/src/srv2_radio_dw.c` – DW1000 ch5 / PRF64 / PLEN128 / 6.8 Mb/s, extended PHR (256-byte frames),
  immediate TX, receiver re-armed after every event. Needs Murmur with extended-PHR support in vdw1000.
* `crazysim/src/srv2_adhoc.c` – the adhocdeck API SRv2 uses (one UWB task, TX queue, listeners).
* `crazysim/src/srv2_ranging_wrap.c` – `#include`s swarm_ranging.c; its one `vTaskDelay(RANGING_PERIOD)`
  becomes the drone's own period (run script: uniform 40–80 ms) + 0–1 ms jitter; 1-ms log task.
  `RANGING_PERIOD` stays 40 ms for the protocol's internal windows (as in the host calibration).
  SEU-NetSI's config.h is not in the CrazySim tree: ranging task priority 3 (assumption, as LPS deck).
* `crazysim/src/srv2_app.c` – `sitlExtInit` for `MURMUR_SITL_APP=srv2`, flight task (position setpoints,
  2-s take-off ramp, optional radial oscillation), and a `lighthouse` log group (x/y/z from stateEstimate)
  because SRv2 reads it and the SITL build has no lighthouse modules.
* `crazysim/build_cf2_srv2.sh`, `crazysim/run_srv2.py` (one run + analysis), `crazysim/run_stage1.sh` (campaign).

Medium: Murmur's `uwb_medium.py`; `--bias corrected` (default) leaves the APS011 residual after an
RSL-based correction, as Murmur's firmware gets; `raw` applies the full APS011 bias (−9 cm at 1 m).
Distances are integer cm (truncated): about −0.5 cm bias.

### Stage 2: closed loop (SRv2 feeds Murmur's swarm app)

`MURMUR_SITL_APP=srv2_swarm` flies Murmur's firmware app (swarm EKF, guidance,
GNSS-denied flight; `murmur/firmware/murmur_app`, needs Murmur with its external-source
input) on SRv2's ranges; only the protocol differs from the Murmur runs.
* `crazysim/src/srv2_swarm_glue.c` – range instants (regular: the peer's previous message,
  exact in Stage 1 data; compensatory: own TX before it, ~1.5 cm residual at 1 m/s), only
  effective ranges; a trailer on every SRv2 frame (added/stripped in `srv2_adhoc.c`, SRv2 code
  unchanged, counted in the airtime) carries the sender's mean acceleration since its previous
  frame and, for `srv2-shared`, its new ranges with their ages. `srv2-local` = SRv2 as
  published (own ranges only). Estimator windows 20 ms, closed 0.25 s late; later inputs are
  dropped and counted (`MS EXT`, `late_frac`).
* `crazysim/run_stage2.py` – murmur / srv2-shared / srv2-local × sizes × hold/swap/shrink ×
  seeds through Murmur's `run_swarm.py`; SRv2 runs get the APS011 residual after correction in
  the medium (Murmur corrects in firmware).

    # in WSL, <swarm> = folder with murmur/ and CrazySim/ (setup_crazysim.sh)
    SWARM=~/swarm bash crazysim/build_cf2_srv2.sh
    SWARM=~/swarm python3 crazysim/run_srv2.py --n 6 --seconds 30            # hover
    SWARM=~/swarm bash crazysim/run_stage1.sh 10 6 40                       # hover + motion campaign
    SWARM=~/swarm bash ../../sim/crazysim/build_cf2_swarm.sh            # Murmur build (for Stage 2)
    SWARM=~/swarm python3 crazysim/run_stage2.py --seeds 10 --sizes 6,8      # Stage 2 campaign

## IEEE 802.15.4z scheduled ranging (second baseline, host level)

Quick-and-dirty model of the standard's scheduled ranging rounds in the same medium
(`srbaseline/ieee4z.py`): a controller (drone 1) sends a ranging control message (20 B) before
every round; a round is one DS-TWR exchange with Murmur's frame / turnaround / guard constants.
Variants `4z-<schedule>-<sharing>`:
* schedule `o2m` – one-to-many rounds, initiator i ranges every j > i (N-1 rounds, unbalanced);
  `pairwise` – N(N-1)/2 unicast rounds (= pairwise TDMA);
* sharing `local` – a range is known only at its responder (4z default);
  `shared` – one RCM + one REPORT per drone per cycle carries every range to every drone.
Not modelled: STS / security, contention-based phases, controller hand-over. With
`schedule="balanced", control="beacon"` the engine reproduces Murmur's cycle exactly.

    ./run_4z.sh 3 20 5 60 ring:6,ring:8      # protocol level (N = 5..25) + closed loop (hold, 3-m ring)
    python3 experiments/ieee4z_cycle.py      # analytical cycle / per-pair rate (paper Fig. 5)

Closed loop: `IEEE4zProtocol` in `srbaseline/closed_loop.py` (per-step estimator, ideal IMU sharing,
as the SRv2 variants). Results: `results/ieee4z/`.

### Second round (`run_campaign_4z.sh`, results/ieee4z/campaign)
`experiments/campaign_4z.py`: A hold N = 6–12, B frame loss 2–20 %, C drone 1 lands, D swap/shrink,
E Murmur with ideal IMU, P protocol level with loss; `murmur-host` = Murmur's schedule in the same
engine / medium / per-step estimator as 4z. **C (host variants) and C2 are not used**: Murmur's engine
applies the member timeout only in cycle mode, so in per-step mode a landed drone is never removed
(`campaign_c2_not_used.jsonl` kept for the record). Controller loss is measured at protocol level
instead: `python3 experiments/ieee4z_ctrl_loss.py` → `results/ieee4z/ctrl_loss.txt`.
Paper tables: `python3 experiments/make_4z_tables.py results/ieee4z/campaign/summary.txt PAPER_DIR`.
