# murmur_uwb: the ranging protocol core (Phase C)

Platform-independent C implementation of the paper's ranging layer:
interleaved DS-TWR with the balanced TDMA schedule (Algorithm 1),
**radio-anchored timing (R8)** and **beacon holdover (R9)**. The same sources
build for the Crazyflie SITL (virtual DW1000, `firmware/sitl/vdw1000`) and,
later, for the Crazyflie with a Loco deck (Phase F).

| File | Role |
|---|---|
| `mu_config.h` | node/timing configuration, Table I presets `MU_TIMING_FIRMWARE`, `MU_TIMING_ANCHORED` |
| `mu_platform.h` | the 3 platform hooks: `mu_plat_alarm_at(dw_time)`, `mu_plat_alarm_cancel()`, `mu_plat_log()` |
| `mu_protocol.h/.c` | event-driven state machine; entry points `mu_init`, `mu_start`, `mu_on_irq`, `mu_on_alarm` |
| `mu_ilv_schedule.c` | compiles the original `ilv_schedule.c` (Algorithm 1) unchanged |
| `mu_app.h` | data interface for an application (Phase D): weak hooks `mu_app_on_cycle/on_range/on_report`, `mu_app_report_extra` (bytes appended to the own REPORT, e.g. the R2 extension), schedule accessors `mu_cycle_us`, `mu_response_offset_us`, `mu_report_build_offset_us`, `mu_baro_offset_us` (common R2 barometer stamp) |

SITL glue: `firmware/sitl/murmur_node/murmur_node_sitl.c` (FreeRTOS task,
env `MURMUR_N`, `MURMUR_TIMING=anchored|firmware`, `MURMUR_HOLDOVER`,
`MURMUR_LEAD_US`, `MURMUR_START_MS`, `MURMUR_ANT_DLY`); app selection in
`firmware/sitl/common/sitl_ext.c` (`MURMUR_SITL_APP=murmur_node|twr_test`).
Build: `sim/crazysim/build_cf2_uwb.sh`.

## What is kept from the BP-TWR-400 firmware

Algorithm 1 (source unchanged), the frame layouts of POLL/RESPONSE/FINAL/REPORT
(802.15.4 FC 0x61 0x88, PAN 0xF0F2, 16-bit addresses), sub-slot `k` for the
k-th responder, partial FINAL on a response-window timeout, abandoned block
when no RESPONSE arrives, asymmetric DS-TWR on 32-bit stamps, the 28-byte
diagnostic tail of the REPORT.

## What changed

* **R8, radio-anchored timing.** No MCU timer schedules the air interface.
  Each transmission is a delayed TX at a radio time anchored to the beacon's
  RX timestamp `T_b`, Eq. (4): POLL of block `s` at
  `T_b + (T_B + (s-1)T_blk)(1+eta)`, REPORT of drone `a` after the last block,
  next beacon at `T_b + T_cyc` on the reference node. RESPONSE `k` at
  `POLL_RX + k*phase + resp_offset`, FINAL at `POLL_TX + C*phase + final_offset`.
  `eta` is estimated from successive beacon intervals. The MCU only wakes up
  `tx_prep_lead_us` (800 µs) before its own transmissions; otherwise it reacts
  to radio interrupts. Delayed-TX targets are programmed as `target - tx_ant_dly`
  so that the *antenna* time lands on the schedule (the chip ignores the
  low 9 bits; the predicted stamp accounts for that).
* **R9, holdover.** A drone that misses a beacon (watch window
  `beacon_watch_us` after the expected time) extrapolates `T_b` by `T_cyc(1+eta)`
  and keeps its slots. The beacon carries a 16-bit cycle ID.
* **R5.** Distances are rounded to the nearest cm (the firmware truncated).

## Semantics difference vs Table V of the paper (to settle in the paper)

In the firmware, and therefore here, a **responder answers a POLL whether or
not it received that cycle's beacon**; the POLL itself carries everything the
responder needs. Table V and the Python model treat a drone without a beacon
as silent for the whole cycle. With holdover on, the two agree (the drone
keeps its timing anyway). Without holdover, they differ: with B 20% and
P/Q/G/D 5% loss, partial FINALs per block are 0.22 (firmware) vs 0.48
(Python), abandoned blocks 0.002 vs 0.014. The ranging and delivery ratios
rho/delta are the same in both. Either the paper states the firmware behaviour, or
the Python model is changed to match it.

## Limitations of the SITL validation

* MCU execution time is zero (lockstep); the 800 µs lead and the IRQ latency
  of a real STM32 + Loco deck are not exercised. The alarm is a stand-in for
  an STM32 timer compare against `SYS_TIME`.
* The Crazyflie platform layer for the Loco deck (SPI, IRQ line, timer) is
  still to be written (Phase F); it must implement only `mu_platform.h` and
  the deca driver port.

## Validation (sim/crazysim/validate_protocol.py)

See `sim/crazysim/README.md` and `sim/crazysim/results/phase_c_validation.jsonl`.
