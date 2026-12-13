# Virtual DW1000 and radio medium (Phase B)

Goal: run the real Murmur ranging firmware inside CrazySim, on a simulated
DW1000, with every frame timed and timestamped as on hardware (protocol in
the loop, "Level 2").

```
 firmware (cf2, one per drone)                simulator (crazysim.py, MuJoCo)
 ranging code                                 uwb_medium.py (plugin)
   | deca_device_api.h                           | clocks, propagation, link model
 firmware/sitl/vdw1000  <-- device channel -->   | (simulator/core/uwb_link.py)
 (virtual DW1000)           of the lockstep link
```

The CrazySim fork (branch `murmur/devices`) provides the generic parts:
lockstep with a simulator-owned clock, a device channel (device data on each
tick, device events as interrupts at exact times without a tick), out-of-tree
SITL sources, and simulator plugins. See
`CrazySim/crazyflie-firmware/sitl_make/LOCKSTEP.md`.

## Virtual DW1000 (`firmware/sitl/vdw1000`)

Implements the Decawave driver API subset that the Murmur firmware uses
(driver 0x030001, headers from `BPHero_UWB_BP400_Location/.../decadriver`),
with the semantics of that driver's code:

| Function / register | Behaviour |
|---|---|
| `dwt_starttx` | immediate, or delayed at `(hi32 & ~1) << 8`; delayed TX whose preamble would start less than 10 us after "now" is refused like HPDWARN/TXPUTE: TRXOFF, `DWT_ERROR` (=1 in this driver), HPDWARN set |
| `dwt_rxenable` | immediate or delayed; a late delayed RX turns on immediately and returns `DWT_ERROR` |
| `dwt_forcetrxoff` | radio off; clears TX, RX-error and RX-good events (not RX timeouts) |
| `dwt_setrxtimeout` | frame-wait timeout in 1.0256 us units from RX turn-on (0 = off) |
| `SYS_STATUS` | write 1 to clear; RXFCG etc. on a good frame, RXFCE on corruption, AFFREJ on filtering, RXRFTO on timeout, TXFRS on TX done |
| `SYS_MASK` / IRQ | the handler runs on a rising edge of `SYS_STATUS & SYS_MASK` |
| `RX_FINFO`, buffers, stamps | frame length incl. FCS, RX/TX 40-bit stamps, `dwt_readrxdata` |
| `dwt_readdiagnostics` | consistent with the medium's received level through the formula of `dwGetReceivePower()` (CIR power saturates near -62 dBm as the 16-bit register does) |
| `dwt_readsystimestamphi32` | the node's DW1000 time at the current tick or event |

Not modelled (reported as "unsupported" if used): `DWT_RESPONSE_EXPECTED`,
double RX buffer, auto re-enable, sleep, OTP, a rising IRQ edge caused only
by unmasking.

## Radio medium (`uwb_medium.py`)

* Clocks: `(t (1 + e) f + o) mod 2^40`, f = 499.2 MHz x 128 (15.65 ps), e per
  node (default uniform +-10 ppm), random offset (exercises wrap-around).
* Timing: SHR = (preamble + SFD) symbols, airtime as in `uwb_link.py`
  (PHR at 850 kb/s, Reed-Solomon on data). Delayed TX: digital RMARKER at the
  programmed time; TX stamp = programmed + configured TX antenna delay; RX
  stamp = local time of the digital RMARKER - configured RX antenna delay +
  reception error. True antenna delays = configured + optional error
  (`antenna_delay_error_ticks`). Time of flight from MuJoCo poses (antenna
  offset rotated with the body, velocity within the 1 ms step).
* Reception: the receiver must listen `acq_symbols` (64) preamble symbols
  before the SFD and not be locked to another frame. A frame is lost with
  the PER of `uwb_link.py` at its received level (path loss, Gauss-Markov
  shadowing per pair, fading per frame). Overlapping frames corrupt it
  (RXFCE) unless they are `capture_db` (10 dB) weaker. Frame filtering per
  the receiver's PAN/address/type settings. After any outcome the receiver
  is off. The frame-wait timeout aborts a frame in progress
  (`rx_timeout_aborts_frame`, to verify on hardware).
* Reception error: APS011 RSL bias, noise `noise_std_m(rsl) x 4/sqrt(6)`
  (so that a symmetric DS-TWR range has uwb_link's per-range noise; range
  bias carries over unchanged), positive outliers.
* Trace (`trace_out`): every TX, reception (true distance, RSL, error, stamp),
  miss (not listening, busy, link), collision and timeout, plus the node clocks.

## Validation (`validate_uwb.py`, DS-TWR test app `firmware/sitl/twr_test`)

Two drones on the ground, BP-TWR-400 radio settings (ch 2, 64 MHz PRF,
512 symbols, 6.8 Mb/s) and antenna delays, reply delays 1000/1500 us.
Results of Oct 24, 2026 (`results/phase_b_validation.jsonl`, 17/17 pass):

| Scenario | Result |
|---|---|
| Ideal medium, clocks +-10 ppm, 3 m | DS-TWR error mean +0.33 mm, std 1.14 mm (timestamp resolution 4.7 mm) |
| Single-sided range from the same stamps | drift error +2.4070 m vs theory c Da (e_r - e_i)/2 = +2.4066 m |
| 40-bit wrap-around during the run | DS-TWR mean -0.10 mm, std 0.86 mm; SS error -1.5741 m vs -1.5739 m |
| Late delayed TX | reply 578 us refused (bound = POLL airtime + 10 us = 580.4 us), 583 us accepted |
| Two initiators, equal power | 41 collisions, 0 ranges |
| Interferer 14.8 dB weaker | stronger POLL captured, 40 ranges |
| Realistic link, 3 m, 60 s | mean -40.1 mm in uwb_link 95% band [-50.7, -32.8]; std 39.6 mm in [35.7, 47.2] |
| Link loss, 45 m, no shadowing | 16.60 % of 3000 frames in uwb_link band [15.93, 18.47] % |
| Determinism | same seed: identical ranges and radio trace; other seed differs |

## Limitations and notes for the port (Phase C)

* The MCU is infinitely fast: within a tick or event the DW1000 time is
  frozen. **Busy-waits on `SYS_STATUS` never end** - `node_wait_tx_done()`
  (node_common.c) must become event driven (TXFRS interrupt or semaphore)
  in the platform layer. Interrupt latency and processing budgets
  (R8-R10) can only be verified on hardware.
* RXFCG is raised at the end of the frame (no receiver processing delay).
* The FreeRTOS tick stays 1 ms; protocol timing must use the DW1000 clock
  (radio-anchored, R8).
* LOS only (paper scope); isotropic antenna; no body shadowing.

## Usage

```bash
bash build_cf2_uwb.sh                      # firmware with vdw1000 + twr_test
python3 validate_uwb.py all                # ~3 min on 20 cores
# or one run:
MURMUR_SITL_APP=twr_test SPAWN="0,0 3,0" CF2_BIN=<build>/cf2 \
  bash run_headless.sh 2 120 --lockstep --fast --seed 1 --duration 5 \
  --plugin uwb_medium.py:UwbMedium --plugin-config cfg.json
```
