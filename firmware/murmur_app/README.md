# murmur_app — swarm estimator + guidance app for the Crazyflie (Phase D)

Crazyflie firmware app (FreeRTOS task, commander, log/param API) on top of
the ranging core (`firmware/murmur_uwb`) and the swarm library
(`firmware/murmur_swarm`). Same source for the SITL (CrazySim) and, later,
the Crazyflie + Loco deck (Phase F). SITL start-up: `firmware/sitl/murmur_swarm`
(`MURMUR_SITL_APP=murmur_swarm`, configuration from the environment, see the
file header); build: `sim/crazysim/build_cf2_swarm.sh`; runs:
`sim/crazysim/run_swarm.py`.

## Data flow (identical times in every copy)

* **Swarm time** tau: cycle c starts at c T_cyc (timing-reference clock).
* **Ranges** (initiator i, responder j, cycle c) are fused at their nominal
  RESPONSE instant c T_cyc + `mu_response_offset_us(i, j)` (R2: ranges at
  scheduled block times), one cycle behind (R4): cycle c is closed when cycle
  c+1 starts, i.e. after all REPORTs of c.
* **R2 report extension** (13 bytes appended to every REPORT through
  `mu_app_report_extra`): tag 'A', cycle ID, mean world-frame acceleration
  (gravity removed, int16 mm/s^2 x3) and mean barometric altitude (int32 mm,
  the raw pressure altitude `baro.asl`, not the Kalman height: that one
  carries a per-drone offset from its one-sample baro reference)
  over the window between the sender's previous and current REPORT build.
  Copies apply the acceleration as *held from the window start* (c-1) T_cyc +
  build offset of the sender (`acceleration_sample_covers_elapsed_interval =
  0`), so the ranges of a cycle are predicted with the accelerations of that
  same window, and the barometer at the cycle's common barometer time c T_cyc
  + `mu_baro_offset_us()` (middle of the ranging blocks), so the barometers
  of one cycle merge into one sample (one batch of differences). Samples
  reach a copy out of order; `ms_cycle_push` keeps the buffer sorted and
  merges equal times (as `CycleSwarmEstimator.push` with `swarm_imu_sharing =
  "report"` in the Python engine).
  The preintegrated delta-p of the R2 decision is not sent (the EKF does not
  use it). A lost REPORT leaves the sender's previous mean held.
* **Guidance** at 10 Hz on the control copy predicted to now; pair estimates
  minus the known dither (time origin = guidance start); collision avoidance
  with close counts from the own copy, raw ranges of the own copy (age
  <= 0.5 s), braking latency T_cyc + control period; tilt feedforward
  ('mean') added to the held command.
* **Flight** (GNSS-denied): command (+ dither feedforward d'' + tau d''') ->
  roll/pitch setpoints (Crazyflie signs: negative pitch accelerates +x,
  negative roll +y; tilt limit 20 deg), altitude held on the Kalman estimate
  fused with the barometer. The app takes off by itself (level, altitude ramp,
  no x/y control) after resetting the estimator on the ground; the altitude
  setpoint is slewed (take-off z / 2 s, at most 0.5 m/s, also for target
  changes: a baro-only height lost ~1 m in a 2.4 m climb in 2 s); it sets
  `kalman.mNBaro` 0.2 m and disables the Kalman supervisor bounds
  (`kalman.maxPos/maxVel` = 0: x/y are unobservable and drift; a reset in
  mid-manoeuvre corrupted the attitude).
* **Onboard estimator** (`estimator`, SITL `MURMUR_EST`; default 1 = complementary since Oct 26, 0 = Kalman):
  without a position source the Kalman's horizontal velocity states run away
  (5-24 m/s after 60 s in CrazySim) and leak into its height through the
  body-frame velocity, which crashed long flights. `1` = complementary: the app
  switches `stabilizer.estimator` on the ground before take-off, from start_s
  lowers the Mahony gain to `comp_two_kp` (2/30: time constant 30 s;
  `MURMUR_EST_KP`, `_KI`), and builds the R2 acceleration from `acc.*`
  rotated by the attitude quaternion minus gravity. Height setpoints are then
  pressure altitude (offset = ground `baro.asl`). `comp_alpha_asl`
  (`posEstAlt.estAlphaAsl`, `MURMUR_EST_ALPHA`, default 0.90; 0.99 makes the
  height loop oscillate). Own vertical filter (`comp_height_filter`, default
  on, `MURMUR_EST_HF`; `comp_height_omega` 1.5 rad/s, `MURMUR_EST_HF_W`): z,
  vz and accel-z bias from the world vertical acceleration and the raw
  barometer (triple pole at -omega), zeroed on the ground at the estimator
  switch, fed to the altitude estimator as a range (TOF) measurement at
  100 Hz (`posEstAlt.estAlphaZr` 0.5); height setpoints are then above the
  take-off point. With it 3-D layers hold 4.9/4.3 cm (without 6.7/7.5).
  CrazySim Oct 26: 2-D ring holds 120 s and swaps all
  converge (2.6-3.3 cm); 3-D layers 6.7/7.5 cm (height jitter 5-10 cm vs
  2-3 cm with the Kalman).
* **Tilt-model widening** (`tilt_widen_at_s`, SITL `MURMUR_TILT_WIDEN_AT` /
  `_DEG` / `_TAU`; default off): without a position source the Crazyflie's
  own attitude estimate drifts (CrazySim: ~0.02 deg/s per axis, so the R2
  accelerations ramp to ~0.6 m/s^2 error within a minute). The swarm EKF's
  Gauss-Markov tilt (0.5 deg / 20 s) cannot follow that and the rigid-spin
  mode absorbs the rest. At `start_s + tilt_widen_at_s` both filter copies
  switch to `tilt_widen_deg` / `tilt_widen_tau_s` (3 deg / 100 s;
  `ms_ekf_retune_tilt`). From the start it hurts initial convergence, hence
  the delay.

## 3-D formations (`d = 3`)

The swarm EKF and guidance run in 3-D (barometer differences + ranges). The
vertical axis is flown through the Crazyflie's own altitude hold: setpoint =
nominal height (`z_hold` + target offset to drone 1) + a **vertical consensus
correction**: every guidance step, each drone integrates the mean error of
its estimated relative heights to the others (own swarm EKF copy) against the
desired ones, rate 0.3 /s, limit 0.6 m (`MURMUR_VZ_RATE`, 0 = off). The
errors are antisymmetric between pairs, so the corrections sum to zero and
the swarm's mean altitude is not changed: only what the swarm observes
(relative geometry) is controlled. Without it every drone keeps its Kalman
baro-reference offset (~0.1 m std) and the relative heights stay 9-11 cm off.
The vertical component of the guidance command is not used (the Python
point-mass model flies it directly). CrazySim layers:6 hold, 3 m: 13.4 cm
(before) -> 7.7 cm (slewed take-off) -> 3.1 cm (consensus); shrink to 0.5:
6.1 cm.

## Dither amplitude: 5 cm on the Crazyflie

With the paper's 2 cm the formation's rigid rotation rate is effectively
unobserved (a constant-rate spin looks like constant relative accelerometer
biases to the swarm EKF) and never damped. With the slow 0.2 s acceleration
lag of the Python model this is benign; with the Crazyflie's fast attitude
response (~0.07 s) a shrink spins the formation up until the loop breaks.
Reproduced in Python with `acceleration_lag_tau_s=0.07` (also with ideal IMU
sharing, so it is not caused by R2); 5 cm fixes it there (5/5 seeds with the
Crazyflie-like vehicle) and in CrazySim (shrink 5.4/5.3 cm instead of
blow-up, 5 % loss hold 4.5 cm, N = 4 stable). `MURMUR_DITHER_A` overrides.

Not implemented yet (engine features of the Python model): stale pairs /
lost-link handling, rejoin by state transfer, isolated hold course,
MCU-time budget on the
STM32F405, float build.
