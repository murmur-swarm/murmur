/**
 * @file    murmur_app.c
 * @brief   Murmur swarm app for the Crazyflie, see murmur_app.h.
 */
#include "murmur_app.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include "commander.h"
#include "log.h"
#include "param.h"
#include "stabilizer_types.h"
#include "estimator.h"
#include "usec_time.h"

#include "mu_app.h"
#include "mu_platform.h"
#include "ms_cycle.h"
#include "ms_dither.h"
#include "ms_swarm.h"

#define GRAVITY_MS2      9.80665
#define R2_TAG           0x41u          /* 'A': R2 extension, version 1 */
#define R2_LEN           13u
#define R2_BARO_INVALID  INT32_MIN
#define TASK_PERIOD_MS   2u
#define MS_PI            3.14159265358979323846

static murmur_app_config_t C;
static ms_cycle_est est;            /* this drone's copy */
/* The control copy is predicted to "now" in place (mean only; P is not
 * touched by a mean prediction) and restored afterwards, under mtx: no
 * second full-size filter in RAM (STM32F405). */
static ms_real view_x[MS_MAX_STATE];
static ms_real view_t;

static void control_view_begin(double tau)
{
    ms_ekf *c = &est.control;
    memcpy(view_x, c->x, sizeof(ms_real) * (size_t)c->size);
    view_t = c->filter_time_s;
    if (tau > c->filter_time_s) ms_ekf_predict_mean_to(c, tau);
}

static void control_view_end(void)
{
    ms_ekf *c = &est.control;
    memcpy(c->x, view_x, sizeof(ms_real) * (size_t)c->size);
    c->filter_time_s = view_t;
}
static SemaphoreHandle_t mtx;
static bool ready;
static bool lazy_init(void);

/* swarm time */
static bool have_cycle;
static uint16_t last_id;
static int32_t cyc;                 /* unwrapped current cycle */
static int32_t next_close;          /* first cycle not yet closed */
static double t_cyc_s;
static double tau_cycle_start;
static uint64_t usec_cycle_start;
static double close_offset_s;       /* end of the ranging blocks, before any report */

/* external data source (murmurAppSetExternalSource) */
static bool ext_on;
static murmur_app_ext_source_t ext;
static uint32_t ext_late_r, ext_late_s;

/* own R2 accumulation (app task writes, protocol task reads) */
static double acc_sum[3], baro_sum, acc_time, baro_time;

/* raw ranges seen by this copy that involve me (emergency fallback) */
static double raw_val[MS_MAX_DRONES], raw_tau[MS_MAX_DRONES];

/* guidance */
static ms_real integral[MS_MAX_DRONES][2];
static ms_real held_cmd[3];
static bool started;
static bool reset_done;
static uint32_t closes, reports_rx, samples_rx, ranges_rx;

static logVarId_t id_ax, id_ay, id_az, id_z, id_asl, id_yaw, id_sup, id_thr, id_kvx, id_kvy, id_kvz;
static logVarId_t id_bx, id_by, id_bz, id_qx, id_qy, id_qz, id_qw;
static double z_frame;              /* complementary: z setpoints are pressure altitude, offset = ground asl */
/* own vertical filter (comp_height_filter) */
static bool zf_on, zf_tof;
static double zf_ref, zf_z, zf_v, zf_b;
static unsigned zf_tick;
static double z_corr;               /* 3-D vertical consensus correction [m] */
static double z_cmd;                /* slewed altitude setpoint [m] */
static bool landed;                 /* after a landing: motors off for good */
static double rot_w;                /* estimated formation angular velocity [rad/s] */

/* ------------------------------------------------------------ defaults */

void murmurAppConfigDefaults(murmur_app_config_t *c)
{
    memset(c, 0, sizeof(*c));
    c->d = 2;
    c->switch_s = -1.0;
    c->start_s = 6.0;
    c->z_hold = 0.5;
    c->takeoff_s = 1.0;
    c->takeoff_duration_s = 2.0;
    c->land_s = 1e9;
    c->takeoff_climb_rate_mps = 0.5;
    c->vertical_consensus_rate = 0.3;
    c->vertical_correction_limit_m = 0.6;
    c->rotation_damping = 0.0;
    c->tilt_widen_at_s = -1.0;
    c->estimator = 1;
    c->comp_two_kp = 2.0 / 30.0;
    c->comp_two_ki = 0.0;
    c->comp_alpha_asl = 0.90;
    c->comp_height_filter = 1;
    c->comp_height_omega = 1.5;
    c->tilt_widen_deg = 3.0;
    c->tilt_widen_tau_s = 100.0;
    c->kalman_baro_noise_m = 0.2;
    ms_ekf_cfg_default(&c->ekf);
    /* experiments/ekf_ladder_diagnostic.py swarm_cfg_for("imu_dither_oc", tilt 0.5 deg / 20 s) */
    /* Paper value (0). R2 delivers other drones' accelerations as per-cycle
       means held over the window; extra white relative acceleration (e.g.
       0.5 m/s^2, MURMUR_Q) keeps the estimate consistent through manoeuvres at
       the tilt limit, but it also hides a slow rigid spin of the formation
       (CrazySim, Oct 25 2026: 3 m hold 3.1 cm with 0, 9.7 cm with 0.5). */
    c->ekf.process_acceleration_std = 0.0;
    c->ekf.acceleration_noise_std = 0.05;
    c->ekf.acceleration_sample_period_s = 0.01;
    c->ekf.measurement_range_std = 0.04;
    c->ekf.barometer_noise_std = 0.08;
    c->ekf.initial_position_std = 1.0;
    c->ekf.initial_velocity_std = 0.2;
    c->ekf.estimate_acceleration_bias = 1;
    c->ekf.acceleration_bias_std = 0.05;
    c->ekf.acceleration_bias_random_walk = 1e-3;
    c->ekf.horizontal_bias_extra_std = GRAVITY_MS2 * 0.5 * MS_PI / 180.0;
    c->ekf.horizontal_bias_extra_random_walk = 0.0;
    c->ekf.horizontal_bias_time_constant_s = 20.0;
    c->ekf.acceleration_sample_covers_elapsed_interval = 0;   /* R2: held from the window start */
    c->ekf.observability_constrained = 1;
    c->ekf.observability_constrained_transition = 1;
    c->ekf.rotation_std_cap_deg = 5.0;
    /* campaign STEP6 + NOMINAL */
    c->speed_coef = 0.25;
    c->speed_coef_ref_neighbours = 5.0;     /* N = 6 unchanged */
    c->position_gain = 4.0;
    c->velocity_gain = 4.0;
    c->integral_gain = 2.0;
    c->relative_altitude_weight = 1.0;
    c->integral_error_band_m = 1.0;
    c->integral_limit = 1.0;
    c->integral_band_factor = 0.0;
    c->target_ramp_s = 0.0;
    c->target_lateral = 0.25;
    c->formation_max_acceleration = 0.0;
    c->formation_error_saturation_m = 1.0;
    c->control_hz = 10.0;
    c->avoidance_on = 1;
    /* Crazyflie-sized (decision Oct 26 2026): 0.6/1.2/0.6 m was sized for the
       450 mm drones and fails at the 1.2 m hardware spacing (campaign E3). */
    c->avoidance.min_distance = 0.3;
    c->avoidance.safety_distance = 0.6;
    c->avoidance.gain = 0.15;
    c->avoidance.uncertainty_sigmas = 2.0;
    /* cap on the uncertainty margin (Oct 26 2026): an unconverged estimate must
       not make every pair look inside d_s (Python E1v2 at 1.2 m spacing) */
    c->avoidance.max_uncertainty_margin = 0.15;
    c->avoidance.emergency_distance = 0.3;
    c->avoidance.max_acceleration = 3.0;
    c->avoidance.damping = 3.0;
    c->avoidance.has_emergency_acceleration = 1;
    c->avoidance.emergency_acceleration = 3.0;
    c->avoidance.tangential = 1.5;
    c->avoidance.tangential_speed = 0.5;
    c->avoidance.share_among_neighbours = 1;
    c->avoidance.braking_deceleration = 1.5;
    c->avoidance.braking_latency_s = 0.0;
    c->avoidance.braking_gain = 4.0;
    c->avoidance.braking_max_acceleration = 3.0;
    c->avoidance.braking_priority = 1;
    c->avoidance.freeze_integral = 1;
    c->raw_range_max_age_s = 0.5;
    c->dither_on = 1;
    /* 5 cm (paper nominal 2 cm): with the Crazyflie's fast attitude response
       the 2 cm dither leaves the formation's rigid spin unobserved and a
       shrink spins it up (Python with a 0.07 s lag and CrazySim, Oct 25 2026) */
    c->dither_amplitude_m = 0.05;
    c->dither_base_hz = 0.25;
    c->dither_step_hz = 0.02;
    c->lag_tau_s = 0.2;
    c->tilt_feedforward = 2;
    c->max_tilt_deg = 20.0;
    c->log_period_s = 0.5;
}

/* ------------------------------------------------------------ helpers */

static void put16(uint8_t *p, int32_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((v >> 8) & 0xFF); }
static int16_t get16(const uint8_t *p) { return (int16_t)(p[0] | (p[1] << 8)); }
static void put32(uint8_t *p, int32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(((uint32_t)v >> (8 * i)) & 0xFF); }
static int32_t get32(const uint8_t *p) { return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24)); }

static int32_t clamp_i(double v, int32_t lo, int32_t hi)
{
    if (!(v == v)) return 0;
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int32_t)lround(v);
}

static int32_t unwrap(uint16_t id)
{
    return cyc + (int16_t)(uint16_t)(id - (uint16_t)cyc);
}

static double tau_now(void)
{
    if (ext_on) return ext.now_s();
    return tau_cycle_start + (double)(usecTimestamp() - usec_cycle_start) * 1e-6;
}

/* Targets at swarm time tau; during a gradual change the intermediate shape
   is written into buf (caller's, so that tasks don't share it). */
static const ms_real (*active_targets(double tau, ms_real buf[MS_MAX_DRONES][3]))[3]
{
    if (!(C.has_targets2 && C.switch_s >= 0.0 && tau >= C.switch_s)) return C.targets;
    if (C.target_ramp_s <= 0.0 || tau >= C.switch_s + C.target_ramp_s) return C.targets2;
    const double s = 0.5 * (1.0 - cos(MS_PI * (tau - C.switch_s) / C.target_ramp_s));
    const double side = sin(MS_PI * s) * C.target_lateral;
    for (int k = 0; k < C.n; k++) {
        const double dx = C.targets2[k][0] - C.targets[k][0];
        const double dy = C.targets2[k][1] - C.targets[k][1];
        buf[k][0] = (ms_real)((1.0 - s) * C.targets[k][0] + s * C.targets2[k][0] - side * dy);
        buf[k][1] = (ms_real)((1.0 - s) * C.targets[k][1] + s * C.targets2[k][1] + side * dx);
        buf[k][2] = (ms_real)((1.0 - s) * C.targets[k][2] + s * C.targets2[k][2]);
    }
    return (const ms_real (*)[3])buf;
}

/* ------------------------------------------------------------ protocol hooks */

void mu_app_on_cycle(uint16_t cycle_id, char src)
{
    (void)src;
    if (!ready) return;
    xSemaphoreTake(mtx, portMAX_DELAY);
    if (!have_cycle) {
        cyc = (int32_t)cycle_id;
        next_close = cyc;
        have_cycle = true;
    } else {
        cyc = unwrap(cycle_id);
    }
    last_id = cycle_id;
    tau_cycle_start = cyc * t_cyc_s;
    usec_cycle_start = usecTimestamp();
    /* close every finished cycle: all its REPORTs are in */
    int32_t idx[64];
    ms_real end[64];
    int n = 0;
    while (next_close < cyc && n < 64) {
        idx[n] = next_close;
        end[n] = next_close * t_cyc_s + close_offset_s;
        n++;
        next_close++;
    }
    if (n > 0) {
        if (C.dump_inputs)
            for (int q = 0; q < n; q++) mu_plat_log("MS CLOSE c=%ld end=%.9f", (long)idx[q], (double)end[q]);
        int rc = ms_cycle_close(&est, n, idx, end, NULL);
        if (rc != MS_OK) mu_plat_log("MS EVT ev=close_error rc=%d c=%ld", rc, (long)idx[0]);
        closes += (uint32_t)n;
        ms_cycle_sync_control(&est);
    }
    xSemaphoreGive(mtx);
}

void mu_app_on_range(uint16_t cycle_id, uint8_t initiator, uint16_t cm)
{
    (void)cycle_id; (void)initiator; (void)cm;   /* the own row arrives with the own REPORT */
}

uint8_t mu_app_report_extra(uint16_t cycle_id, uint8_t *buf, uint8_t max)
{
    if (!ready || max < R2_LEN) return 0;
    double a[3], b, ta, tb;
    taskENTER_CRITICAL();
    for (int i = 0; i < 3; i++) { a[i] = acc_sum[i]; acc_sum[i] = 0.0; }
    b = baro_sum; ta = acc_time; tb = baro_time;
    baro_sum = acc_time = baro_time = 0.0;
    taskEXIT_CRITICAL();
    buf[0] = R2_TAG;
    put16(&buf[1], cycle_id);
    for (int i = 0; i < 3; i++) put16(&buf[3 + 2 * i], clamp_i(ta > 0.0 ? 1000.0 * a[i] / ta : 0.0, -32767, 32767));
    put32(&buf[9], tb > 0.0 ? clamp_i(1000.0 * b / tb, -2000000000, 2000000000) : R2_BARO_INVALID);
    if (C.log_r2) {
        mu_plat_log("MS R2 id=%u win=%.4f a=%.3f,%.3f,%.3f", cycle_id, ta,
                    ta > 0.0 ? a[0] / ta : 0.0, ta > 0.0 ? a[1] / ta : 0.0, ta > 0.0 ? a[2] / ta : 0.0);
    }
    return R2_LEN;
}

void mu_app_on_report(uint16_t cycle_id, uint8_t from, uint8_t count, const uint8_t *peers,
                      const uint16_t *cm, const uint8_t *extra, uint8_t extra_len)
{
    if (!ready || !have_cycle || from < 1 || from > C.n) return;
    xSemaphoreTake(mtx, portMAX_DELAY);
    reports_rx++;
    const bool r2 = extra_len >= R2_LEN && extra[0] == R2_TAG;
    const int32_t c = unwrap(r2 ? (uint16_t)(extra[1] | (extra[2] << 8)) : cycle_id);
    ms_cycle_range rs[MS_MAX_DRONES];
    int nr = 0;
    for (uint8_t e = 0; e < count && nr < MS_MAX_DRONES; e++) {
        const uint8_t i = peers[e];
        if (i < 1 || i > C.n || i == from || cm[e] == 0xFFFFu) continue;
        const double off = mu_response_offset_us(i, from);
        if (off < 0.0) continue;
        ms_cycle_range *r = &rs[nr++];
        r->cycle = c;
        r->instant = c * t_cyc_s + off * 1e-6;
        r->a = (uint8_t)((i < from ? i : from) - 1);
        r->b = (uint8_t)((i < from ? from : i) - 1);
        r->z = cm[e] * 0.01;
        const int me1 = C.me + 1;
        if (i == me1 || from == me1) {
            const int other = (i == me1 ? from : i) - 1;
            raw_val[other] = r->z;
            raw_tau[other] = r->instant;
        }
    }
    ranges_rx += (uint32_t)nr;
    ms_real acc[MS_MAX_DRONES][3];
    ms_real baro[MS_MAX_DRONES];
    memset(acc, 0, sizeof(acc));
    memset(baro, 0, sizeof(baro));
    uint32_t acc_mask = 0, baro_mask = 0;
    /* R2 (as CycleSwarmEngine report mode): the sender's mean acceleration is
     * held from its window start (its previous REPORT, built one cycle
     * earlier); its mean barometer is stamped at the cycle's common barometer
     * time, so the barometers of one cycle merge into one sample. Samples
     * arrive out of order; ms_cycle keeps its buffer sorted. */
    double t_sample = -1.0, t_baro = -1.0;
    if (r2) {
        const int k = from - 1;
        for (int i = 0; i < 3; i++) acc[k][i] = get16(&extra[3 + 2 * i]) * 1e-3;
        acc_mask = 1u << k;
        const int32_t bmm = get32(&extra[9]);
        if (C.d == 3 && bmm != R2_BARO_INVALID) {
            baro[k] = bmm * 1e-3;
            baro_mask = 1u << k;
            t_baro = c * t_cyc_s + mu_baro_offset_us() * 1e-6;
        }
        t_sample = (c - 1) * t_cyc_s + mu_report_build_offset_us(from) * 1e-6;
        samples_rx++;
    }
    if (C.dump_inputs) {
        char line[600];
        int ll = MU_SNPRINTF(line, sizeof(line), "MS PUSH t=%.9f from=%u am=%lu a=%.4f,%.4f,%.4f bm=%lu b=%.4f tb=%.9f r=",
                          t_sample, from, (unsigned long)acc_mask, r2 ? (double)acc[from - 1][0] : 0.0,
                          r2 ? (double)acc[from - 1][1] : 0.0, r2 ? (double)acc[from - 1][2] : 0.0,
                          (unsigned long)baro_mask, (double)baro[from - 1], t_baro);
        for (int q = 0; q < nr && ll < (int)sizeof(line) - 60; q++)
            ll += MU_SNPRINTF(&line[ll], sizeof(line) - (size_t)ll, "%s%ld,%.9f,%u,%u,%.2f", q ? ";" : "",
                           (long)rs[q].cycle, (double)rs[q].instant, rs[q].a, rs[q].b, (double)rs[q].z);
        mu_plat_log("%s", line);
    }
    int rc = ms_cycle_push_ranges(&est, nr, rs);
    if (rc == MS_OK && acc_mask)
        rc = ms_cycle_push(&est, t_sample, acc_mask, (const ms_real(*)[3])acc, 0, NULL, 0, NULL);
    if (rc == MS_OK && baro_mask)
        rc = ms_cycle_push(&est, t_baro, 0, NULL, baro_mask, baro, 0, NULL);
    if (rc != MS_OK) mu_plat_log("MS EVT ev=push_error rc=%d from=%u", rc, from);
    xSemaphoreGive(mtx);
}

/* ------------------------------------------------------------ external source */

void murmurAppSetExternalSource(const murmur_app_ext_source_t *src)
{
    ext = *src;
    ext_on = src != NULL && src->now_s != NULL && src->window_s > 0.0;
}

static int32_t ext_window(double t)
{
    return (int32_t)floor(t / t_cyc_s);
}

/* close every window that ended close_lag_s ago (caller: app task) */
static void ext_close(double tau)
{
    const int32_t target = ext_window(tau - ext.close_lag_s);
    if (next_close >= target) return;
    xSemaphoreTake(mtx, portMAX_DELAY);
    while (next_close < target) {
        int32_t idx[64];
        ms_real end[64];
        int n = 0;
        while (next_close < target && n < 64) {
            idx[n] = next_close;
            end[n] = next_close * t_cyc_s + close_offset_s;
            n++;
            next_close++;
        }
        int rc = ms_cycle_close(&est, n, idx, end, NULL);
        if (rc != MS_OK) mu_plat_log("MS EVT ev=close_error rc=%d c=%ld", rc, (long)idx[0]);
        closes += (uint32_t)n;
    }
    ms_cycle_sync_control(&est);
    cyc = target;
    xSemaphoreGive(mtx);
}

void murmurAppExtRange(double instant_s, int a, int b, double z_m)
{
    if (!ready || !ext_on || a == b || a < 0 || b < 0 || a >= C.n || b >= C.n || !(z_m > 0.0)) return;
    xSemaphoreTake(mtx, portMAX_DELAY);
    const int32_t c = ext_window(instant_s);
    if (c < next_close || instant_s <= est.shared.filter_time_s) {
        ext_late_r++;
    } else {
        ms_cycle_range r;
        r.cycle = c;
        r.instant = instant_s;
        r.a = (uint8_t)(a < b ? a : b);
        r.b = (uint8_t)(a < b ? b : a);
        r.z = z_m;
        if (a == C.me || b == C.me) {
            const int other = a == C.me ? b : a;
            if (instant_s > raw_tau[other]) {
                raw_val[other] = z_m;
                raw_tau[other] = instant_s;
            }
        }
        const int rc = ms_cycle_push_ranges(&est, 1, &r);
        if (rc != MS_OK) mu_plat_log("MS EVT ev=push_error rc=%d range=%d,%d", rc, a, b);
        else ranges_rx++;
    }
    xSemaphoreGive(mtx);
}

void murmurAppExtSample(double t_s, int k, const double acc[3])
{
    if (!ready || !ext_on || k < 0 || k >= C.n) return;
    xSemaphoreTake(mtx, portMAX_DELAY);
    if (t_s <= est.shared.filter_time_s) {
        ext_late_s++;
    } else {
        ms_real a[MS_MAX_DRONES][3];
        memset(a, 0, sizeof(a));
        for (int i = 0; i < 3; i++) a[k][i] = acc[i];
        const int rc = ms_cycle_push(&est, t_s, 1u << k, (const ms_real(*)[3])a, 0, NULL, 0, NULL);
        if (rc != MS_OK) mu_plat_log("MS EVT ev=push_error rc=%d from=%d", rc, k + 1);
        else samples_rx++;
    }
    xSemaphoreGive(mtx);
}

int murmurAppExtTakeOwnSample(double acc[3])
{
    double a[3], ta;
    taskENTER_CRITICAL();
    for (int i = 0; i < 3; i++) { a[i] = acc_sum[i]; acc_sum[i] = 0.0; }
    ta = acc_time;
    baro_sum = acc_time = baro_time = 0.0;
    taskEXIT_CRITICAL();
    for (int i = 0; i < 3; i++) acc[i] = ta > 0.0 ? a[i] / ta : 0.0;
    return ta > 0.0;
}

/* ------------------------------------------------------------ guidance */

static void compute_guidance(double tau)
{
    ms_real tg_buf[MS_MAX_DRONES][3];
    const ms_real (*tg)[3] = active_targets(tau, tg_buf);
    ms_real desired[MS_MAX_DRONES], alt[MS_MAX_DRONES];
    for (int j = 0; j < C.n; j++) {
        ms_real s = 0.0;
        for (int a = 0; a < C.d; a++) s += (tg[j][a] - tg[C.me][a]) * (tg[j][a] - tg[C.me][a]);
        desired[j] = sqrt(s);
        alt[j] = tg[j][2] - tg[C.me][2];
    }
    ms_dither dz;
    const double td = tau - C.start_s;
    if (C.dither_on) ms_dither_spread(&dz, C.n, C.dither_amplitude_m, C.dither_base_hz, C.dither_step_hz, 0, 0.0);
    ms_pair_estimate pe[MS_MAX_DRONES];
    int counts[MS_MAX_DRONES];
    ms_avoidance av = C.avoidance;
    if (av.braking_latency_s <= 0.0) av.braking_latency_s = t_cyc_s + 1.0 / C.control_hz;
    ms_real ff[2] = { 0, 0 };
    int ff_ok = 0;
    xSemaphoreTake(mtx, portMAX_DELAY);
    control_view_begin(tau);
    ms_swarm_pair_estimates(&est.control, C.me, C.dither_on ? &dz : NULL, td, pe);
    if (C.avoidance_on && av.share_among_neighbours) ms_ekf_close_counts(&est.control, av.safety_distance, counts);
    if (C.tilt_feedforward && est.control.gm)
        ff_ok = ms_ekf_tilt_feedforward(&est.control, C.me, C.tilt_feedforward == 2 ? 1 : 0, ff) == MS_OK;
    control_view_end();
    xSemaphoreGive(mtx);
    ms_real raw[MS_MAX_DRONES];
    for (int j = 0; j < C.n; j++)
        raw[j] = (raw_tau[j] > -1e8 && tau - raw_tau[j] <= C.raw_range_max_age_s) ? raw_val[j] : (ms_real)NAN;
    ms_real zero_v[3] = { 0, 0, 0 };
    ms_guidance_input in;
    memset(&in, 0, sizeof(in));
    in.n = C.n;
    in.point_index = C.me;
    in.spatial_dimension = C.d;
    in.dt = 1.0 / C.control_hz;
    in.speed_coef = C.speed_coef_ref_neighbours > 0.0 && C.n > 1
        ? C.speed_coef * C.speed_coef_ref_neighbours / (ms_real)(C.n - 1) : C.speed_coef;
    in.position_gain = C.position_gain;
    in.velocity_gain = C.velocity_gain;
    in.integral_gain = C.integral_gain;
    in.relative_altitude_weight = C.relative_altitude_weight;
    in.control_interval_s = 1.0 / C.control_hz;
    in.integral_error_band_m = C.integral_error_band_m;
    if (C.integral_band_factor > 0.0) {
        ms_real dmax = 0.0;
        for (int j = 0; j < C.n; j++) if (desired[j] > dmax) dmax = desired[j];
        if (C.integral_band_factor * dmax > in.integral_error_band_m)
            in.integral_error_band_m = C.integral_band_factor * dmax;
    }
    in.integral_limit = C.integral_limit;
    in.formation_max_acceleration = C.formation_max_acceleration;
    in.formation_error_saturation_m = C.formation_error_saturation_m;
    in.min_estimated_distance = C.ekf.min_range_for_update;
    in.desired_distances = desired;
    in.desired_relative_altitudes = C.d == 3 ? alt : NULL;
    in.pairs = pe;
    in.avoidance = C.avoidance_on ? &av : NULL;
    in.raw_ranges = C.avoidance_on ? raw : NULL;
    in.close_counts = (C.avoidance_on && av.share_among_neighbours) ? counts : NULL;
    in.integral_state = integral;
    in.current_velocity = zero_v;
    ms_real out[3];
    int rc = ms_guidance_compute(&in, out);
    if (rc != MS_OK) {
        mu_plat_log("MS EVT ev=guidance_error rc=%d tau=%.3f", rc, tau);
        return;                      /* hold the previous command */
    }
    if (ff_ok) {
        out[0] += ff[0];
        out[1] += ff[1];
    }
    if (C.rotation_damping > 0.0) {
        /* pair estimates: r = p_j - p_me, v = v_j - v_me (canonical sign: j > me) */
        double d[MS_MAX_DRONES][2], u[MS_MAX_DRONES][2], c[2] = { 0, 0 }, vc[2] = { 0, 0 };
        for (int j = 0; j < C.n; j++) {
            const double s = j == C.me ? 0.0 : (j > C.me ? 1.0 : -1.0);
            for (int i = 0; i < 2; i++) {
                d[j][i] = s * (double)pe[j].r[i];
                u[j][i] = s * (double)pe[j].v[i];
                c[i] += d[j][i] / C.n;
                vc[i] += u[j][i] / C.n;
            }
        }
        double num = 0.0, den = 0.0;
        for (int j = 0; j < C.n; j++) {
            const double x = d[j][0] - c[0], y = d[j][1] - c[1];
            num += x * (u[j][1] - vc[1]) - y * (u[j][0] - vc[0]);
            den += x * x + y * y;
        }
        if (den > 1e-6) {
            const double w = num / den;
            /* my position relative to the centroid is -c; rotational velocity w z x (-c) */
            out[0] -= C.rotation_damping * (w * c[1]);
            out[1] -= C.rotation_damping * (-w * c[0]);
            rot_w = w;
        }
    }
    for (int i = 0; i < 3; i++) held_cmd[i] = out[i];
    if (C.d == 3 && C.vertical_consensus_rate > 0.0) {
        /* height error of me w.r.t. the others: estimated (p_j - p_me).z minus
           desired; positive = I am too low */
        double e = 0.0;
        int m = 0;
        for (int j = 0; j < C.n; j++) {
            if (j == C.me) continue;
            const double rz = j > C.me ? pe[j].r[2] : -pe[j].r[2];
            e += rz - alt[j];
            m++;
        }
        if (m > 0) {
            z_corr += C.vertical_consensus_rate * (e / m) / C.control_hz;
            const double lim = C.vertical_correction_limit_m;
            z_corr = z_corr > lim ? lim : (z_corr < -lim ? -lim : z_corr);
        }
    }
}

static void send_setpoint(double tau)
{
    double a[3] = { held_cmd[0], held_cmd[1], held_cmd[2] };
    const bool landing = tau >= C.land_s;
    const bool flying_formation = tau >= C.start_s && !landing;
    if (!flying_formation) {
        a[0] = a[1] = a[2] = 0.0;              /* take-off / hover: level, no x/y control */
    }
    if (C.dither_on && flying_formation) {
        ms_dither dz;
        ms_real ff[3];
        ms_dither_spread(&dz, C.n, C.dither_amplitude_m, C.dither_base_hz, C.dither_step_hz, 0, 0.0);
        ms_dither_feedforward(&dz, C.me, tau - C.start_s + TASK_PERIOD_MS * 5e-3, C.lag_tau_s, ff);
        for (int i = 0; i < 3; i++) a[i] += ff[i];
    }
    /* world -> body-yaw frame, then roll/pitch (Crazyflie legacy signs:
       negative pitch accelerates +x, negative roll accelerates +y) */
    const double yaw = (double)logGetFloat(id_yaw) * MS_PI / 180.0;
    const double bx = a[0] * cos(yaw) + a[1] * sin(yaw);
    const double by = -a[0] * sin(yaw) + a[1] * cos(yaw);
    double pitch = -atan2(bx, GRAVITY_MS2) * 180.0 / MS_PI;
    double roll = -atan2(by, GRAVITY_MS2) * 180.0 / MS_PI;
    const double lim = C.max_tilt_deg;
    pitch = pitch > lim ? lim : (pitch < -lim ? -lim : pitch);
    roll = roll > lim ? lim : (roll < -lim ? -lim : roll);
    setpoint_t sp;
    memset(&sp, 0, sizeof(sp));
    sp.mode.x = modeDisable;
    sp.mode.y = modeDisable;
    sp.mode.z = modeAbs;
    sp.mode.roll = modeAbs;
    sp.mode.pitch = modeAbs;
    sp.mode.yaw = modeAbs;
    /* altitude setpoint: nominal (+ 3-D consensus correction), slewed. A
       baro-only height estimate loses metres in fast climbs, so take-off ramps
       at z/takeoff_duration (at most the climb rate) and every later change
       (target switch, correction) at most at the climb rate. */
    ms_real zt_buf[MS_MAX_DRONES][3];
    const ms_real (*zt)[3] = active_targets(tau, zt_buf);
    double z_target = C.d == 3 ? C.z_hold + zt[C.me][2] - zt[0][2] : C.z_hold;
    if (flying_formation) z_target += z_corr;
    if (landing) z_target = 0.0;
    if (C.takeoff_s < 0.0) {
        z_cmd = z_target;                      /* external take-off */
    } else if (tau < C.takeoff_s) {
        z_cmd = 0.0;
    } else {
        double rate = C.takeoff_climb_rate_mps > 0.0 ? C.takeoff_climb_rate_mps : 1e9;
        if (!flying_formation && !landing && C.takeoff_duration_s > 0.0) {
            const double r = fabs(z_target) / C.takeoff_duration_s;
            if (r < rate) rate = r;
        }
        const double step = rate * TASK_PERIOD_MS * 1e-3;
        const double dz = z_target - z_cmd;
        z_cmd += dz > step ? step : (dz < -step ? -step : dz);
    }
    const double z_sp = z_cmd + z_frame;
    sp.position.z = (float)z_sp;
    sp.attitude.roll = (float)roll;
    sp.attitude.pitch = (float)pitch;
    sp.attitude.yaw = 0.0f;
    commanderSetSetpoint(&sp, COMMANDER_PRIORITY_EXTRX);
}

static void send_stop(void)
{
    setpoint_t sp;
    memset(&sp, 0, sizeof(sp));                /* legacy mode, zero thrust: motors off */
    commanderSetSetpoint(&sp, COMMANDER_PRIORITY_EXTRX);
}

void murmurAppSetSchedule(double takeoff_s, double start_s, double land_s)
{
    if (landed) return;
    taskENTER_CRITICAL();
    C.takeoff_s = takeoff_s;
    C.start_s = start_s;
    C.land_s = land_s;
    taskEXIT_CRITICAL();
}

double murmurAppSwarmTime(void)
{
    return have_cycle ? tau_now() : -1.0;
}

static void log_state(double tau)
{
    char line[400];
    int ll = 0;
    for (int k = 1; k < C.n && ll < (int)sizeof(line) - 40; k++) {
        ms_real p[3];
        ms_ekf_position_of(&est.control, k, p);   /* caller: mtx + control view */
        ll += MU_SNPRINTF(&line[ll], sizeof(line) - (size_t)ll, "%s%.3f,%.3f,%.3f", k > 1 ? ";" : "",
                       (double)p[0], (double)p[1], (double)p[2]);
    }
    mu_plat_log("MS KV tau=%.3f kv=%.3f,%.3f,%.3f zf=%.3f,%.3f,%.3f", tau, (double)logGetFloat(id_kvx), (double)logGetFloat(id_kvy), (double)logGetFloat(id_kvz), zf_z, zf_v, zf_b);
    mu_plat_log("MS EST tau=%.3f zest=%.3f zc=%.3f w=%.4f sup=%u thr=%.0f cyc=%ld closes=%lu rep=%lu smp=%lu rng=%lu caps=%lu rot_deg=%.2f a=%.3f,%.3f,%.3f r=%s",
                tau, (double)logGetFloat(id_z), z_corr, rot_w, (unsigned)logGetUint(id_sup), (double)logGetFloat(id_thr), (long)cyc, (unsigned long)closes, (unsigned long)reports_rx, (unsigned long)samples_rx,
                (unsigned long)ranges_rx, (unsigned long)est.shared.rotation_cap_activations,
                (double)ms_ekf_rotation_std_deg(&est.shared), (double)held_cmd[0], (double)held_cmd[1],
                (double)held_cmd[2], line);
    if (ext_on) mu_plat_log("MS EXT tau=%.3f late_r=%lu late_s=%lu pending=%d samples=%d", tau,
                            (unsigned long)ext_late_r, (unsigned long)ext_late_s, est.n_ranges, est.s_count);
}

/* ------------------------------------------------------------ task */

static void murmurAppTask(void *arg)
{
    (void)arg;
    id_ax = logGetVarId("stateEstimate", "ax");
    id_ay = logGetVarId("stateEstimate", "ay");
    id_az = logGetVarId("stateEstimate", "az");
    id_z = logGetVarId("stateEstimate", "z");
    id_asl = logGetVarId("baro", "asl");
    id_yaw = logGetVarId("stateEstimate", "yaw");
    id_sup = logGetVarId("supervisor", "info");
    id_thr = logGetVarId("stabilizer", "thrust");
    id_kvx = logGetVarId("kalman", "statePX");
    id_kvy = logGetVarId("kalman", "statePY");
    id_kvz = logGetVarId("kalman", "statePZ");
    id_bx = logGetVarId("acc", "x");
    id_by = logGetVarId("acc", "y");
    id_bz = logGetVarId("acc", "z");
    id_qx = logGetVarId("stateEstimate", "qx");
    id_qy = logGetVarId("stateEstimate", "qy");
    id_qz = logGetVarId("stateEstimate", "qz");
    id_qw = logGetVarId("stateEstimate", "qw");
    uint64_t last = usecTimestamp();
    double next_control = 0.0, next_log = 0.0;
    bool widened = false;
    bool slowed = false;
    if (C.kalman_baro_noise_m > 0.0) {
        /* GNSS-denied: the barometer is the only height reference */
        paramSetFloat(paramGetVarId("kalman", "mNBaro"), (float)C.kalman_baro_noise_m);
        /* x/y position and velocity are unobservable here and drift; the
           supervisor bounds would reset the whole estimate (attitude
           included) in the middle of a manoeuvre */
        paramSetFloat(paramGetVarId("kalman", "maxPos"), 0.0f);
        paramSetFloat(paramGetVarId("kalman", "maxVel"), 0.0f);
    }
    while (!lazy_init()) vTaskDelay(M2T(5));
    TickType_t wake = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&wake, M2T(TASK_PERIOD_MS));
        const uint64_t now = usecTimestamp();
        const double dt = (double)(now - last) * 1e-6;
        last = now;
        double ax, ay, az;
        if (C.estimator == 1) {
            /* world-frame acceleration = R(q) * specific force - g */
            const double bx = logGetFloat(id_bx), by = logGetFloat(id_by), bz = logGetFloat(id_bz);
            const double qx = logGetFloat(id_qx), qy = logGetFloat(id_qy), qz = logGetFloat(id_qz), qw = logGetFloat(id_qw);
            ax = ((1 - 2 * (qy * qy + qz * qz)) * bx + 2 * (qx * qy - qw * qz) * by + 2 * (qx * qz + qw * qy) * bz) * GRAVITY_MS2;
            ay = (2 * (qx * qy + qw * qz) * bx + (1 - 2 * (qx * qx + qz * qz)) * by + 2 * (qy * qz - qw * qx) * bz) * GRAVITY_MS2;
            az = ((2 * (qx * qz - qw * qy) * bx + 2 * (qy * qz + qw * qx) * by + (1 - 2 * (qx * qx + qy * qy)) * bz) - 1.0) * GRAVITY_MS2;
        } else {
            ax = (double)logGetFloat(id_ax) * GRAVITY_MS2;
            ay = (double)logGetFloat(id_ay) * GRAVITY_MS2;
            az = (double)logGetFloat(id_az) * GRAVITY_MS2;
        }
        /* R2 barometer: the raw pressure altitude. The Kalman height carries a
           per-drone offset (its baro reference is one noisy sample taken at the
           reset), which would pass into the swarm's baro differences. */
        const double z = (double)logGetFloat(id_asl);
        if (C.estimator == 1 && C.comp_height_filter && dt > 0.0 && dt < 0.1) {
            if (!zf_on && z != 0.0 && ++zf_tick > 50u) {
                zf_on = true;            /* first valid barometer samples */
                zf_ref = z;
                zf_z = zf_v = zf_b = 0.0;
                zf_tick = 0;
            }
        }
        if (zf_on && dt > 0.0 && dt < 0.1) {
            const double w = C.comp_height_omega;
            const double a = az - zf_b;
            zf_z += zf_v * dt + 0.5 * a * dt * dt;
            zf_v += a * dt;
            const double e = (z - zf_ref) - zf_z;
            zf_z += 3.0 * w * e * dt;
            zf_v += 3.0 * w * w * e * dt;
            zf_b -= w * w * w * e * dt;
            if (zf_tof && ++zf_tick % 5u == 0u) {
                tofMeasurement_t tof;
                tof.timestamp = xTaskGetTickCount();
                tof.distance = (float)(zf_z > 0.0 ? zf_z : 0.0);
                tof.stdDev = 0.02f;
                estimatorEnqueueTOF(&tof);
            }
        }
        taskENTER_CRITICAL();
        acc_sum[0] += ax * dt;
        acc_sum[1] += ay * dt;
        acc_sum[2] += az * dt;
        acc_time += dt;
        baro_sum += z * dt;
        baro_time += dt;
        taskEXIT_CRITICAL();
        if (!have_cycle) continue;
        const double tau = tau_now();
        if (ext_on) ext_close(tau);
        if (C.takeoff_s >= 0.0 && !reset_done && tau >= C.takeoff_s - 0.2) {
            /* on the ground: zero the estimator (its height drifts without a position source) */
            paramSetInt(paramGetVarId("kalman", "resetEstimation"), 1);
            if (C.estimator == 1) {
                paramSetInt(paramGetVarId("stabilizer", "estimator"), 1 /* StateEstimatorTypeComplementary */);
                z_frame = (double)logGetFloat(id_asl);
                paramSetFloat(paramGetVarId("posEstAlt", "estAlphaAsl"), (float)C.comp_alpha_asl);
                if (C.comp_height_filter && zf_on) {
                    /* heights from here on: own filter, zero at the take-off point */
                    zf_ref = (double)logGetFloat(id_asl);   /* on the ground: zero here */
                    zf_z = 0.0;
                    zf_v = 0.0;
                    zf_tof = true;
                    z_frame = 0.0;
                    paramSetFloat(paramGetVarId("posEstAlt", "estAlphaZr"), 0.5f);
                }
                mu_plat_log("MS EVT ev=estimator_complementary tau=%.3f z_frame=%.3f", tau, z_frame);
            }
            reset_done = true;
        }
        if (landed) {
            send_stop();
            continue;
        }
        if (tau >= C.land_s && (reset_done || C.takeoff_s < 0.0)) {
            send_setpoint(tau);                /* level, altitude ramp down */
            if (z_cmd <= 0.05) {
                landed = true;
                mu_plat_log("MS EVT ev=landed tau=%.3f", tau);
            }
            continue;
        }
        if (C.takeoff_s >= 0.0 && tau >= C.takeoff_s && tau < C.start_s) {
            send_setpoint(tau);                /* own GNSS-denied take-off and hover */
        }
        if (tau >= C.start_s) {
            if (!started) {
                started = true;
                mu_plat_log("MS EVT ev=start tau=%.3f", tau);
                next_control = tau;
            }
            if (!slowed && C.estimator == 1) {
                slowed = true;
                paramSetFloat(paramGetVarId("sensfusion6", "kp"), (float)C.comp_two_kp);
                paramSetFloat(paramGetVarId("sensfusion6", "ki"), (float)C.comp_two_ki);
                mu_plat_log("MS EVT ev=mahony_slow tau=%.3f twoKp=%.4f twoKi=%.5f", tau, C.comp_two_kp, C.comp_two_ki);
            }
            if (!widened && C.tilt_widen_at_s >= 0.0 && tau >= C.start_s + C.tilt_widen_at_s) {
                widened = true;
                const ms_real std = GRAVITY_MS2 * C.tilt_widen_deg * MS_PI / 180.0;
                xSemaphoreTake(mtx, portMAX_DELAY);
                const int r1 = ms_ekf_retune_tilt(&est.shared, std, C.tilt_widen_tau_s);
                const int r2 = ms_ekf_retune_tilt(&est.control, std, C.tilt_widen_tau_s);
                xSemaphoreGive(mtx);
                mu_plat_log("MS EVT ev=tilt_widen tau=%.3f rc=%d,%d", tau, r1, r2);
            }
            if (C.test_acc_on) {
                const bool on = tau < C.start_s + C.test_acc_duration_s;
                for (int i = 0; i < 3; i++) held_cmd[i] = on ? C.test_acc[i] : 0.0;
            } else if (tau >= next_control) {
                compute_guidance(tau);
                next_control += 1.0 / C.control_hz;
            }
            send_setpoint(tau);
        }
        if (tau >= next_log) {
            xSemaphoreTake(mtx, portMAX_DELAY);
            control_view_begin(tau);
            log_state(tau);
            control_view_end();
            xSemaphoreGive(mtx);
            next_log = tau + C.log_period_s;
        }
    }
}

/* Runs in the app task once the ranging core has its schedule (mu_init). */
static bool lazy_init(void)
{
    if (!ext_on && mu_cycle_us() <= 0.0) return false;
    ms_real pos[MS_MAX_DRONES][3];
    for (int k = 0; k < C.n; k++)
        for (int a = 0; a < 3; a++) pos[k][a] = C.targets[k][a];
    if (C.takeoff_s >= 0.0)
        /* Own take-off: every drone starts on the ground, i.e. at the same
         * height. Initialising the relative heights at the target layers
         * (up to 2.4 m off) made the take-off corrections leak into a
         * rotation rate of the estimate frame (CrazySim layers:6, up to
         * 7 deg/s, unobservable in hover) that later diverged. */
        for (int k = 0; k < C.n; k++) pos[k][2] = 0.0;
    int rc = ms_ekf_init(&est.shared, &C.ekf, C.n, C.d, (const ms_real(*)[3])pos, NULL);
    if (rc != MS_OK) {
        mu_plat_log("MS EVT ev=init_error rc=%d", rc);
        vTaskSuspend(NULL);
    }
    ms_cycle_init(&est, &est.shared);       /* in place */
    for (int j = 0; j < MS_MAX_DRONES; j++) raw_tau[j] = -1e9;
    if (ext_on) {
        /* windows of window_s: window c ends at (c + 1) window_s */
        t_cyc_s = ext.window_s;
        close_offset_s = ext.window_s;
        cyc = next_close = (int32_t)floor(tau_now() / t_cyc_s);
        have_cycle = true;
    } else {
        t_cyc_s = mu_cycle_us() * 1e-6;
        close_offset_s = mu_report_build_offset_us(1) * 1e-6;
    }
    mu_plat_log("MS INIT n=%d me=%d d=%d Tcyc=%.6f size=%d start=%.2f switch=%.2f",
                C.n, C.me, C.d, t_cyc_s, est.shared.size, (double)C.start_s, (double)C.switch_s);
    if (ext_on) mu_plat_log("MS EVT ev=external_source window=%.4f lag=%.4f", ext.window_s, ext.close_lag_s);
    ready = true;
    return true;
}

void murmurAppInit(const murmur_app_config_t *cfg)
{
    C = *cfg;
    mtx = xSemaphoreCreateMutex();
    xTaskCreate(murmurAppTask, "MSAPP", 8 * configMINIMAL_STACK_SIZE, NULL, 2, NULL);
}
