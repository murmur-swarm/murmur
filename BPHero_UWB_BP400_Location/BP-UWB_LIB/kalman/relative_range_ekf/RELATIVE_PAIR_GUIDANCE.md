# Relative-pair guidance integration

The guidance module is split from the relative-range EKF:

- `relative_range_ekf.c` owns filter state, prediction, update, and timestamps.
- `relative_pair_guidance.c` is a stateless acceleration calculation.
- `relative_pair_guidance_runtime.c` optionally tracks active peers and whether
  fresh acceleration and range information is available for controller use.

The application owns every buffer. None of these modules allocate memory.
A local node normally allocates `node_count - 1` peer entries.

## Firmware data flow

The application calls the EKF directly and publishes its estimate to the
guidance runtime:

```c
RelativeRangeEKFStatus_t ekf_status;
RelativeRangeEKFEstimate_t estimate;

ekf_status = RelativeRangeEKF_Predict(
    &filter,
    timestamp,
    relative_acceleration_xy);
if (ekf_status == RELATIVE_RANGE_EKF_STATUS_OK)
{
    RelativeRangeEKF_GetEstimate(&filter, &estimate);
    (void)RelativePairGuidanceRuntime_PublishEstimate(
        &guidance_runtime,
        peer_slot,
        &estimate,
        RELATIVE_PAIR_GUIDANCE_MEASUREMENT_ACCELERATION);
}

ekf_status = RelativeRangeEKF_Update(
    &filter,
    measured_distance,
    1u,
    timestamp);
if (ekf_status == RELATIVE_RANGE_EKF_STATUS_OK)
{
    RelativeRangeEKF_GetEstimate(&filter, &estimate);
    (void)RelativePairGuidanceRuntime_PublishEstimate(
        &guidance_runtime,
        peer_slot,
        &estimate,
        RELATIVE_PAIR_GUIDANCE_MEASUREMENT_RANGE);
}

if (RelativePairGuidanceRuntime_IsReady(&guidance_runtime))
{
    (void)RelativePairGuidanceRuntime_Compute(
        &guidance_runtime,
        control_dt,
        speed_coef,
        current_velocity,
        desired_acceleration);
}
```

An estimate received over communication uses the same publish API. The
application chooses the appropriate measurement flags; guidance does not
encode a filter-ownership or transport policy.

Before publishing an estimate, the application must reject distances at or
below the EKF's configured `min_range_for_update`. The stateless guidance core
only enforces that an estimated distance is finite and greater than zero; it
does not own or apply the EKF-specific minimum-range policy.

Changing a peer's active state clears its readiness. A successful computation
consumes readiness for active peers. A failed computation preserves it.
When no peers are active, `RelativePairGuidanceRuntime_IsReady` intentionally
returns ready and `RelativePairGuidanceRuntime_Compute` returns the acceleration
that requests zero velocity.

The low-level guidance API accepts any finite `speed_coef`, including negative
values. The simulator applies the narrower configuration policy that
`runtime.speed_coef` must be finite and greater than zero.
