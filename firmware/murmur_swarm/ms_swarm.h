/**
 * @file    ms_swarm.h
 * @brief   Glue between one swarm EKF copy, the dither and the guidance law
 *          (what the engine / ladder harness does in Python).
 */
#ifndef MS_SWARM_H
#define MS_SWARM_H

#include "ms_dither.h"
#include "ms_ekf.h"
#include "ms_guidance.h"

/**
 * Pair estimates of drone @p me from its own copy, indexed by the other
 * drone, canonical frame, minus the known dither (SwarmPairView with
 * reference_offset). @p dither may be NULL.
 */
void ms_swarm_pair_estimates(const ms_ekf *ekf, int me, const ms_dither *dither, ms_real t,
                             ms_pair_estimate out[MS_MAX_DRONES]);

#endif
