/**
 * @file  murmur_swarm_env.h
 * @brief Swarm app configuration from the environment (SITL), see murmur_swarm_env.c.
 */
#ifndef MURMUR_SWARM_ENV_H
#define MURMUR_SWARM_ENV_H

#include "murmur_app.h"

/** Defaults + MURMUR_* environment; me from the CrazySim port. 0 = ok, -1 = no valid targets. */
int murmurSwarmSitlConfig(murmur_app_config_t *cfg);

#endif
