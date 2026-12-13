#ifndef MURMUR_LOCO_H
#define MURMUR_LOCO_H
#include <stdbool.h>
#include "mu_config.h"
/** Start the ranging core on the Loco deck (after the deck driver init). */
bool murmurLocoStart(const mu_config_t *config);
#endif
