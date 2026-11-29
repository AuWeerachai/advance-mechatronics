#ifndef FAN_CONTROL_H
#define FAN_CONTROL_H

#include <stdint.h>

// Apply the hand-distance command, capped by the available air percentage.
uint32_t updateFanFromHand(uint32_t handDistance, uint32_t airLevel);

#endif
