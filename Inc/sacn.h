// sacn.h - receiving sACN (E1.31) lighting data (see sacn.c)
#ifndef SACN_H
#define SACN_H

#include <stdint.h>
#include "config.h"

// The sACN universe we listen to
#define SACN_UNIVERSE  1

// Matching sACN packets received since start
extern uint32_t sacn_count;
// Pixel updates per second, measured over the last 2 seconds
extern uint32_t sacn_fps;
// 1 while the pixels are following sACN data
extern uint8_t  sacn_active;
// The last channel values received (3 per pixel: R, G, B)
extern uint8_t  sacn_channels[MAX_PIXELS * 3];

// The multicast IP address senders use for our universe
void sacn_group(uint8_t *group);

// Look at a received UDP frame. If it is sACN for our universe,
// update the pixels. Returns 1 if the frame was sACN for us.
int sacn_handle(const uint8_t *f, uint32_t len);

// Housekeeping, called on every pass of the main loop: the
// data-loss timeout and the updates-per-second measurement.
void sacn_task(uint32_t now_ms);

#endif
