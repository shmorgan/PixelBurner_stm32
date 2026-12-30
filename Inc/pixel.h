// pixel.h - driving the WS2811/WS2812 pixel strips (see pixel.c)
#ifndef PIXEL_H
#define PIXEL_H

#include <stdint.h>
#include "config.h"

// The steps of the startup light sequence, shown on pixel 1 of
// every strip: yellow (no IP) -> green 1 s -> black 1 s -> sACN
enum { PIXEL_WAIT_IP, PIXEL_GREEN, PIXEL_BLACK, PIXEL_LIVE };

// THE PICTURE: the color every pixel should have, as 3 bytes per
// pixel in the order red, green, blue. One row per output.
// Anyone may write here (sacn.c copies packet data straight in);
// nothing reaches the strip until pixel_show() is called.
extern uint8_t pixel_levels[NUM_OUTPUTS][MAX_PIXELS * 3];

// How many times a second each strip is being refreshed,
// measured over the last 2 seconds
extern uint32_t pixel_fps[NUM_OUTPUTS];

// ---------- Counters for the web page's Stats tab ----------
// How many times each strip has been sent its picture
extern uint32_t pixel_sent[NUM_OUTPUTS];
// How many requests to show a picture were merged into a later
// one, because the strip was still busy with the frame before.
// The strip still ends up with the newest picture; the ones in
// between are skipped. A number that keeps climbing says that
// data arrives faster than the strip can be refreshed. That is
// normal for a strip of several universes without sync: their
// packets arrive in a burst, and each one asks for a refresh.
extern uint32_t pixel_merged[NUM_OUTPUTS];
// How many transfers had to be given up (a timer or DMA fault)
extern uint32_t pixel_faults[NUM_OUTPUTS];

// Set those three counters back to 0
void pixel_stats_reset(void);

// One-time setup of the timer and DMA, then pixel_apply()
void pixel_init(void);

// Match the outputs to the settings in cfg: pins and pixel counts.
// Called at startup, and again whenever the settings change.
void pixel_apply(void);

// Store one pixel's color in the picture.
// out = 0 for output 1, 1 for output 2. n = 0 for the first pixel.
void pixel_set(uint32_t out, uint32_t n, uint8_t r, uint8_t g, uint8_t b);

// Ask for an output's picture to be sent to its strip. Returns at
// once: the DMA hardware does the sending in the background.
void pixel_show(uint32_t out);

// Make every pixel of one output black
void pixel_clear(uint32_t out);

// Housekeeping, called on every pass of the main loop. Notices
// when a transfer finished and starts the next one if waiting.
void pixel_task(void);

// Show a status color on pixel 1 of every strip, the rest off
void pixel_status(uint8_t r, uint8_t g, uint8_t b);

// Advance the startup light sequence (never blocks)
void pixel_startup_task(const uint8_t *ip, uint32_t now_ms);

// Which step of the startup sequence we are on (PIXEL_...)
int pixel_state(void);

// The list of pins that can drive a strip, for the settings page
uint32_t    pixel_pin_count(void);
const char *pixel_pin_name(uint32_t index);
// Which Timer 3 channel (1 to 4) a pin belongs to. Two outputs
// cannot share a channel.
uint32_t    pixel_pin_channel(uint32_t index);

// The list of color orders (GRB, RGB ...), for the settings page.
// The order says which color a strip expects first on its wire.
uint32_t    pixel_order_count(void);
const char *pixel_order_name(uint32_t index);

#endif
