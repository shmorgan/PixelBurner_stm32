// pixel.h - driving the WS2811/WS2812 pixel strip (see pixel.c)
#ifndef PIXEL_H
#define PIXEL_H

#include <stdint.h>

// The steps of the startup light sequence, shown on pixel 1:
// yellow (no IP) -> green 1 s -> black 1 s -> follow sACN
enum { PIXEL_WAIT_IP, PIXEL_GREEN, PIXEL_BLACK, PIXEL_LIVE };

// Set up the timer and DMA on the pin chosen in the settings,
// and blank the strip.
void pixel_init(void);

// Store one pixel's color. Nothing is sent until pixel_show().
void pixel_set(uint32_t n, uint8_t r, uint8_t g, uint8_t b);

// Ask for the stored colors to be sent to the strip. Returns at
// once: the DMA hardware does the sending in the background.
void pixel_show(void);

// Housekeeping, called on every pass of the main loop. Notices
// when a transfer finished and starts the next one if waiting.
void pixel_task(void);

// Show a status color on pixel 1 with all the others off
void pixel_status(uint8_t r, uint8_t g, uint8_t b);

// Advance the startup light sequence (never blocks)
void pixel_startup_task(const uint8_t *ip, uint32_t now_ms);

// Which step of the startup sequence we are on (PIXEL_...)
int pixel_state(void);

// The list of pins that can drive a strip, for the settings page
uint32_t    pixel_pin_count(void);
const char *pixel_pin_name(uint32_t index);

#endif
