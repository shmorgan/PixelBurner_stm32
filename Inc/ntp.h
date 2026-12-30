// ntp.h - the real-time clock, time zones, and the NTP time client
// (see ntp.c)
#ifndef NTP_H
#define NTP_H

#include <stdint.h>

// A calendar date and time of day (local time)
typedef struct {
    uint16_t year;                  // such as 2026
    uint8_t  month, day;            // 1-12, 1-31
    uint8_t  hour, min, sec;        // 0-23, 0-59, 0-59
    uint8_t  dst;                   // 1 = daylight saving time is on
    int16_t  offset;                // minutes ahead of UTC right now
} clock_time_t;

// Uptime (seconds) of the last good NTP answer, 0 = none yet
extern uint32_t ntp_sync_sec;
// Which time server gave that answer: 0 = the first, 1 = the backup
extern uint8_t  ntp_source;

// Switch on the 32.768 kHz crystal that the clock counts from
void ntp_init(void);

// Ask the time servers again soon (call when we get an address,
// or when the time server settings change)
void ntp_restart(void);

// Called once a second: looks up names, sends requests, retries,
// and moves on to the backup server as needed
void ntp_tick(uint32_t now_sec);

// Handle a UDP packet that arrived on the NTP port (123)
void ntp_handle(const uint8_t *src_ip, uint32_t src_port,
                const uint8_t *d, uint32_t dlen);

// Read the clock as local time, in the time zone from the
// settings, daylight saving included. Returns 1 and fills *t if
// the time is known.
int clock_now(clock_time_t *t);

// 1 once the crystal is running and the clock is counting
int clock_running(void);

// The list of time zones, for the settings page
uint32_t    clock_zone_count(void);
const char *clock_zone_name(uint32_t index);

#endif
