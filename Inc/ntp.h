// ntp.h - the real-time clock and the NTP time client (see ntp.c)
#ifndef NTP_H
#define NTP_H

#include <stdint.h>

// A calendar date and time of day (local time)
typedef struct {
    uint16_t year;                  // such as 2026
    uint8_t  month, day;            // 1-12, 1-31
    uint8_t  hour, min, sec;        // 0-23, 0-59, 0-59
} clock_time_t;

// Uptime (seconds) of the last good NTP answer, 0 = none yet
extern uint32_t ntp_sync_sec;

// Switch on the 32.768 kHz crystal that the clock counts from
void ntp_init(void);

// Ask the time server again soon (call when we get an address)
void ntp_restart(void);

// Called once a second: sends requests and retries as needed
void ntp_tick(uint32_t now_sec);

// Handle a UDP packet that arrived on the NTP port (123)
void ntp_handle(const uint8_t *src_ip, uint32_t src_port,
                const uint8_t *d, uint32_t dlen);

// Read the clock. Returns 1 and fills *t if the time is known.
int clock_now(clock_time_t *t);

// 1 once the crystal is running and the clock is counting
int clock_running(void);

#endif
