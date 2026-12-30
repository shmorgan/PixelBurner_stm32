// sacn.c - receiving sACN (E1.31) lighting data
//
// sACN is DMX lighting data carried in UDP packets on port 5568.
// A lighting desk or program sends one packet per "universe"
// (a block of up to 512 channels) around 40 times a second.
// Every pixel uses 3 channels: red, green, blue. So channels
// 1-3 are pixel 1, channels 4-6 are pixel 2, and so on. One
// universe has room for 170 pixels.
//
// PACKET LAYOUT (byte offsets from the start of the UDP data)
//   4   "ASC-E1.17" identifier, 12 bytes
//   18  root vector, 4 bytes        (4 = data packet)
//   40  framing vector, 4 bytes     (2 = DMX data)
//   112 options                     (preview / stream ended)
//   113 universe number, 2 bytes
//   117 DMP vector                  (2 = set property)
//   123 value count, 2 bytes        (start code + channels)
//   125 DMX start code              (0 = ordinary levels)
//   126 channel 1, then 2, 3, ...

#include "board.h"
#include "config.h"
#include "net.h"
#include "pixel.h"
#include "sacn.h"

// Data-loss timeout: how long without sACN before going dark
#define SACN_TIMEOUT_MS  2000

// ---------- Facts shown on the web page and console ----------
uint32_t sacn_count;             // matching sACN packets
uint32_t sacn_fps;               // pixel updates per second
uint8_t  sacn_active;            // 1 while pixels follow sACN
uint8_t  sacn_channels[MAX_PIXELS * 3];  // last values received

// Set by sacn_handle() each time a good packet arrives.
// sacn_task() reads it and restarts the timeout.
static uint8_t sacn_fresh;

/*
 * Work out the multicast address for our universe. Senders that
 * use multicast send universe N to 239.255.(N high).(N low).
 * main.c uses this to tell network switches we want that group.
 *
 * Inputs : group - 4 bytes to fill in
 */
void sacn_group(uint8_t *group)
{
    group[0] = 239;
    group[1] = 255;
    group[2] = SACN_UNIVERSE >> 8;
    group[3] = SACN_UNIVERSE & 255;
}

/*
 * Check that a frame is an sACN data packet for our universe.
 *
 * Inputs : f     - received frame
 *          len   - its length
 *          count - set to the number of channels in the packet
 * Returns: pointer to DMX channel 1, or 0 if not for us
 */
static const uint8_t *sacn_parse(const uint8_t *f, uint32_t len,
                                 uint32_t *count)
{
    // Identifier every E1.31 packet carries (padded with zeros)
    static const char id[12] = "ASC-E1.17";

    if (len < 42 || be16(f + 12) != 0x0800) return 0;   // IPv4
    if (f[23] != 17) return 0;                          // UDP
    // IP header length varies; find where UDP starts
    uint32_t udp = 14 + (f[14] & 0x0F) * 4;
    // Long enough to hold all the headers before channel 1?
    if (len < udp + 8 + 126) return 0;
    if (be16(f + udp + 2) != 5568) return 0;            // sACN port

    const uint8_t *p = f + udp + 8;                     // E1.31
    // Compare all 12 identifier bytes
    for (int i = 0; i < 12; i++)
        if (p[4 + i] != (uint8_t)id[i]) return 0;
    if (be16(p + 20) != 4) return 0;                    // data packet
    if (be16(p + 42) != 2) return 0;                    // DMX framing
    if (p[112] & 0xC0) return 0;                        // preview/end
    if (be16(p + 113) != SACN_UNIVERSE) return 0;
    if (p[117] != 2) return 0;                          // set property
    if (p[125] != 0) return 0;                          // start code

    // The count includes the start code, so channels = count - 1
    uint32_t n = be16(p + 123);
    if (n < 1) return 0;
    n -= 1;
    // The packet must really contain as many channels as it says
    if (len < udp + 8 + 126 + n) return 0;
    *count = n;
    // DMX channel 1 is 126 bytes into the sACN data
    return p + 126;
}

/*
 * Look at a received UDP frame. If it is sACN for our universe,
 * copy the levels to the pixels and ask for them to be shown.
 *
 * Inputs : f   - the frame
 *          len - its length
 * Returns: 1 if the frame was sACN for us, 0 if something else
 */
int sacn_handle(const uint8_t *f, uint32_t len)
{
    uint32_t n;
    const uint8_t *ch = sacn_parse(f, len, &n);
    if (!ch) return 0;
    // Ignored while the startup colors own the pixels
    if (pixel_state() != PIXEL_LIVE) return 1;

    DEBUG_HIGH();                         // packet work starts
    // Count packets that drive the pixels
    sacn_count++;
    // Tell sacn_task() that data is still arriving
    sacn_fresh = 1;

    // We need 3 channels per pixel. A sender may give fewer
    // (the rest stay black) or more (the extra are ignored).
    uint32_t want = cfg.num_pixels * 3;
    if (n > want) n = want;
    // Keep a copy for the web page and console
    memcpy(sacn_channels, ch, n);
    memset(sacn_channels + n, 0, sizeof sacn_channels - n);

    // Channels 1-3 = pixel 1, 4-6 = pixel 2, 7-9 = pixel 3 ...
    for (uint32_t i = 0; i < cfg.num_pixels; i++)
        pixel_set(i, sacn_channels[3 * i], sacn_channels[3 * i + 1],
                  sacn_channels[3 * i + 2]);
    // Update the strip (returns at once, the DMA does the work)
    pixel_show();
    DEBUG_LOW();                          // packet work done
    return 1;
}

/*
 * Housekeeping, called on every pass of the main loop.
 *
 * Inputs : now_ms - current time in milliseconds
 */
void sacn_task(uint32_t now_ms)
{
    // When the last packet arrived
    static uint32_t last_sacn_ms;
    // For the rate: when we last measured, and the count then
    static uint32_t rate_ms, rate_count;

    // ----- updates per second, measured every 2 seconds -----
    if (now_ms - rate_ms >= 2000) {
        sacn_fps = (sacn_count - rate_count) * 1000 / (now_ms - rate_ms);
        rate_count = sacn_count;
        rate_ms = now_ms;
    }

    // ----- sACN data-loss timeout -----
    if (pixel_state() != PIXEL_LIVE) {
        // Startup colors own the pixels: nothing to time out
        sacn_active = 0;
        sacn_fresh = 0;
    } else if (sacn_fresh) {
        // A packet arrived: restart the 2 second countdown
        sacn_fresh = 0;
        sacn_active = 1;
        last_sacn_ms = now_ms;
    } else if (sacn_active && now_ms - last_sacn_ms >= SACN_TIMEOUT_MS) {
        // Nothing for 2 seconds: all pixels to black
        sacn_active = 0;
        pixel_status(0, 0, 0);
        memset(sacn_channels, 0, sizeof sacn_channels);
        print("sACN lost, pixels cleared\r\n");
    }
}
