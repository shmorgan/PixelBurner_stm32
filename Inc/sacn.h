// sacn.h - receiving sACN (E1.31) lighting data (see sacn.c)
#ifndef SACN_H
#define SACN_H

#include <stdint.h>
#include "config.h"

// sACN packets received for each output since start
extern uint32_t sacn_count[NUM_OUTPUTS];
// 1 while an output's pixels are following sACN data
extern uint8_t  sacn_active[NUM_OUTPUTS];

// ---------- Synchronization (see "SYNC" in sacn.c) ----------
// The sync universe named in each output's newest data.
// 0 = none: the data is shown as soon as it arrives.
extern uint16_t sacn_sync_universe[NUM_OUTPUTS];
// 1 while data that names a sync universe is arriving
extern uint8_t  sacn_sync_data[NUM_OUTPUTS];
// 1 while sync packets for that universe are arriving
extern uint8_t  sacn_sync_packets[NUM_OUTPUTS];
// Sync packets acted on for each output since start
extern uint32_t sacn_sync_count[NUM_OUTPUTS];

// ---------- Counters for the web page's Stats tab ----------

// Room for the name a sender gives itself in every packet (up to
// 63 characters and the 0 byte that ends the text)
#define SACN_NAME_MAX  64

// What we know about ONE universe of one output
typedef struct {
    uint32_t packets;       // data packets used
    uint32_t rate;          // packets per second, over the last 2 s
    // Packets that never arrived. Senders number their packets
    // (see "SEQUENCE NUMBERS" in sacn.c), so a jump in the numbers
    // shows how many went missing on the way here.
    uint32_t lost;
    // Packets that arrived late (after a newer one) or twice
    uint32_t out_of_order;
    uint32_t last_ms;       // when the newest packet arrived
    uint32_t rate_base;     // "packets" when the rate was last worked out
    uint8_t  source[4];     // IP address the newest packet came from
    uint8_t  priority;      // the sender's priority, 0 to 200
    uint8_t  seq;           // sequence number of the newest packet
    uint8_t  seen;          // 1 once a packet has arrived (seq is valid)
    char     name[SACN_NAME_MAX];   // the sender's name for itself
} sacn_universe_t;

// Everything sacn.c counts beyond sacn_count and sacn_sync_count
// above. All of it starts again from 0 when the counters are reset.
typedef struct {
    // Every sACN packet that reached the board, wanted or not
    uint32_t packets;
    // Good packets for universes that no output uses. Many of
    // these mean the network is sending us traffic we never asked
    // for, which costs time (see the doc, section 10).
    uint32_t other;
    // Packets we do not act on: previews, "stream ended" notices,
    // senders' lists of universes, special start codes, cut short
    uint32_t ignored;
    // Per output: packets used per second, over the last 2 s
    uint32_t rate[NUM_OUTPUTS];
    // Per output: how often the data stopped for 2 s (strip went dark)
    uint32_t timeouts[NUM_OUTPUTS];
    // Per output: how often the sync packets stopped for 2.5 s
    uint32_t sync_timeouts[NUM_OUTPUTS];
    // One entry per universe of each output: entry 0 is the
    // output's first universe, entry 1 the next, and so on
    sacn_universe_t universe[NUM_OUTPUTS][MAX_OUT_UNIVERSES];
} sacn_stats_t;

extern sacn_stats_t sacn_stats;

// Set all sACN counters back to 0
void sacn_stats_reset(void);

// The settings have just changed (cfg is new, old is what it was):
// forget what was counted for universes an output no longer uses
void sacn_apply(const config_t *old);

// The multicast IP address senders use for a universe
void sacn_group(uint32_t universe, uint8_t *group);

// Look at a received UDP frame. If it is sACN data for a universe
// that one of the outputs uses, or a sync packet for one of them,
// act on it. Returns 1 if the frame was sACN for us.
int sacn_handle(const uint8_t *f, uint32_t len);

// Housekeeping, called on every pass of the main loop: the
// data-loss and sync timeouts of each output.
void sacn_task(uint32_t now_ms);

#endif
