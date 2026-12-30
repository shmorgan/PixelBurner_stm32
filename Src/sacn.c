// sacn.c - receiving sACN (E1.31) lighting data
//
// sACN is DMX lighting data carried in UDP packets on port 5568.
// A lighting desk or program sends one packet per "universe"
// (a block of up to 512 channels) around 40 times a second.
// Every pixel uses 3 channels: red, green, blue. So channels
// 1-3 are pixel 1, channels 4-6 are pixel 2, and so on. One
// universe has room for 170 pixels (510 channels; the last two
// channels are not used, so that no pixel is split in half).
//
// LONG STRIPS: SEVERAL UNIVERSES IN A ROW
//   A strip longer than 170 pixels simply carries on in the next
//   universe. Each output has a FIRST universe in the settings and
//   uses as many as it needs after it. For an output that starts
//   at universe 10 with 400 pixels:
//
//       universe 10 -> pixels   1 to 170
//       universe 11 -> pixels 171 to 340
//       universe 12 -> pixels 341 to 400   (60 pixels, 180 channels)
//
//   1000 pixels, the most one output can have, need 6 universes.
//   This is the usual convention, so in the sending program you
//   only set the start universe and the pixel count.
//
// SYNC: SHOWING SEVERAL UNIVERSES AT THE SAME MOMENT
//   The universes of one picture arrive one after another. If each
//   were shown as it came in, a long strip (or two strips, or two
//   boards) would for a moment show part of the new picture next
//   to part of the old one. On fast-moving effects that is visible
//   as "tearing".
//
//   E1.31 has a cure, and nothing needs setting up here for it:
//   the sender switches it on. Each data packet can name a "sync
//   universe". That means: do not show this yet, keep it ready.
//   When all the universes are out, the sender sends one tiny
//   "sync packet" to the sync universe, and everybody shows their
//   waiting data at that moment.
//
//       data, universe 10, sync universe 99  -> kept ready
//       data, universe 11, sync universe 99  -> kept ready
//       data, universe 12, sync universe 99  -> kept ready
//       sync packet for universe 99          -> all shown together
//
//   The data waits in a second copy of the picture, called
//   "staged" below. What each output does with arriving data:
//
//     no sync universe named (0)          show at once
//     sync universe named, but no sync
//       packet has ever come for it       show at once
//     sync packets are arriving           keep ready, show on sync
//     sync packets stopped (2.5 s):
//       the data's "force" option is 0    keep waiting (frozen)
//       the data's "force" option is 1    show at once again
//
//   Simplifications: the sync universe is remembered per output
//   (from its newest data packet), not per universe. And as with
//   data, we do not check which sender a sync packet came from.
//
// SEQUENCE NUMBERS: SPOTTING LOST PACKETS
//   UDP packets can get lost on the way, and nobody is told. But a
//   sender numbers the packets of each universe: 0, 1, 2 ... 255,
//   then 0 again. So we remember the number of the newest packet
//   of each universe and compare the next one with it:
//
//     one more than before        all is well
//     several more than before    the packets in between never
//                                 arrived: counted as "lost"
//     the same, or up to 19 less  an old packet turned up late, or
//                                 twice: counted as "out of order"
//     further back than that      the sender has started again
//
//   (The limit of 19 is the one E1.31 lays down.) The two counts
//   are for the web page's Stats tab; nothing else depends on
//   them, and a late packet is still shown like any other. They
//   only make sense with one sender per universe: two senders
//   number their packets separately.
//
// PACKET LAYOUT (byte offsets from the start of the UDP data)
//   Every packet:
//   4   "ASC-E1.17" identifier, 12 bytes
//   18  root vector, 4 bytes        (4 = data, 8 = sync and others)
//   40  framing vector, 4 bytes
//
//   A data packet (root vector 4, framing vector 2):
//   44  the sender's name, 64 bytes of text ending in 0 bytes
//   108 priority, 0 to 200          (we only show it)
//   109 sync universe, 2 bytes      (0 = none)
//   111 sequence number             (see above)
//   112 options                     (preview / stream ended / force)
//   113 universe number, 2 bytes
//   117 DMP vector                  (2 = set property)
//   123 value count, 2 bytes        (start code + channels)
//   125 DMX start code              (0 = ordinary levels)
//   126 channel 1, then 2, 3, ...
//
//   A sync packet (root vector 8, framing vector 1), 49 bytes:
//   45  sync universe, 2 bytes

#include "board.h"
#include "config.h"
#include "net.h"
#include "pixel.h"
#include "sacn.h"

// Data-loss timeout: how long without sACN before going dark
#define SACN_TIMEOUT_MS  2000
// How long without a sync packet before sync counts as lost
// (the time E1.31 lays down)
#define SYNC_TIMEOUT_MS  2500

// ---------- Facts shown on the web page and console ----------
uint32_t sacn_count[NUM_OUTPUTS];    // packets used, per output
uint8_t  sacn_active[NUM_OUTPUTS];   // 1 while following sACN
// The sync universe named in each output's newest data (0 = none)
uint16_t sacn_sync_universe[NUM_OUTPUTS];
// 1 while data naming a sync universe is arriving
uint8_t  sacn_sync_data[NUM_OUTPUTS];
// 1 while sync packets for that universe are arriving
uint8_t  sacn_sync_packets[NUM_OUTPUTS];
// Sync packets acted on, per output
uint32_t sacn_sync_count[NUM_OUTPUTS];
// Everything else that is counted, for the Stats tab (see sacn.h)
sacn_stats_t sacn_stats;
// For the packets-per-second figures: when they were last worked
// out, and what sacn_count was at that moment
static uint32_t rate_ms;
static uint32_t rate_count[NUM_OUTPUTS];

// Set by sacn_handle() each time a good packet arrives for an
// output. sacn_task() reads it and restarts that output's timeout.
static uint8_t  sacn_fresh[NUM_OUTPUTS];
// When each output last had a packet
static uint32_t last_sacn_ms[NUM_OUTPUTS];

// ---------- Sync ----------
// The newest data of each output, in the same layout as the
// picture (pixel_levels). Without sync it is copied on to the
// picture at once; with sync it waits here for the sync packet.
static uint8_t  staged[NUM_OUTPUTS][MAX_PIXELS * 3];
// 1 if staged holds data that the picture does not have yet
static uint8_t  staged_new[NUM_OUTPUTS];
// 1 once a sync packet has arrived for the output's sync universe.
// Until then the data is shown at once (there may be no sync
// packets coming at all).
static uint8_t  sync_started[NUM_OUTPUTS];
// When each output last had data naming a sync universe, and when
// it last had a sync packet
static uint32_t sync_data_ms[NUM_OUTPUTS];
static uint32_t sync_packet_ms[NUM_OUTPUTS];

/*
 * Work out the multicast address for a universe. Senders that
 * use multicast send universe N to 239.255.(N high).(N low).
 * main.c uses this to tell network switches we want that group.
 *
 * Inputs : universe - 1 to 63999
 *          group    - 4 bytes to fill in
 */
void sacn_group(uint32_t universe, uint8_t *group)
{
    group[0] = 239;
    group[1] = 255;
    group[2] = universe >> 8;
    group[3] = universe & 255;
}

/*
 * Forget everything about an output's sync: back to "data is
 * shown at once".
 *
 * Inputs : o - which output (0 = the first)
 */
static void sync_forget(uint32_t o)
{
    sacn_sync_universe[o] = 0;
    sacn_sync_data[o] = 0;
    sacn_sync_packets[o] = 0;
    sync_started[o] = 0;
    staged_new[o] = 0;
}

/*
 * Set all the sACN counters back to 0 (the Stats tab's "reset").
 */
void sacn_stats_reset(void)
{
    memset(&sacn_stats, 0, sizeof sacn_stats);
    memset(sacn_count, 0, sizeof sacn_count);
    memset(sacn_sync_count, 0, sizeof sacn_sync_count);
    // The rates are differences between two readings of a counter,
    // so the older readings have to go back to 0 as well
    memset(rate_count, 0, sizeof rate_count);
}

/*
 * The settings have changed. The counters themselves carry on,
 * but what is known about single universes may no longer fit:
 *
 *   new first universe -> entry 0 now stands for another universe,
 *                         and so do all the others: clear them all
 *   fewer pixels       -> the universes past the new end are no
 *                         longer used: clear those
 *
 * Inputs : old - the settings before the change (cfg is the new)
 */
void sacn_apply(const config_t *old)
{
    for (uint32_t o = 0; o < NUM_OUTPUTS; o++) {
        // How many entries, counting from the first, are still right
        uint32_t keep = config_universes(&cfg.out[o]);
        if (old->out[o].universe != cfg.out[o].universe) keep = 0;
        memset(&sacn_stats.universe[o][keep], 0,
               (MAX_OUT_UNIVERSES - keep) * sizeof(sacn_universe_t));
    }
}

/*
 * Note a data packet in the Stats tab's record of its universe:
 * count it, check its sequence number, remember who sent it.
 * (See "SEQUENCE NUMBERS" at the top of this file.)
 *
 * Inputs : u      - the universe's record
 *          src_ip - the IP address the packet came from
 *          p      - the sACN packet (start of the UDP data)
 */
static void universe_note(sacn_universe_t *u, const uint8_t *src_ip,
                          const uint8_t *p)
{
    uint32_t now = millis();
    uint8_t  seq = p[111];

    // Compare with the packet before. Not if there was none, or if
    // it is 2 seconds old: after a pause like that the numbers of
    // the two packets have nothing to do with each other.
    if (u->seen && now - u->last_ms < SACN_TIMEOUT_MS) {
        // How far the number has moved on. Doing the subtraction
        // in 8 bits makes the step from 255 to 0 come out as +1,
        // like any other. Read as a signed number, the result is
        // -128 to +127: negative means "older than the last one".
        int8_t step = (int8_t)(uint8_t)(seq - u->seq);
        if (step <= 0 && step > -20) {
            // Late, or a repeat. Keep the newer number we have, so
            // that the next packet is compared with that one.
            u->out_of_order++;
            seq = u->seq;
        } else if (step > 1) {
            // A jump forward: step - 1 packets are missing
            u->lost += step - 1;
        }
        // (step == 1 is the normal case. -20 or further back means
        // the sender started again: nothing to count.)
    }
    u->seq = seq;
    u->seen = 1;
    u->last_ms = now;
    u->packets++;

    // Who it came from, in case two senders are fighting over a
    // universe: the address, the priority the sender claims, and
    // the name it gives itself (64 bytes of text at offset 44)
    memcpy(u->source, src_ip, 4);
    u->priority = p[108];
    memcpy(u->name, p + 44, SACN_NAME_MAX);
    // Whatever was sent, make sure the text ends
    u->name[SACN_NAME_MAX - 1] = 0;
}

/*
 * A data packet has arrived: put its levels in the output it
 * belongs to. Shown at once, or kept ready for the sync packet.
 *
 * Inputs : src_ip   - the IP address the packet came from
 *          p        - the sACN packet (start of the UDP data)
 *          universe - the universe the packet is for
 *          n        - the number of channels in it
 * Returns: 1 if an output uses this universe
 */
static int data_packet(const uint8_t *src_ip, const uint8_t *p,
                       uint32_t universe, uint32_t n)
{
    // The sync universe this data waits for (0 = none), and the
    // "force" option: what to do if the sync packets stop
    uint32_t sync  = be16(p + 109);
    uint32_t force = p[112] & 0x20;
    // DMX channel 1 is 126 bytes into the packet
    const uint8_t *ch = p + 126;

    int ours = 0;
    // Every output is checked, not just the first that matches:
    // two outputs may be given the same universes on purpose, to
    // show the same picture on two strips.
    for (uint32_t o = 0; o < NUM_OUTPUTS; o++) {
        const output_cfg_t *c = &cfg.out[o];
        // Is this universe one of the row this output uses?
        if (universe < c->universe ||
            universe >= c->universe + config_universes(c)) continue;
        ours = 1;
        // Ignored while the startup colors own the pixels
        if (pixel_state() != PIXEL_LIVE) continue;

        DEBUG_HIGH();                     // packet work starts

        // ----- sync: show now, or keep ready? -----
        int hold = 0;
        if (!sync) {
            // Plain data. (If sync was in use before, it is over.)
            if (sacn_sync_universe[o]) sync_forget(o);
        } else {
            if (sync != sacn_sync_universe[o]) {
                // A sync universe we were not listening to yet.
                // Start afresh, and ask the network switches to
                // send us its packets. (The old one is not
                // un-joined: switches forget it by themselves when
                // we stop asking, after a few minutes.)
                sync_forget(o);
                sacn_sync_universe[o] = sync;
                net_join_universe(sync);
            }
            // Note that sync-marked data is arriving
            sync_data_ms[o] = millis();
            sacn_sync_data[o] = 1;
            // Keep the data ready while sync packets are coming.
            // If they have stopped, the sender's "force" option
            // decides: 0 = stay frozen until they come back,
            // 1 = carry on without them.
            if (sacn_sync_packets[o])              hold = 1;
            else if (sync_started[o] && !force)    hold = 1;
        }

        // ----- the levels -----
        // The first pixel this universe holds: 0, 170, 340, ...
        uint32_t first = (universe - c->universe) * PIXELS_PER_UNIVERSE;
        // How many of the output's pixels are in this universe:
        // 170, or fewer in the last one
        uint32_t pixels = c->num_pixels - first;
        if (pixels > PIXELS_PER_UNIVERSE) pixels = PIXELS_PER_UNIVERSE;
        // We need 3 channels per pixel. A sender may give fewer
        // (the rest go black) or more (the extra are ignored).
        uint32_t want = pixels * 3;
        uint32_t have = n < want ? n : want;
        // Into the staged copy first. It uses the same order as
        // the packet: red, green, blue, so no conversion is needed.
        uint8_t *rgb = staged[o] + first * 3;
        memcpy(rgb, ch, have);
        memset(rgb + have, 0, want - have);

        if (hold) {
            // Wait there for the sync packet
            staged_new[o] = 1;
        } else {
            // Straight on to the picture, and update the strip. If
            // it is idle this starts a transfer; if it is busy, the
            // newest picture follows when it is free.
            memcpy(pixel_levels[o] + first * 3, rgb, want);
            pixel_show(o);
        }

        // Count packets that drive the pixels: for the output as a
        // whole, and for this one universe of it (entry 0 is the
        // output's first universe, entry 1 the next ...)
        sacn_count[o]++;
        universe_note(&sacn_stats.universe[o][universe - c->universe],
                      src_ip, p);
        // Tell sacn_task() that data is still arriving
        sacn_fresh[o] = 1;
        DEBUG_LOW();                      // packet work done
    }
    return ours;
}

/*
 * A sync packet has arrived: every output that is waiting for
 * this sync universe shows its staged data now.
 *
 * Inputs : sync - the sync universe the packet is for
 * Returns: 1 if an output was listening for it
 */
static int sync_packet(uint32_t sync)
{
    int ours = 0;
    // 0 is not a universe; it means "no sync" in data packets
    if (!sync) return 0;
    for (uint32_t o = 0; o < NUM_OUTPUTS; o++) {
        if (sacn_sync_universe[o] != sync) continue;
        ours = 1;
        // From now on this output's data waits for these packets
        sync_started[o] = 1;
        sync_packet_ms[o] = millis();
        sacn_sync_packets[o] = 1;
        sacn_sync_count[o]++;
        // Anything waiting? (Not while the startup colors own the
        // pixels.)
        if (!staged_new[o] || pixel_state() != PIXEL_LIVE) continue;
        staged_new[o] = 0;

        DEBUG_HIGH();
        // The whole strip at once: this is the point of sync
        memcpy(pixel_levels[o], staged[o], cfg.out[o].num_pixels * 3);
        pixel_show(o);
        DEBUG_LOW();
    }
    return ours;
}

/*
 * Is this a data packet we can use: ordinary DMX levels, complete,
 * and meant to be shown?
 *
 * Inputs : p, plen      - the sACN packet and its length
 *          root, framing - the packet's two vectors
 *          n            - set to the number of channels it holds
 * Returns: 1 if it can be used
 */
static int data_usable(const uint8_t *p, uint32_t plen, uint32_t root,
                       uint32_t framing, uint32_t *n)
{
    // Other vectors are other kinds of packet, such as the list of
    // universes that senders announce every 10 seconds
    if (root != 4 || framing != 2) return 0;
    // Long enough to hold all the headers before channel 1?
    if (plen < 126) return 0;
    if (p[112] & 0xC0) return 0;                        // preview/end
    if (p[117] != 2) return 0;                          // set property
    if (p[125] != 0) return 0;                          // start code
    // The count includes the start code, so channels = count - 1
    uint32_t count = be16(p + 123);
    if (count < 1) return 0;
    *n = count - 1;
    // The packet must really contain as many channels as it says
    return plen >= 126 + *n;
}

/*
 * Look at a received UDP frame. If it is sACN data for a universe
 * that an output uses, or a sync packet an output is waiting for,
 * act on it.
 *
 * Inputs : f   - the frame
 *          len - its length
 * Returns: 1 if the frame was sACN for us, 0 if something else
 */
int sacn_handle(const uint8_t *f, uint32_t len)
{
    // Identifier every E1.31 packet carries (padded with zeros)
    static const char id[12] = "ASC-E1.17";

    if (len < 42 || be16(f + 12) != 0x0800) return 0;   // IPv4
    if (f[23] != 17) return 0;                          // UDP
    // IP header length varies; find where UDP starts
    uint32_t udp = 14 + (f[14] & 0x0F) * 4;
    if (len < udp + 8) return 0;
    if (be16(f + udp + 2) != 5568) return 0;            // sACN port
    // p = the sACN packet, plen = how much of it there is
    const uint8_t *p = f + udp + 8;
    uint32_t plen = len - (udp + 8);

    // The shortest packet we understand is the 49-byte sync packet
    if (plen < 49) return 0;
    // Compare all 12 identifier bytes
    for (int i = 0; i < 12; i++)
        if (p[4 + i] != (uint8_t)id[i]) return 0;

    // From here on it is certainly sACN. Every packet is counted
    // for the Stats tab. Below it is then sorted: used by an
    // output, meant for "other" universes, or "ignored" because
    // it is a kind we do not act on.
    sacn_stats.packets++;

    // The two "vectors" say what kind of packet this is
    uint32_t root = be32(p + 18), framing = be32(p + 40);

    // ----- a sync packet -----
    if (root == 8 && framing == 1) {
        if (sync_packet(be16(p + 45))) return 1;
        // A sync universe that none of our outputs waits for
        sacn_stats.other++;
        return 0;
    }

    // ----- a data packet -----
    uint32_t n;
    if (!data_usable(p, plen, root, framing, &n)) {
        sacn_stats.ignored++;
        return 0;
    }
    // Bytes 26-29 of the frame are the sender's IP address
    if (data_packet(f + 26, p, be16(p + 113), n)) return 1;
    // Good data, but for a universe that no output uses
    sacn_stats.other++;
    return 0;
}

/*
 * Housekeeping, called on every pass of the main loop: the sACN
 * data-loss timeout and the sync timeouts. Each output has its
 * own, so one sender can stop without the other strip going dark.
 *
 * Inputs : now_ms - current time in milliseconds
 */
void sacn_task(uint32_t now_ms)
{
    for (uint32_t o = 0; o < NUM_OUTPUTS; o++) {
        // ----- data loss -----
        if (pixel_state() != PIXEL_LIVE) {
            // Startup colors own the pixels: nothing to time out
            sacn_active[o] = 0;
            sacn_fresh[o] = 0;
        } else if (sacn_fresh[o]) {
            // A packet arrived: restart the 2 second countdown
            sacn_fresh[o] = 0;
            sacn_active[o] = 1;
            last_sacn_ms[o] = now_ms;
        } else if (sacn_active[o] &&
                   now_ms - last_sacn_ms[o] >= SACN_TIMEOUT_MS) {
            // Nothing for 2 seconds: all pixels to black
            sacn_active[o] = 0;
            pixel_clear(o);
            // The staged copy too, and forget the sync universe: a
            // sender that comes back starts with a clean sheet
            memset(staged[o], 0, sizeof staged[o]);
            sync_forget(o);
            sacn_stats.timeouts[o]++;
            print("sACN lost on output "); print_num(o + 1);
            print(", pixels cleared\r\n");
        }

        // ----- sync: are the two kinds of packet still arriving? -----
        // (These flags are shown on the status page, and the
        // second one decides whether data is kept waiting.)
        if (sacn_sync_data[o] &&
            now_ms - sync_data_ms[o] >= SYNC_TIMEOUT_MS)
            sacn_sync_data[o] = 0;
        if (sacn_sync_packets[o] &&
            now_ms - sync_packet_ms[o] >= SYNC_TIMEOUT_MS) {
            sacn_sync_packets[o] = 0;
            sacn_stats.sync_timeouts[o]++;
            print("sACN sync lost on output "); print_num(o + 1);
            print("\r\n");
        }
    }

    // ----- packets per second, worked out every 2 seconds -----
    // For each output, and for each single universe: how far the
    // counter has moved since last time, divided by the time that
    // took. (x 1000 because the time is in milliseconds.)
    uint32_t span = now_ms - rate_ms;
    if (span >= 2000) {
        for (uint32_t o = 0; o < NUM_OUTPUTS; o++) {
            sacn_stats.rate[o] = (sacn_count[o] - rate_count[o]) * 1000
                               / span;
            rate_count[o] = sacn_count[o];
            for (uint32_t k = 0; k < MAX_OUT_UNIVERSES; k++) {
                sacn_universe_t *u = &sacn_stats.universe[o][k];
                u->rate = (u->packets - u->rate_base) * 1000 / span;
                u->rate_base = u->packets;
            }
        }
        rate_ms = now_ms;
    }
}
