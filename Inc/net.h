// net.h - the network pieces that live in main.c (Ethernet driver,
// ARP, IP helpers) and are used by the web, sACN, NTP and DNS files.
#ifndef NET_H
#define NET_H

#include <stdint.h>
#include "config.h"

// The board's name on the network, as we would like it to be:
//   - mDNS answers for  pixelburner.local
//   - DHCP tells the router this host name
//   - the web page shows it as its title
// If another device already uses the name, a number is added:
// pixelburner_1, pixelburner_2 ... The name really in use is the
// variable host_name (see dns.h).
// Keep it lower case, letters/digits/dash only, at most 20 long.
#define HOST_NAME  "pixelburner"

/*
 * FRAME LAYOUT (byte offsets from the start of the frame)
 *   0  destination MAC    6  source MAC    12 type
 *   14 IP header (20)     34 UDP header (8)    42 data
 * Type 0x0800 = IPv4, 0x0806 = ARP.
 * IP protocol 1 = ping (ICMP), 2 = IGMP, 6 = TCP, 17 = UDP.
 */

// Outgoing frames are built here, then sent with eth_send()
extern uint8_t  tx_buf[1514];
// Our hardware (MAC) address, made from the chip's serial number
extern uint8_t  my_mac[6];
// Our IP address. 0.0.0.0 until DHCP succeeds or static is applied
extern uint8_t  my_ip[4];
// Which addresses are "on our own wire" (from DHCP or settings)
extern uint8_t  net_mask[4];
// The router that forwards everything else (0.0.0.0 = none)
extern uint8_t  net_gateway[4];
// The DNS server that turns names into addresses, from DHCP or the
// settings (0.0.0.0 = none known)
extern uint8_t  net_dns[4];
// PHY register 31: negotiated speed (bit 3) and duplex (bit 4)
extern uint16_t phy_status;
// How many times the Ethernet receive interrupt has run
extern volatile uint32_t rx_irq_count;

// ---------- Counters for the web page's Stats tab ----------

// The kinds of frame that handle_frame() in main.c tells apart.
// Each has its own counter in net_stats.kind[], and web.c has a
// list of names in the same order.
enum {
    KIND_SACN,          // lighting data and sync (UDP port 5568)
    KIND_WEB,           // TCP: the web pages
    KIND_ARP,           // "who has this IP address?"
    KIND_PING,          // ICMP
    KIND_DHCP,          // answers from the DHCP server
    KIND_MDNS,          // questions about names ending in .local
    KIND_DNS,           // answers to our own name lookups
    KIND_NTP,           // answers from a time server
    KIND_OTHER,         // everything else on the network
    KIND_COUNT          // not a kind: how many kinds there are
};

// Everything main.c counts. All of it starts again from 0 when
// the counters are reset on the Stats tab.
typedef struct {
    // Frames the Ethernet hardware has handed to the program
    uint32_t rx_frames;
    // How many of those arrived during the last full second
    uint32_t rx_rate;
    // Frames the hardware delivered but marked as bad (damaged, or
    // too long for one buffer). They are thrown away unread.
    uint32_t rx_bad;
    // Frames the hardware had to drop because all 32 receive
    // buffers were full: the program did not empty them in time
    uint32_t rx_missed;
    // Frames dropped even earlier, in the MAC's own small buffer
    uint32_t rx_overflow;
    // Frames that arrived damaged (their checksum, the "CRC", was
    // wrong). A bad cable or connector is the usual cause.
    uint32_t rx_crc;
    // Frames sent
    uint32_t tx_frames;
    // Sends given up on because the hardware never finished them
    uint32_t tx_failed;
    // The longest time between two passes of the main loop, in
    // milliseconds. 0 or 1 is normal; more means something held
    // the loop up for that long.
    uint32_t loop_max_ms;
    // Received frames sorted by kind (KIND_...)
    uint32_t kind[KIND_COUNT];
} net_stats_t;

extern net_stats_t net_stats;

// Set every counter above (and rx_irq_count) back to 0
void net_stats_reset(void);

// Read 16/32-bit big-endian ("network order") numbers
uint32_t be16(const uint8_t *p);
uint32_t be32(const uint8_t *p);
// Write 16/32-bit numbers in network order
void put16(uint8_t *p, uint32_t v);
void put32(uint8_t *p, uint32_t v);

// The standard Internet checksum (IP, ICMP, IGMP)
uint16_t checksum(const uint8_t *p, uint32_t len);

// Fill in the 14-byte Ethernet header at the start of tx_buf
void eth_header(const uint8_t *dst, uint32_t type);

// Transmit the first len bytes of tx_buf and wait until sent
void eth_send(uint32_t len);

// Wrap IP and UDP headers around dlen bytes of data that are
// already at tx_buf + 42, then send the frame.
void udp_send(const uint8_t *dst_mac, const uint8_t *dst_ip,
              uint32_t src_port, uint32_t dst_port,
              uint32_t dlen, uint8_t ttl);

// Find the MAC address a packet for dst_ip must be sent to (the
// device itself, or the router). Returns 0 while still asking.
const uint8_t *net_next_hop(const uint8_t *dst_ip);

// Ask network switches to send us the multicast of one more sACN
// universe (used for the sync universe, see sacn.c)
void net_join_universe(uint32_t universe);

// The settings have just changed (cfg is new, old is what it was):
// switch multicast groups and the IP address over as needed.
void net_apply(const config_t *old);

#endif
