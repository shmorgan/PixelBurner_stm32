// net.h - the network pieces that live in main.c (Ethernet driver,
// ARP, IP helpers) and are used by the web, sACN and NTP files.
#ifndef NET_H
#define NET_H

#include <stdint.h>

// The board's name on the network. It is used three ways:
//   - mDNS answers for  pixelburner.local
//   - DHCP tells the router this host name
//   - the web page shows it as its title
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
// Every frame received since start
extern uint32_t frame_count;
// PHY register 31: negotiated speed (bit 3) and duplex (bit 4)
extern uint16_t phy_status;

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

#endif
