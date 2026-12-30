// dns.h - names on the network (see dns.c):
//   DNS  - asking a server "what is the address of time.google.com?"
//   mDNS - answering to our own name, "pixelburner.local"
#ifndef DNS_H
#define DNS_H

#include <stdint.h>

// ---------- DNS: looking up somebody else's name ----------

// The UDP port our DNS questions are sent from, so the answers
// come back to it. (Any otherwise unused port number would do.)
#define DNS_LOCAL_PORT  49153

// How a lookup is getting on
enum {
    DNS_IDLE,       // nothing asked yet
    DNS_BUSY,       // question sent, no answer yet
    DNS_DONE,       // the address is in dns_answer
    DNS_FAILED      // no such name, no DNS server, or no answer
};

// The address found by the last successful lookup
extern uint8_t dns_answer[4];

// Start looking up a name. Returns at once: watch dns_state() for
// the result. Text that is already an IP address ("10.0.0.5")
// succeeds straight away without asking anybody. Only one lookup
// can be in progress; starting another replaces it.
void dns_start(const char *name);

// How the lookup is getting on (DNS_...)
int dns_state(void);

// Called once a second: sends the question again if no answer has
// come, and gives up after a few tries.
void dns_tick(void);

// Handle a UDP packet that arrived on DNS_LOCAL_PORT
void dns_handle(const uint8_t *src_ip, uint32_t src_port,
                const uint8_t *d, uint32_t dlen);

// ---------- mDNS: our own name ----------

// The multicast IP address every mDNS device listens on
extern const uint8_t mdns_ip[4];

// The name we use on the network right now, without ".local".
// Normally HOST_NAME; "pixelburner_1", "pixelburner_2" ... when
// another device already has the name in front.
extern char host_name[];

// 1 once the name has been checked and is ours to answer for
extern uint8_t mdns_ready;

// We have an IP address (new or renewed): check that nobody else
// is using our name, then announce it.
void mdns_start(void);

// Housekeeping, called on every pass of the main loop: sends the
// "is anyone using this name?" questions at the right moments.
void mdns_task(uint32_t now_ms);

// Handle a UDP packet that arrived on the mDNS port (5353)
void mdns_handle(const uint8_t *src_ip, const uint8_t *m, uint32_t len);

#endif
