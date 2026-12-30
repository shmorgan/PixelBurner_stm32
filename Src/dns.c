// dns.c - names on the network
//
// Computers find each other by number (the IP address), but people
// prefer names. This file handles names in both directions:
//
//   DNS   We ask: "what is the address of time.google.com?"
//         The question goes to a DNS server, whose own address we
//         were given by DHCP (or by the static settings). Used by
//         ntp.c, so that time servers can be set by name.
//
//   mDNS  Others ask: "who is pixelburner.local?" and we answer.
//         Names ending in ".local" are not looked up at a server.
//         The question goes to everybody on the local network at
//         once (multicast address 224.0.0.251, UDP port 5353), and
//         whichever device owns the name answers, the same way.
//         Apple calls it Bonjour. It works with no setup at all.
//
// Both use the same message format, which is why they share a file.
//
// A DNS MESSAGE
//   0  ID            2  flags (bit 15: 0 = question, 1 = answer;
//                              low 4 bits of byte 3: error code)
//   4  questions     6  answers     8  authority    10 additional
//   12 the questions, then the three kinds of records
//
//   A question is:  name, type (2 bytes), class (2 bytes)
//   A record is:    name, type, class, time to live (4 bytes),
//                   data length (2 bytes), data
//   Type 1 ("A") is an IPv4 address: its data is the 4 bytes.
//
// Names are stored as labels, each with its length in front and
// a 0 to finish:  11 "pixelburner"  5 "local"  0
// To save space a name may instead end with a 2-byte "pointer"
// (top two bits set) meaning "continued at this offset".
//
// IS OUR NAME FREE? (mDNS probing)
//   Two boards on one network must not both answer to
//   "pixelburner.local". So before using a name we ask for it
//   ourselves, three times, a quarter of a second apart:
//
//       us:  "anyone here called pixelburner.local?"   (x3)
//       ...silence...            -> the name is ours: announce it
//       or: "yes, that is me"    -> taken: try pixelburner_1.local,
//                                   then pixelburner_2.local ...
//
//   Two boards switched on together would both hear silence, so
//   there is a tie-break: a probe carries the address its sender
//   wants to use, and when two probes for one name cross, the
//   higher IP address keeps the name and the lower one moves on.
//   The same rule settles it if two devices are ever found using
//   one name later on.

#include "board.h"
#include "config.h"
#include "net.h"
#include "dns.h"

// ==================== SHARED: NAMES IN A MESSAGE ====================

/*
 * Write a name such as "time.google.com" in label form.
 *
 * Inputs : out  - where to write (needs room for the text + 2)
 *          text - the name, parts separated by dots
 * Returns: the number of bytes written, or 0 if the name is not
 *          usable (an empty part, or a part longer than 63)
 */
static uint32_t name_labels(uint8_t *out, const char *text)
{
    uint32_t n = 0;
    for (;;) {
        // Measure the next part: up to a dot or the end of the text
        uint32_t part = 0;
        while (text[part] && text[part] != '.') part++;
        if (part < 1 || part > 63) return 0;
        // Its length, then its letters
        out[n++] = part;
        memcpy(out + n, text, part);
        n += part;
        text += part;
        // The end of the text: a 0 finishes the name
        if (!*text) { out[n++] = 0; return n; }
        // Otherwise step over the dot
        text++;
    }
}

/*
 * Step over a name inside a DNS message.
 *
 * Inputs : m, len - the DNS message
 *          pos    - where in it the name starts
 * Returns: the position just after the name (len if the name
 *          runs off the end, which the caller's own length
 *          checks then catch)
 */
static uint32_t skip_name(const uint8_t *m, uint32_t len, uint32_t pos)
{
    while (pos < len) {
        uint32_t c = m[pos];
        // A pointer is 2 bytes and always ends the name
        if (c >= 0xC0) return pos + 2;
        // Otherwise a label: its length byte and its letters
        pos += 1 + c;
        // A label of length 0 is the end
        if (!c) return pos;
    }
    return len;
}

/*
 * Compare a name inside a DNS message with one in label form.
 *
 * Inputs : m, len - the DNS message
 *          pos    - where in it the name starts
 *          want   - the name to compare with (lower case)
 * Returns: 1 if they are the same name
 */
static int same_name(const uint8_t *m, uint32_t len, uint32_t pos,
                     const uint8_t *want)
{
    // Pointers can chain; stop a hostile packet looping forever
    int hops = 0;
    for (;;) {
        if (pos >= len) return 0;
        // The length of the next label
        uint32_t c = m[pos];
        if (c >= 0xC0) {
            // A pointer: carry on reading from another offset
            if (pos + 1 >= len || ++hops > 4) return 0;
            pos = ((c & 0x3F) << 8) | m[pos + 1];
            continue;
        }
        // Label lengths must agree (this also matches the final 0)
        if (c != *want) return 0;
        // Both names ended together: they are the same
        if (c == 0) return 1;
        if (pos + 1 + c > len) return 0;
        // Compare the letters. DNS names ignore upper/lower case.
        for (uint32_t i = 1; i <= c; i++) {
            uint8_t ch = m[pos + i];
            if (ch >= 'A' && ch <= 'Z') ch += 'a' - 'A';
            if (ch != want[i]) return 0;
        }
        // On to the next label in both names
        pos  += 1 + c;
        want += 1 + c;
    }
}

// ==================== DNS: LOOKING UP A NAME ====================

// The address found by the last successful lookup
uint8_t dns_answer[4];

// How the lookup is getting on (DNS_...)
static uint8_t  dns_step = DNS_IDLE;
// The name being looked up
static char     dns_name[HOST_TEXT_MAX];
// A number we put in the question; the server must echo it back.
// That proves an answer belongs to OUR question.
static uint16_t dns_id;
// How many times the question has been sent (or attempted)
static uint8_t  dns_tries;

/*
 * Is this text an IP address written out, such as "10.0.0.5"?
 *
 * Inputs : s  - the text
 *          ip - filled in with the 4 numbers if so
 * Returns: 1 if it is exactly four numbers 0-255 with dots between
 */
static int text_to_ip(const char *s, uint8_t *ip)
{
    uint8_t result[4];
    for (int part = 0; part < 4; part++) {
        // Up to three digits
        uint32_t v = 0, digits = 0;
        while (*s >= '0' && *s <= '9' && digits < 3) {
            v = v * 10 + (*s++ - '0');
            digits++;
        }
        if (!digits || v > 255) return 0;
        result[part] = v;
        // A dot must follow each of the first three numbers, and
        // the text must end after the fourth
        if (*s != (part < 3 ? '.' : 0)) return 0;
        s++;
    }
    memcpy(ip, result, 4);
    return 1;
}

/*
 * Send the question "what is the address of dns_name?" to the
 * DNS server. Counts as a try even when it only got as far as
 * asking for the server's MAC address.
 */
static void dns_send(void)
{
    dns_tries++;
    // Find the MAC address to send to: the DNS server itself if it
    // is on our network, otherwise the router. The first call
    // sends an ARP question and returns 0; dns_tick() tries again.
    const uint8_t *mac = net_next_hop(net_dns);
    if (!mac) return;

    // The DNS message starts after the Ethernet/IP/UDP headers
    uint8_t *m = tx_buf + 42;
    // 12-byte header, mostly zero
    memset(m, 0, 12);
    put16(m, dns_id);
    // Flags: bit 8 = "recursion desired": please ask other servers
    // on our behalf until you have the final answer
    m[2] = 0x01;
    // One question
    m[5] = 1;
    // The question: the name, type 1 (an IPv4 address), class 1
    // (Internet)
    uint32_t n = name_labels(m + 12, dns_name);
    if (!n) { dns_step = DNS_FAILED; return; }
    put16(m + 12 + n, 1);
    put16(m + 12 + n + 2, 1);
    // DNS servers listen on UDP port 53
    udp_send(mac, net_dns, DNS_LOCAL_PORT, 53, 12 + n + 4, 64);
}

/*
 * Start looking up a name. Returns at once; the answer arrives
 * later through dns_handle(). Watch dns_state() for the result.
 *
 * Inputs : name - such as "pool.ntp.org", or an IP address as text
 */
void dns_start(const char *name)
{
    // Keep our own copy: the caller's text may change meanwhile
    strncpy(dns_name, name, sizeof dns_name - 1);
    dns_name[sizeof dns_name - 1] = 0;

    // Already an address? Then there is nothing to look up.
    if (text_to_ip(dns_name, dns_answer)) {
        dns_step = DNS_DONE;
        return;
    }
    // No DNS server known (0.0.0.0): nobody to ask
    if (!net_dns[0]) {
        dns_step = DNS_FAILED;
        return;
    }
    dns_step = DNS_BUSY;
    dns_tries = 0;
    // The ID only has to be hard to predict. The low bits of the
    // millisecond clock, stirred a little, will do.
    dns_id = (uint16_t)(millis() * 40503u >> 4);
    dns_send();
}

/*
 * Returns: how the lookup is getting on (DNS_...)
 */
int dns_state(void)
{
    return dns_step;
}

/*
 * Called once a second from the main loop. While a lookup is
 * waiting for its answer, ask again; after four tries, give up.
 */
void dns_tick(void)
{
    if (dns_step != DNS_BUSY) return;
    if (dns_tries >= 4) dns_step = DNS_FAILED;
    else                dns_send();
}

/*
 * Handle a UDP packet that arrived on our DNS port: if it is the
 * answer to our question, pick the address out of it.
 *
 * Inputs : src_ip   - who sent it
 *          src_port - the port they sent it from
 *          d, dlen  - the UDP data (a DNS message)
 */
void dns_handle(const uint8_t *src_ip, uint32_t src_port,
                const uint8_t *d, uint32_t dlen)
{
    // Only if we are waiting, and only from the server we asked
    if (dns_step != DNS_BUSY || src_port != 53 || dlen < 12) return;
    if (memcmp(src_ip, net_dns, 4)) return;
    // It must echo our ID and be marked as an answer (top flag bit)
    if (be16(d) != dns_id || !(d[2] & 0x80)) return;
    // Error code, in the low 4 bits of byte 3. 3 = "no such name".
    if (d[3] & 0x0F) { dns_step = DNS_FAILED; return; }

    // The answer repeats our question first: step over it
    uint32_t questions = be16(d + 4), answers = be16(d + 6), pos = 12;
    // No honest answer has more than a handful of either
    if (questions > 4) questions = 4;
    if (answers > 32) answers = 32;
    while (questions--) pos = skip_name(d, dlen, pos) + 4;

    // Then the answer records. A name is often an alias for
    // another name, so the first records may be "CNAME" (alias)
    // records. We just walk on until the first address record.
    while (answers-- && pos < dlen) {
        pos = skip_name(d, dlen, pos);
        // After the name: type, class, time to live, data length
        if (pos + 10 > dlen) break;
        uint32_t type = be16(d + pos), class = be16(d + pos + 2);
        uint32_t rdlen = be16(d + pos + 8);
        pos += 10;
        if (pos + rdlen > dlen) break;
        // Type 1, class 1, 4 bytes of data: an IPv4 address
        if (type == 1 && class == 1 && rdlen == 4) {
            memcpy(dns_answer, d + pos, 4);
            dns_step = DNS_DONE;
            return;
        }
        pos += rdlen;
    }
    // A proper answer, but with no address in it
    dns_step = DNS_FAILED;
}

// ==================== mDNS: OUR OWN NAME ====================

// The multicast address every mDNS device listens on
const uint8_t mdns_ip[4] = {224, 0, 0, 251};
// ...and the matching multicast MAC address
static const uint8_t mdns_mac[6] = {0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB};

// What is put between the name and the number when the plain name
// is taken: pixelburner_1. (Note: a few programs are strict about
// host names and only accept letters, digits and '-'. If one of
// yours refuses "pixelburner_1.local", change this to '-'.)
#define NAME_JOIN      '_'
// The highest number tried before giving up
#define NAME_NUMBERS   99
// Time between the "anyone using this name?" questions
#define PROBE_GAP_MS   250
// How long others may remember our answer, in seconds
#define MDNS_TTL       120

// The name in use (or being checked), without ".local": HOST_NAME
// plus "_" and up to two digits when needed
char    host_name[sizeof HOST_NAME + 3] = HOST_NAME;
// 1 once the name has been checked and is ours
uint8_t mdns_ready;

// Where we are with the name
enum { MDNS_OFF, MDNS_PROBING, MDNS_READY };
static uint8_t  mdns_step;
// 0 = the plain name, 1 = "_1" added, and so on
static uint8_t  name_number;
// How many probe questions have been sent for this name
static uint8_t  probes;
// When the last one was sent
static uint32_t probe_ms;
// The IP address the name was checked with
static uint8_t  ready_ip[4];
// host_name + ".local" in label form, ready to copy into messages
// and to compare against. Rebuilt whenever the name changes.
static uint8_t  labels[sizeof host_name + 8];
static uint32_t labels_len;

/*
 * Choose a name: the plain one, or with a number on the end.
 * Fills in host_name and its label form.
 *
 * Inputs : number - 0 for "pixelburner", 1 for "pixelburner_1" ...
 */
static void set_name(uint32_t number)
{
    // "sizeof" a text constant counts its final 0, hence the - 1
    uint32_t n = sizeof HOST_NAME - 1;
    memcpy(host_name, HOST_NAME, n);
    if (number) {
        host_name[n++] = NAME_JOIN;
        // One or two digits
        if (number >= 10) host_name[n++] = '0' + number / 10;
        host_name[n++] = '0' + number % 10;
    }
    host_name[n] = 0;
    name_number = number;

    // Label form: the length, then the letters of the first label
    labels[0] = n;
    memcpy(labels + 1, host_name, n);
    // Then 5 "local" 0. \005 is the length byte, and the text's
    // own final 0 is the end-of-name marker: 7 bytes in all.
    memcpy(labels + 1 + n, "\005local", 7);
    labels_len = n + 8;
}

/*
 * Start checking whether the name in host_name is free.
 * mdns_task() sends the questions.
 */
static void probe_begin(void)
{
    mdns_step = MDNS_PROBING;
    mdns_ready = 0;
    probes = 0;
    // The first question goes out after a short wait that differs
    // from board to board (it comes from the MAC address), so that
    // boards switched on together do not all talk at once.
    // Setting the "last sent" time this far back makes
    // mdns_task() send when that wait is over.
    probe_ms = millis() - PROBE_GAP_MS + my_mac[5] % 200;
}

/*
 * Somebody else has the name we wanted (or were using).
 * Move on to the next one and check that instead.
 */
static void name_taken(void)
{
    if (name_number >= NAME_NUMBERS) {
        // A hundred boards with this name? Stop asking. The board
        // still works by IP address, just not by name.
        mdns_step = MDNS_OFF;
        mdns_ready = 0;
        print("mDNS: no free name found\r\n");
        return;
    }
    print("mDNS: "); print(host_name);
    set_name(name_number + 1);
    print(".local is in use, trying "); print(host_name);
    print(".local\r\n");
    probe_begin();
}

/*
 * Send one probe: "is anyone using this name?"
 *
 * It is a question for every kind of record with our name. It
 * also carries, in the "authority" section, the record we mean to
 * publish. That is what makes it recognisable as a probe, and
 * what the tie-break between two probing devices is decided on.
 */
static void mdns_probe(void)
{
    uint8_t *m = tx_buf + 42;
    // 12-byte header: ID 0, flags 0 = a question...
    memset(m, 0, 12);
    m[5] = 1;                    // ...one question
    m[9] = 1;                    // ...one authority record

    // ----- the question -----
    uint8_t *p = m + 12;
    memcpy(p, labels, labels_len);
    p += labels_len;
    put16(p, 255);               // type 255 = any kind of record
    // Class 1 = Internet. The top bit says "you may answer
    // straight to me instead of to everyone".
    put16(p + 2, 0x8001);
    p += 4;

    // ----- the record we intend to use -----
    *p++ = 0xC0; *p++ = 12;      // name: pointer to offset 12
    put16(p, 1);                 // type 1 = A, an IPv4 address
    put16(p + 2, 1);             // class 1 = Internet
    put32(p + 4, MDNS_TTL);
    put16(p + 8, 4);             // 4 bytes of data follow
    memcpy(p + 10, my_ip, 4);
    p += 14;

    // mDNS packets go from port 5353 to port 5353, with TTL 255
    udp_send(mdns_mac, mdns_ip, 5353, 5353, p - m, 255);
}

/*
 * Send "<our name>.local is at <our IP>" to everyone listening.
 * Used as the answer to a question, and once unasked when the
 * name becomes ours, so that computers learn it straight away.
 */
static void mdns_announce(void)
{
    // The DNS message starts after the Ethernet/IP/UDP headers
    uint8_t *m = tx_buf + 42;
    // 12-byte header: ID 0, no questions...
    memset(m, 0, 12);
    // ...flags 0x8400 = "this is an answer, and I own the name"
    m[2] = 0x84;
    // ...and two answer records
    m[7] = 2;

    // ----- record 1: the address ("A" record) -----
    uint8_t *p = m + 12;
    memcpy(p, labels, labels_len);
    p += labels_len;
    put16(p, 1);                 // type 1 = A, an IPv4 address
    // Class 1 = Internet. The top bit says "replace anything you
    // had stored for this name".
    put16(p + 2, 0x8001);
    put32(p + 4, MDNS_TTL);      // may be remembered this long
    put16(p + 8, 4);             // 4 bytes of data follow
    memcpy(p + 10, my_ip, 4);
    p += 14;

    // ----- record 2: "there is nothing else" (NSEC record) -----
    // Computers also ask for our IPv6 address. Without this they
    // would wait around for an answer that never comes. This
    // record lists the types that exist for the name: only A.
    *p++ = 0xC0; *p++ = 12;      // name: pointer to offset 12
    put16(p, 47);                // type 47 = NSEC
    put16(p + 2, 0x8001);
    put32(p + 4, MDNS_TTL);
    put16(p + 8, 5);             // 5 bytes of data follow
    p[10] = 0xC0; p[11] = 12;    // "next name": ourselves again
    p[12] = 0;                   // types 0-255 are described...
    p[13] = 1;                   // ...by 1 byte of bits:
    p[14] = 0x40;                // bit for type 1 (A) is set
    p += 15;

    udp_send(mdns_mac, mdns_ip, 5353, 5353, p - m, 255);
}

/*
 * Called when we have an IP address, new or renewed.
 */
void mdns_start(void)
{
    // The same address as the name was checked with (a DHCP
    // renewal)? Then the name is still ours: just say so again.
    if (mdns_step == MDNS_READY && !memcmp(ready_ip, my_ip, 4)) {
        mdns_announce();
        return;
    }
    // Otherwise start from the plain name. If it was taken last
    // time and still is, its owner will tell us again.
    set_name(0);
    probe_begin();
}

/*
 * Housekeeping, called on every pass of the main loop. While a
 * name is being checked this sends the three questions, and when
 * the third has gone unanswered too, the name is ours.
 *
 * Inputs : now_ms - current time in milliseconds
 */
void mdns_task(uint32_t now_ms)
{
    if (mdns_step == MDNS_OFF) return;
    // Lost our address (cable pulled)? Then we have no name either.
    if (!my_ip[0]) {
        mdns_step = MDNS_OFF;
        mdns_ready = 0;
        return;
    }
    if (mdns_step != MDNS_PROBING) return;
    // Not time for the next step yet
    if (now_ms - probe_ms < PROBE_GAP_MS) return;
    probe_ms = now_ms;

    if (probes < 3) {
        probes++;
        mdns_probe();
        return;
    }
    // Three questions, and a quarter second after the last, still
    // nobody has objected. The name is ours.
    mdns_step = MDNS_READY;
    mdns_ready = 1;
    memcpy(ready_ip, my_ip, 4);
    print("Name: http://"); print(host_name); print(".local\r\n");
    // Tell everyone our name and address without being asked
    mdns_announce();
}

/*
 * Handle a packet that arrived on the mDNS port. Three things can
 * matter to us in it:
 *   - a question for our name            -> answer it
 *   - someone else's probe for the name
 *     we are probing for ourselves       -> tie-break
 *   - someone else's answer for our name -> the name is taken
 *
 * Inputs : src_ip - who sent it
 *          m      - the DNS message
 *          len    - its length
 */
void mdns_handle(const uint8_t *src_ip, const uint8_t *m, uint32_t len)
{
    if (mdns_step == MDNS_OFF || !my_ip[0] || len < 12) return;
    // (We never receive our own packets, but be sure)
    if (!memcmp(src_ip, my_ip, 4)) return;

    // ----- the questions, if any: is one of them for our name? -----
    uint32_t questions = be16(m + 4), pos = 12, asked = 0;
    // No honest packet has more than a handful
    if (questions > 16) questions = 16;
    while (questions--) {
        int same = same_name(m, len, pos, labels);
        pos = skip_name(m, len, pos);
        // After the name: 2 bytes type, 2 bytes class
        if (pos + 4 > len) return;
        uint32_t type = be16(m + pos);
        // The top bit of the class is a flag, not part of it
        uint32_t class = be16(m + pos + 2) & 0x7FFF;
        pos += 4;
        // Type 1 = IPv4 address, 28 = IPv6 address, 255 = anything
        if (same && class == 1 && (type == 1 || type == 28 || type == 255))
            asked = 1;
    }

    // Top flag bit clear = this packet is a question
    if (!(m[2] & 0x80)) {
        if (!asked) return;
        if (mdns_step == MDNS_READY) {
            // The name is ours: answer
            mdns_announce();
        } else if (be16(m + 8) > 0 && memcmp(src_ip, my_ip, 4) > 0) {
            // We are still probing, and so are they: a question
            // with an authority record is a probe (an ordinary
            // lookup has none). The higher IP address keeps the
            // name. memcmp compares the 4 bytes in order, so "> 0"
            // means theirs is higher: we give way. If ours is
            // higher we do nothing, and they give way.
            name_taken();
        }
        return;
    }

    // ----- an answer: does any record in it carry our name? -----
    // All three kinds of record are laid out the same way, so they
    // can be walked as one list.
    uint32_t records = be16(m + 6) + be16(m + 8) + be16(m + 10);
    if (records > 32) records = 32;
    while (records-- && pos < len) {
        int same = same_name(m, len, pos, labels);
        pos = skip_name(m, len, pos);
        // After the name: type, class, time to live, data length
        if (pos + 10 > len) return;
        uint32_t type = be16(m + pos), rdlen = be16(m + pos + 8);
        const uint8_t *data = m + pos + 10;
        pos += 10 + rdlen;
        if (pos > len) return;
        if (!same) continue;
        // Our name with our own address: that is our own record
        // coming back to us (some routers repeat mDNS packets from
        // one network to another). Not a conflict.
        if (type == 1 && rdlen == 4 && !memcmp(data, my_ip, 4)) continue;

        if (mdns_step == MDNS_PROBING) {
            // Someone answers to the name we were asking about
            name_taken();
            return;
        }
        // The name is in use by us, and by someone else too, at a
        // different address. Same tie-break as for probes: the
        // higher address keeps it.
        if (type == 1 && rdlen == 4 && memcmp(data, my_ip, 4) > 0) {
            name_taken();
            return;
        }
    }
}
