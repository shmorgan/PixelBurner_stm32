// web.c - the built-in web pages
//
// A very small web server on port 80, with three addresses:
//
//   GET  /         status page (reloads itself every 2 seconds)
//   GET  /config   the settings form
//   POST /save     the form's answer: check, store, restart
//
// HOW IT GETS AWAY WITHOUT REAL TCP
//   TCP normally tracks each connection: what was sent, what was
//   acknowledged, what to send again. For a one-request page we
//   don't need to. Every packet from the browser already tells us
//   which sequence numbers to use in the reply, so we keep no
//   memory of connections at all ("stateless").
//
//   browser: SYN              we: SYN+ACK       (connection opens)
//   browser: ACK, "GET / ..." we: page ... +FIN (send and close)
//   browser: FIN              we: ACK           (done)
//
//   A page larger than one packet is simply sent as several
//   packets one after another. The price of being stateless: a
//   lost packet is never sent again, and the browser would have
//   to reload. On a local network that almost never happens.
//
// HOW THE FORM COMES BACK
//   The browser sends the form as text such as
//       cfg=1&dhcp=0&ip=192.168.1.50&px=30&pin=2
//   after the HTTP headers. It may arrive in the same packet as
//   the headers or in the next one. We don't track connections,
//   so we recognise the form by its first field, "cfg=1&", which
//   is always sent first, wherever it turns up.
//
// There is no password: anyone on the network can change the
// settings. Only use it on a network you trust.

#include "board.h"
#include "config.h"
#include "net.h"
#include "ntp.h"
#include "pixel.h"
#include "sacn.h"
#include "web.h"

// TCP flag bits
#define TCP_FIN  0x01
#define TCP_SYN  0x02
#define TCP_RST  0x04
#define TCP_PSH  0x08
#define TCP_ACK  0x10
#define TCP_HDRS 54      // Ethernet 14 + IP 20 + TCP 20
#define TCP_MSS  1460    // most page bytes that fit in one packet

// The biggest page: about 1.5 KB of text, 32 bytes per pixel for
// the preview (170 pixels = 5.4 KB) and the 500-character log.
#define PAGE_MAX 8192

// Sent at the top of every page: the HTTP header, a blank line,
// then the start of the HTML.
#define HTTP_OK  "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n" \
                 "Cache-Control: no-store\r\nConnection: close\r\n\r\n" \
                 "<!doctype html>"
#define PAGE_TOP "<meta name=viewport content='width=device-width'>" \
                 "<title>" HOST_NAME "</title>" \
                 "<body style='font-family:sans-serif'>"

// The page is built here first, then sent in packet-sized pieces
static char     page[PAGE_MAX];
static uint32_t page_len;        // characters written so far

// ==================== WRITING A PAGE ====================

// Append text to the page (never past the end of the buffer)
static void web(const char *s)
{
    while (*s && page_len < PAGE_MAX) page[page_len++] = *s++;
}

// Append a decimal number
static void web_num(uint32_t v)
{
    char t[11];
    int n = 10;
    t[10] = 0;
    // Collect digits from right to left
    do { t[--n] = '0' + v % 10; v /= 10; } while (v);
    web(t + n);
}

// Append a number that may be negative, such as -300
static void web_int(int32_t v)
{
    if (v < 0) { web("-"); v = -v; }
    web_num(v);
}

// Append a number as exactly two digits: 7 becomes "07"
static void web_2d(uint32_t v)
{
    char t[3] = { '0' + v / 10 % 10, '0' + v % 10, 0 };
    web(t);
}

// Append a byte as two hex digits: 255 becomes "FF"
static void web_hex(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    char t[3] = { hex[v >> 4], hex[v & 15], 0 };
    web(t);
}

// Append an IP address as 192.168.1.50
static void web_ip(const uint8_t *ip)
{
    for (int i = 0; i < 4; i++) {
        if (i) web(".");
        web_num(ip[i]);
    }
}

// ==================== THE STATUS PAGE ====================

static void page_status(void)
{
    // The "refresh" tag makes the browser reload every 2 s.
    // The <style> line turns every <i> into a small color square.
    web(HTTP_OK "<meta http-equiv=refresh content=2>" PAGE_TOP
        "<style>i{display:inline-block;width:12px;height:12px;"
        "margin:1px;border:1px solid #999}</style>"
        "<h2>" HOST_NAME "</h2><p><a href=/config>Settings</a>"
        "<p>State: <b>");
    if (pixel_state() == PIXEL_WAIT_IP)    web("waiting for IP");
    else if (pixel_state() != PIXEL_LIVE)  web("starting");
    else if (sacn_active)                  web("receiving sACN");
    else                                   web("listening, no data");

    // ----- network -----
    web("</b><p>IP ");
    web_ip(my_ip);
    web(cfg.use_dhcp ? " (DHCP)" : " (static)");
    web("<br>Name " HOST_NAME ".local<br>MAC ");
    for (int i = 0; i < 6; i++) {
        if (i) web(":");
        web_hex(my_mac[i]);
    }
    web("<br>Link ");
    web(phy_status & 0x0008 ? "100" : "10");
    web(phy_status & 0x0010 ? " Mbit full duplex" : " Mbit half duplex");

    // ----- clock -----
    clock_time_t now;
    web("<br>Time ");
    if (clock_now(&now)) {
        web_num(now.year);  web("-");
        web_2d(now.month);  web("-");
        web_2d(now.day);    web(" ");
        web_2d(now.hour);   web(":");
        web_2d(now.min);    web(":");
        web_2d(now.sec);
        // The time zone, written like UTC-5:00
        int32_t tz = cfg.tz_minutes;
        web(tz < 0 ? " (UTC-" : " (UTC+");
        if (tz < 0) tz = -tz;
        web_num(tz / 60);   web(":");
        web_2d(tz % 60);    web(")");
        // The clock kept running through a restart, but has not
        // been compared with the time server since
        if (!ntp_sync_sec) web(", not yet checked by NTP");
    } else if (!clock_running()) {
        web("clock crystal starting");
    } else {
        web("not set, waiting for NTP");
    }

    // ----- counters -----
    web("<br>Uptime ");         web_num(uptime_sec);  web(" s");
    web("<br>Universe ");       web_num(SACN_UNIVERSE);
    web("<br>Pixels ");         web_num(cfg.num_pixels);
    web(" on pin ");            web(pixel_pin_name(cfg.pin));
    web("<br>Frames ");         web_num(frame_count);
    web("<br>sACN packets ");   web_num(sacn_count);
    web("<br>Updates/s ");      web_num(sacn_fps);

    // ----- one small square per pixel, in its sACN color -----
    // Written as a CSS color: #RRGGBB in hex
    web("<h3>Pixels</h3><p>");
    for (uint32_t n = 0; n < cfg.num_pixels; n++) {
        web("<i style=background:#");
        for (int k = 0; k < 3; k++) web_hex(sacn_channels[3 * n + k]);
        web("></i>");
    }
    web("<h3>Events</h3><pre>");
    web(event_log);
    web("</pre>");
}

// ==================== THE SETTINGS FORM ====================

// One text box holding an IP address
static void field_ip(const char *label, const char *name,
                     const uint8_t *ip)
{
    web("<p>");  web(label);
    web("<br><input name=");  web(name);
    web(" value=");  web_ip(ip);  web(">");
}

// One number box with a lowest and highest allowed value. The
// browser enforces the range, and read_form() checks it again.
static void field_num(const char *label, const char *name,
                      int32_t min, int32_t max, int32_t value)
{
    web("<p>");  web(label);
    web("<br><input type=number name=");  web(name);
    web(" min=");  web_int(min);
    web(" max=");  web_int(max);
    web(" value=");  web_int(value);  web(">");
}

static void page_config(void)
{
    // The hidden "cfg" field comes first on purpose: it is how
    // web_handle_tcp() recognises the form when it comes back.
    web(HTTP_OK PAGE_TOP "<h2>" HOST_NAME " settings</h2>"
        "<form method=post action=/save>"
        "<input type=hidden name=cfg value=1>"
        "<p>IP address<br><select name=dhcp><option value=1");
    // "selected" marks the choice currently in use
    if (cfg.use_dhcp) web(" selected");
    web(">DHCP (automatic)<option value=0");
    if (!cfg.use_dhcp) web(" selected");
    web(">Static (use the three boxes below)</select>");

    field_ip("Static IP address", "ip", cfg.ip);
    field_ip("Netmask", "mask", cfg.mask);
    field_ip("Gateway (router)", "gw", cfg.gateway);

    field_num("Number of pixels", "px", 1, MAX_PIXELS, cfg.num_pixels);

    // Only pins that can really drive a strip are offered: the
    // list comes straight from the table in pixel.c
    web("<p>Pixel data output pin<br><select name=pin>");
    for (uint32_t i = 0; i < pixel_pin_count(); i++) {
        web("<option value=");  web_num(i);
        if (i == cfg.pin) web(" selected");
        web(">");  web(pixel_pin_name(i));
    }
    web("</select>");

    field_ip("Time server (NTP) IP address, 0.0.0.0 = off", "ntp",
             cfg.ntp);
    field_num("Time zone: minutes ahead of UTC (-300 = UTC-5:00)",
              "tz", -720, 840, cfg.tz_minutes);

    web("<p><input type=submit value='Save and restart'></form>"
        "<p>The board restarts to apply new settings."
        "<p>Locked out? Hold the blue USER button while pressing "
        "the black RESET button to return to factory settings."
        "<p><a href=/>Back to status</a>");
}

// ==================== READING THE FORM ====================

/*
 * Find one field in form text such as "cfg=1&ip=10.0.0.5&px=30".
 *
 * Inputs : b, blen - the form text
 *          name    - the field to look for, such as "ip"
 *          vlen    - set to the length of the value found
 * Returns: pointer to the value, or 0 if the field is missing
 */
static const char *form_value(const char *b, uint32_t blen,
                              const char *name, uint32_t *vlen)
{
    uint32_t nlen = strlen(name), i = 0;
    // i is always at the first character of a "name=value" pair
    while (i < blen) {
        // Find where this pair ends: at '&', a space or line end
        uint32_t end = i;
        while (end < blen && b[end] != '&' && (uint8_t)b[end] > ' ') end++;
        // Is it "name=" exactly? (not just a name ending the same)
        if (end - i > nlen && b[i + nlen] == '=' &&
            !memcmp(b + i, name, nlen)) {
            *vlen = end - (i + nlen + 1);
            return b + i + nlen + 1;
        }
        // No '&' here means that was the last pair
        if (end >= blen || b[end] != '&') break;
        i = end + 1;
    }
    return 0;
}

/*
 * Read a whole number such as "30" or "-300" from a form field.
 *
 * Returns: 1 if the field exists and holds only a number
 */
static int form_num(const char *b, uint32_t blen, const char *name,
                    int32_t *out)
{
    uint32_t n, v = 0;
    const char *s = form_value(b, blen, name, &n);
    if (!s) return 0;
    // An optional minus sign first
    int negative = n && *s == '-';
    if (negative) { s++; n--; }
    // 1 to 5 digits and nothing else
    if (n < 1 || n > 5) return 0;
    while (n--) {
        if (*s < '0' || *s > '9') return 0;
        v = v * 10 + (*s++ - '0');
    }
    *out = negative ? -(int32_t)v : (int32_t)v;
    return 1;
}

/*
 * Read an IP address such as "192.168.1.50" from a form field.
 *
 * Returns: 1 if the field holds four numbers 0-255 with dots
 */
static int form_ip(const char *b, uint32_t blen, const char *name,
                   uint8_t *ip)
{
    uint32_t n;
    uint8_t  result[4];
    const char *s = form_value(b, blen, name, &n);
    if (!s) return 0;
    for (int part = 0; part < 4; part++) {
        // Up to three digits
        uint32_t v = 0, digits = 0;
        while (n && *s >= '0' && *s <= '9' && digits < 3) {
            v = v * 10 + (*s++ - '0');
            n--;
            digits++;
        }
        if (!digits || v > 255) return 0;
        result[part] = v;
        // A dot must follow each of the first three numbers
        if (part < 3) {
            if (!n || *s != '.') return 0;
            s++;
            n--;
        }
    }
    // Nothing may be left over after the fourth number
    if (n) return 0;
    memcpy(ip, result, 4);
    return 1;
}

/*
 * Turn the form text into a settings record, checking everything.
 * Never trust what arrives from the network: a browser normally
 * sends sensible values, but anything can send a packet.
 *
 * Inputs : b, blen - the form text
 *          n       - the record to fill in
 * Returns: 0 if all is well, or the name of the bad field
 */
static const char *read_form(const char *b, uint32_t blen, config_t *n)
{
    int32_t v;

    if (!form_num(b, blen, "dhcp", &v) || v < 0 || v > 1)
        return "IP address choice";
    n->use_dhcp = v;
    if (!form_ip(b, blen, "ip", n->ip))        return "static IP address";
    if (!form_ip(b, blen, "mask", n->mask))    return "netmask";
    if (!form_ip(b, blen, "gw", n->gateway))   return "gateway";
    if (!form_num(b, blen, "px", &v) || v < 1 || v > MAX_PIXELS)
        return "number of pixels";
    n->num_pixels = v;
    if (!form_num(b, blen, "pin", &v) || v < 0 ||
        v >= (int32_t)pixel_pin_count())
        return "output pin";
    n->pin = v;
    if (!form_ip(b, blen, "ntp", n->ntp))      return "time server";
    if (!form_num(b, blen, "tz", &v) || v < -720 || v > 840)
        return "time zone";
    n->tz_minutes = v;
    // The one check left is in config_valid(): a static address
    // must be a real host address, not 0.x, 127.x or multicast
    if (!config_valid(n)) return "static IP address";
    return 0;
}

// Where the browser should go once the board has restarted
static void web_new_address(const config_t *n)
{
    if (!n->use_dhcp) {
        // Static: we know exactly where the board will be
        web("http://");  web_ip(n->ip);  web("/");
    } else if (cfg.use_dhcp) {
        // DHCP before and after: the same address as now works
        web("/");
    } else {
        // Switching to DHCP: the number is unknown, use the name
        web("http://" HOST_NAME ".local/");
    }
}

/*
 * Handle a submitted settings form and write the answer page.
 *
 * Inputs : b, blen - the form text, starting at "cfg=1&"
 * Returns: 1 if new settings were stored and the board must
 *          restart, 0 if nothing changed
 */
static int page_save(const char *b, uint32_t blen)
{
    // Start from the current settings and overwrite from the form
    config_t n = cfg;
    const char *bad = read_form(b, blen, &n);

    web(HTTP_OK);
    if (bad) {
        web(PAGE_TOP "<h2>Not saved</h2><p>Please check the ");
        web(bad);
        web(".<p><a href=/config>Back to settings</a>");
        return 0;
    }
    // Nothing different? Then don't wear the flash or restart.
    // (This also makes a repeated request harmless.)
    if (!memcmp(&n, &cfg, sizeof n)) {
        web(PAGE_TOP "<h2>No changes</h2>"
            "<p>These settings are already in use."
            "<p><a href=/>Back to status</a>");
        return 0;
    }
    // Store them. The board freezes for 1-2 s while flash erases.
    print("Settings: saving to flash\r\n");
    if (!config_save(&n)) {
        print("Settings: flash write FAILED\r\n");
        web(PAGE_TOP "<h2>Not saved</h2>"
            "<p>Writing to flash memory failed."
            "<p><a href=/config>Back to settings</a>");
        return 0;
    }
    // Stored. This page reloads itself at the board's new address
    // after 10 seconds, once the restart is over.
    web("<meta http-equiv=refresh content='10;url=");
    web_new_address(&n);
    web("'>" PAGE_TOP "<h2>Saved</h2><p>The board is restarting. "
        "This page will move on in 10 seconds, or go to <a href='");
    web_new_address(&n);
    web("'>the status page</a> yourself.");
    return 1;
}

// ==================== TCP ====================

// TCP's checksum also covers the two IP addresses, the protocol
// number and the TCP length (the "pseudo header").
static uint16_t tcp_checksum(const uint8_t *ip, uint32_t tcp_len)
{
    // Protocol 6 plus the length...
    uint32_t sum = 6 + tcp_len;
    // ...plus both IP addresses (bytes 12-19 of the IP header)
    for (int i = 12; i < 20; i += 2) sum += be16(ip + i);
    // ...plus the TCP header and data as 16-bit words
    const uint8_t *t = ip + 20;
    for (uint32_t i = 0; i + 1 < tcp_len; i += 2) sum += be16(t + i);
    // A leftover odd byte counts as the high half
    if (tcp_len & 1) sum += t[tcp_len - 1] << 8;
    // Fold any carry back into the low 16 bits
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    return (uint16_t)~sum;
}

/*
 * Send one TCP segment back to whoever sent frame f.
 * Any page text must already be at tx_buf + TCP_HDRS.
 *
 * Inputs : f     - the frame we are answering
 *          rt    - the TCP header inside that frame
 *          flags - TCP_... bits for our segment
 *          seq   - sequence number of our first data byte
 *          ack   - the next byte we expect from them
 *          dlen  - bytes of data
 */
static void tcp_reply(const uint8_t *f, const uint8_t *rt, uint8_t flags,
                      uint32_t seq, uint32_t ack, uint32_t dlen)
{
    uint32_t hlen = 20;
    // Back to the MAC address the frame came from
    eth_header(f + 6, 0x0800);
    uint8_t *ip = tx_buf + 14, *t = ip + 20;
    // Clear both headers (the data after them is left alone)
    memset(ip, 0, 40);
    memcpy(t, rt + 2, 2);            // our port = their destination
    memcpy(t + 2, rt, 2);            // their port
    put32(t + 4, seq);
    put32(t + 8, ack);
    if (flags & TCP_SYN) {           // tell them our segment size
        t[20] = 2; t[21] = 4;
        put16(t + 22, TCP_MSS);
        hlen = 24;
    }
    t[12] = (hlen / 4) << 4;         // header length in words
    t[13] = flags;
    put16(t + 14, 4096);             // receive window
    ip[0] = 0x45;                    // IPv4, 20-byte header
    put16(ip + 2, 20 + hlen + dlen);
    ip[6] = 0x40;                    // don't fragment
    ip[8] = 64;                      // time to live
    ip[9] = 6;                       // protocol 6 = TCP
    memcpy(ip + 12, my_ip, 4);
    memcpy(ip + 16, f + 26, 4);
    put16(ip + 10, checksum(ip, 20));
    put16(t + 16, tcp_checksum(ip, hlen + dlen));
    eth_send(14 + 20 + hlen + dlen);
}

/*
 * Send the finished page, in as many segments as it needs, and
 * close the connection with the last one.
 *
 * Inputs : f, rt - the frame we are answering and its TCP header
 *          seq   - sequence number for the first page byte
 *          ack   - the next byte we expect from the browser
 */
static void tcp_send_page(const uint8_t *f, const uint8_t *rt,
                          uint32_t seq, uint32_t ack)
{
    uint32_t sent = 0;
    do {
        // Take the next piece, at most one segment's worth
        uint32_t n = page_len - sent;
        if (n > TCP_MSS) n = TCP_MSS;
        memcpy(tx_buf + TCP_HDRS, page + sent, n);
        // The last piece carries FIN: "that was everything"
        uint8_t flags = TCP_ACK;
        if (sent + n == page_len) flags |= TCP_PSH | TCP_FIN;
        // Each segment's sequence number is where its data starts
        tcp_reply(f, rt, flags, seq + sent, ack, n);
        sent += n;
    } while (sent < page_len);
}

// Does the data begin with this text?
static int starts_with(const char *d, uint32_t dlen, const char *s)
{
    uint32_t n = strlen(s);
    return dlen >= n && !memcmp(d, s, n);
}

// Find text anywhere in the data. Returns where, or 0.
static const char *find_text(const char *d, uint32_t dlen, const char *s)
{
    uint32_t n = strlen(s);
    for (uint32_t i = 0; i + n <= dlen; i++)
        if (!memcmp(d + i, s, n)) return d + i;
    return 0;
}

/*
 * Handle a TCP segment addressed to us.
 *
 * Inputs : f   - received frame
 *          len - its length
 */
void web_handle_tcp(const uint8_t *f, uint32_t len)
{
    // Must be for our IP address
    if (!my_ip[0] || memcmp(f + 30, my_ip, 4)) return;
    // IP header length and total length, with sanity checks
    uint32_t ihl = (f[14] & 0x0F) * 4, total = be16(f + 16);
    if (ihl < 20 || total < ihl + 20 || 14 + total > len) return;

    // The TCP header follows the IP header
    const uint8_t *t = f + 14 + ihl;
    uint32_t doff = (t[12] >> 4) * 4;            // TCP header length
    if (doff < 20 || ihl + doff > total) return;
    if (be16(t + 2) != 80) return;               // web port only

    const char *d = (const char *)(t + doff);    // the data, if any
    uint32_t dlen = total - ihl - doff;          // bytes of data
    uint32_t seq = be32(t + 4), ack = be32(t + 8);
    uint8_t flags = t[13];

    if (flags & TCP_RST) return;
    if (flags & TCP_SYN) {
        // Our starting sequence number can be anything
        tcp_reply(f, t, TCP_SYN | TCP_ACK, 0x10000000 + seq, seq + 1, 0);
        return;
    }
    if (!dlen) {
        // No data. A FIN gets acknowledged, a plain ACK needs nothing
        if (flags & TCP_FIN) tcp_reply(f, t, TCP_ACK, ack, seq + 1, 0);
        return;
    }

    // ----- a request: build the answer page -----
    const char *form;
    int restart = 0;
    page_len = 0;
    if (starts_with(d, dlen, "GET / ")) {
        page_status();
    } else if (starts_with(d, dlen, "GET /config ")) {
        page_config();
    } else if ((form = find_text(d, dlen, "cfg=1&"))) {
        // The settings form, wherever in the segment it starts
        restart = page_save(form, dlen - (form - d));
    } else if (starts_with(d, dlen, "POST /save ")) {
        // Headers only: the form text follows in the next segment.
        // Acknowledge these bytes and wait for it.
        tcp_reply(f, t, TCP_ACK, ack, seq + dlen, 0);
        return;
    } else {
        // Anything else (such as /favicon.ico): 404 and close
        web("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n"
            "Connection: close\r\n\r\n");
    }
    // Our data starts at the number the browser said it expects
    // next; we acknowledge everything it just sent
    tcp_send_page(f, t, ack, seq + dlen);

    if (restart) {
        // Give the last packet a moment to leave, then restart
        // so that the new settings take effect
        print("Settings saved, restarting\r\n");
        delay(500000);
        system_reset();
    }
}
