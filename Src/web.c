// web.c - the built-in web pages
//
// A very small web server on port 80. Every page has the same
// four tabs across the top: Status, Stats, Settings, About.
//
//   GET  /              status page (reloads itself every 2 seconds)
//   GET  /stats         counters: packets per second, drops, timeouts
//                       ... (reloads itself every 2 seconds too)
//   GET  /stats?reset   sets those counters to 0, then goes back
//   GET  /config        the settings form
//   POST /save          the form's answer: check, store, start using
//   GET  /about         the About tab: the program's version, a
//                       link to its repository, then doc/overview.md
//   GET  /overview.md   that document's text, handed out in parts
//
// FILES BUILT INTO THE PROGRAM
//   The About tab needs two files: doc/overview.md (the document)
//   and Src/about.html (the page that displays it). The board has
//   no disk, so the assembler copies both files into the program
//   when it is built. See "FILES" further down.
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
//       cfg=1&dhcp=0&ip=192.168.1.50&u1=10&px1=300&pin1=0&ntp1=pool.ntp.org
//   after the HTTP headers. It may arrive in the same packet as
//   the headers or in the next one. We don't track connections,
//   so we recognise the form by its first field, "cfg=1&", which
//   is always sent first, wherever it turns up.
//
// There is no password: anyone on the network can change the
// settings. Only use it on a network you trust.

#include "board.h"
#include "config.h"
#include "dns.h"
#include "net.h"
#include "ntp.h"
#include "pixel.h"
#include "sacn.h"
#include "version.h"
#include "web.h"

// TCP flag bits
#define TCP_FIN  0x01
#define TCP_SYN  0x02
#define TCP_RST  0x04
#define TCP_PSH  0x08
#define TCP_ACK  0x10
#define TCP_HDRS 54      // Ethernet 14 + IP 20 + TCP 20
#define TCP_MSS  1460    // most page bytes that fit in one packet

// The biggest page: about 3 KB of text, 6 characters per pixel
// for the preview (2 x 1000 pixels = 12 KB) and the 500-character
// log. A page that still grew too long would just be cut short.
#define PAGE_MAX 16384

// Sent at the top of every page: the HTTP header, a blank line,
// then the start of the HTML.
#define HTTP_OK  "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n" \
                 "Cache-Control: no-store\r\nConnection: close\r\n\r\n" \
                 "<!doctype html>"
// It comes in two parts, because the board's name goes in between
// as the title, and the name is not fixed (see host_name in dns.h).
// The <style> part draws the links inside <nav> as a row of tabs.
// The tab of the page being shown has class "on": white, bold, and
// joined to the page below it.
#define PAGE_TOP "<meta name=viewport content='width=device-width'>" \
                 "<title>"
#define PAGE_TOP2 "</title>" \
                 "<body style='font-family:sans-serif'>" \
                 "<style>nav{border-bottom:1px solid #999;margin-bottom:1em}" \
                 "nav a{display:inline-block;position:relative;top:1px;" \
                 "padding:6px 14px;margin-right:4px;border:1px solid #999;" \
                 "border-radius:6px 6px 0 0;background:#eee;color:#000;" \
                 "text-decoration:none}" \
                 "nav a.on{background:#fff;border-bottom-color:#fff;" \
                 "font-weight:bold}</style>"

// The tabs, in the order they appear
enum { TAB_STATUS, TAB_STATS, TAB_SETTINGS, TAB_ABOUT, TAB_COUNT };

// How much of the document one request for /overview.md returns:
// eight full packets. Small enough that any browser accepts it in
// one go (see "HOW IT GETS AWAY WITHOUT REAL TCP" above: we cannot
// wait for the browser to make room, or send anything twice).
#define DOC_PART (8 * TCP_MSS)

// ==================== FILES ====================
//
// ".incbin" tells the assembler: copy this file's bytes into the
// program right here. A label before and after each file gives us
// its start and end address. The files land in ".rodata", the
// read-only data that is stored in flash next to the code.
// (The file names are relative to the project folder, which
// CMakeLists.txt adds to the search path.)
__asm__(
    ".pushsection .rodata.files\n"
    "overview_md:      .incbin \"doc/overview.md\"\n"
    "overview_md_end:\n"
    "about_html:       .incbin \"Src/about.html\"\n"
    "about_html_end:\n"
    ".popsection\n"
);
// The same labels, as C sees them
extern const char overview_md[], overview_md_end[];
extern const char about_html[], about_html_end[];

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

// Append a byte as two hex digits: 255 becomes "FF". The pixel
// preview calls this thousands of times per page, so it writes
// straight into the page instead of going through web().
static void web_hex(uint8_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    if (page_len + 2 > PAGE_MAX) return;
    page[page_len++] = hex[v >> 4];
    page[page_len++] = hex[v & 15];
}

// Append an IP address as 192.168.1.50
static void web_ip(const uint8_t *ip)
{
    for (int i = 0; i < 4; i++) {
        if (i) web(".");
        web_num(ip[i]);
    }
}

// Append text that came from the network, such as the name a
// lighting program gives itself. It could hold anything at all,
// including the characters that mean something in HTML. Never
// trust it: only plain printable characters are passed on, and
// every other one becomes a question mark.
static void web_safe(const char *s)
{
    for (; *s && page_len < PAGE_MAX; s++) {
        char c = *s;
        // Outside space (32) to '~' (126) are control codes and
        // the bytes of non-English letters
        if (c < ' ' || c > '~' || c == '<' || c == '>' || c == '&' ||
            c == '"' || c == '\'')
            c = '?';
        page[page_len++] = c;
    }
}

/*
 * Write what every page begins with: the title, the board's name
 * and the row of tabs.
 *
 * Inputs : tab - which tab this page is (TAB_...), drawn as selected
 */
static void page_top(int tab)
{
    static const char *const name[TAB_COUNT] =
        { "Status", "Stats", "Settings", "About" };
    static const char *const link[TAB_COUNT] =
        { "/", "/stats", "/config", "/about" };

    // The name appears twice: as the browser tab's title, and as
    // the heading at the top of the page
    web(PAGE_TOP);          web(host_name);
    web(PAGE_TOP2 "<h2>");  web(host_name);
    web("</h2><nav>");
    for (int i = 0; i < TAB_COUNT; i++) {
        web("<a href=");  web(link[i]);
        if (i == tab) web(" class=on");
        web(">");  web(name[i]);  web("</a>");
    }
    web("</nav>");
}

// ==================== THE STATUS PAGE ====================

static void page_status(void)
{
    // The "refresh" tag makes the browser reload every 2 s.
    // The <style> line turns every <i> into a small color square.
    //
    // The <script> is the one piece of program the BROWSER runs.
    // With up to 2000 pixels, sending a complete HTML square for
    // each (about 32 characters) would make the page 64 KB. So we
    // send only the colors, 6 hex digits per pixel, as one long
    // text, and this little function px() turns each group of 6
    // into a square on the browser's side.
    web(HTTP_OK "<meta http-equiv=refresh content=2>");
    page_top(TAB_STATUS);
    web("<style>i{display:inline-block;width:12px;height:12px;"
        "margin:1px;border:1px solid #999}</style>"
        "<script>function px(h){for(var i=0;i<h.length;i+=6)"
        "document.write('<i style=background:#'+h.substr(i,6)+'></i>')}"
        "</script>"
        "<p>State: <b>");
    if (pixel_state() == PIXEL_WAIT_IP)    web("waiting for IP");
    else if (pixel_state() != PIXEL_LIVE)  web("starting");
    else                                   web("running");

    // ----- network -----
    web("</b><p>IP ");
    web_ip(my_ip);
    web(cfg.use_dhcp ? " (DHCP)" : " (static)");
    // The name, which may carry a number if another board had it
    // first. It only counts once nobody has objected (see dns.c).
    web("<br>Name ");  web(host_name);  web(".local");
    if (!mdns_ready) web(" (not confirmed yet)");
    // The DNS server looks up the time servers' names
    web("<br>DNS server ");
    if (net_dns[0]) web_ip(net_dns);
    else            web("none");
    web("<br>MAC ");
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
        // How far local time is from UTC right now, written like
        // UTC-5:00. Daylight saving time is already included.
        int32_t tz = now.offset;
        web(tz < 0 ? " (UTC-" : " (UTC+");
        if (tz < 0) tz = -tz;
        web_num(tz / 60);   web(":");
        web_2d(tz % 60);
        if (now.dst) web(", daylight saving time");
        web(")");
        if (!ntp_sync_sec) {
            // The clock kept running through a restart, but has
            // not been compared with a time server since
            web(", not yet checked by NTP");
        } else if (cfg.ntp_host[ntp_source][0]) {
            // Which of the two time servers answered
            web(", set by ");  web(cfg.ntp_host[ntp_source]);
            if (ntp_source) web(" (the backup)");
        }
    } else if (!clock_running()) {
        web("clock crystal starting");
    } else {
        web("not set, waiting for NTP");
    }
    web("<br>Time zone ");  web(clock_zone_name(cfg.tz_zone));

    // (The counters of frames and packets are on the Stats tab.)
    web("<br>Uptime ");             web_num(uptime_sec);  web(" s");

    // ----- one section per output -----
    for (uint32_t n = 0; n < NUM_OUTPUTS; n++) {
        const output_cfg_t *o = &cfg.out[n];
        web("<h3>Output ");         web_num(n + 1);
        web("</h3><p>");            web_num(o->num_pixels);
        web(" pixels on pin ");     web(pixel_pin_name(o->pin));
        web("<br>Color order ");    web(pixel_order_name(o->order));
        // A long strip uses several universes in a row
        web("<br>Universes ");      web_num(o->universe);
        web(" to ");
        web_num(o->universe + config_universes(o) - 1);
        web("<br>sACN <b>");
        web(sacn_active[n] ? "receiving" : "no data");
        web("</b><br>sACN packets ");  web_num(sacn_count[n]);
        web("<br>Strip updates/s ");   web_num(pixel_fps[n]);

        // Synchronization (see "SYNC" in sacn.c). Three facts:
        // the sync universe the sender names in its data, whether
        // such data is arriving, and whether the sync packets are.
        web("<br>Sync universe ");
        if (sacn_sync_universe[n]) web_num(sacn_sync_universe[n]);
        else                       web("none (data is shown as it arrives)");
        web("<br>Sync-enabled data <b>");
        web(sacn_sync_data[n] ? "receiving" : "none");
        web("</b><br>Sync packets <b>");
        web(sacn_sync_packets[n] ? "receiving" : "none");
        web("</b>, ");  web_num(sacn_sync_count[n]);  web(" so far");

        // One small square per pixel, in its current color. Each
        // is sent as RRGGBB in hex; px() in the browser draws them.
        web("<p><script>px('");
        const uint8_t *rgb = pixel_levels[n];
        for (uint32_t i = 0; i < o->num_pixels * 3u; i++) web_hex(rgb[i]);
        web("')</script>");
    }
    web("<h3>Events</h3><pre>");
    web(event_log);
    web("</pre>");
}

// ==================== THE STATS TAB ====================
//
// Counters: how much has arrived, how fast, and what went wrong.
// The counting itself is done where the events happen (main.c for
// the network, sacn.c for the lighting data, pixel.c for the
// strips). This page only reads the numbers and lays them out.

// When the counters were last set to 0, in seconds since start.
// (0 until that is first done: they count from power-on.)
static uint32_t stats_since_sec;
// Requests this web server has answered
static uint32_t web_requests;

// One row of a table of counters: what is counted, and the number
static void stat(const char *label, uint32_t v)
{
    web("<tr><td>");  web(label);  web("<td>");  web_num(v);
}

static void page_stats(void)
{
    // The kinds of frame main.c tells apart, in the same order as
    // the KIND_... list in net.h
    static const char *const kind_name[KIND_COUNT] = {
        "sACN", "Web pages (TCP)", "ARP", "Ping", "DHCP", "mDNS",
        "DNS", "NTP", "Everything else"
    };

    // Like the status page, this one reloads every 2 seconds.
    // The <style> line spaces the table columns out a little.
    web(HTTP_OK "<meta http-equiv=refresh content=2>");
    page_top(TAB_STATS);
    web("<style>td,th{padding:1px 18px 1px 0;text-align:left}</style>"
        "<p>Counting for ");
    web_num(uptime_sec - stats_since_sec);
    web(" s. <a href=/stats?reset>Set all counters to 0</a>");

    // ----- the network as a whole -----
    web("<h3>Network</h3><table>");
    stat("Frames received", net_stats.rx_frames);
    stat("Frames received per second", net_stats.rx_rate);
    stat("Frames sent", net_stats.tx_frames);
    // Lost before the program ever saw them. The first of the two
    // is the one to watch: it means the board could not keep up.
    stat("Dropped: all receive buffers were full", net_stats.rx_missed);
    stat("Dropped: the MAC's own buffer overflowed",
         net_stats.rx_overflow);
    stat("Damaged on the cable (CRC errors)", net_stats.rx_crc);
    stat("Received but unusable", net_stats.rx_bad);
    stat("Sends that failed", net_stats.tx_failed);
    stat("Receive interrupts", rx_irq_count);
    stat("Longest pass of the main loop, ms", net_stats.loop_max_ms);
    stat("Web requests answered", web_requests);
    web("</table>");

    // ----- what the frames were -----
    // "Everything else" is traffic the board has no use for. A lot
    // of it means the network is sending us other devices' chatter.
    web("<h3>Frames received, by kind</h3><table>");
    for (int k = 0; k < KIND_COUNT; k++)
        stat(kind_name[k], net_stats.kind[k]);
    web("</table>");

    // ----- sACN as a whole -----
    web("<h3>sACN</h3><table>");
    stat("sACN packets received", sacn_stats.packets);
    stat("For universes that no output uses", sacn_stats.other);
    stat("Ignored (previews, universe lists, special data)",
         sacn_stats.ignored);
    web("</table>");

    // ----- one section per output -----
    for (uint32_t n = 0; n < NUM_OUTPUTS; n++) {
        const output_cfg_t *o = &cfg.out[n];
        web("<h3>Output ");  web_num(n + 1);  web("</h3><table>");
        stat("sACN packets used", sacn_count[n]);
        stat("sACN packets per second", sacn_stats.rate[n]);
        stat("Data timeouts (the strip went dark)",
             sacn_stats.timeouts[n]);
        stat("Sync packets", sacn_sync_count[n]);
        stat("Sync timeouts", sacn_stats.sync_timeouts[n]);
        stat("Strip updates sent", pixel_sent[n]);
        stat("Strip updates per second", pixel_fps[n]);
        stat("Updates merged (the strip was still busy)",
             pixel_merged[n]);
        stat("Strip updates that failed", pixel_faults[n]);
        web("</table>");

        // One row for each universe the output uses. "Lost" and
        // "out of order" come from the packets' sequence numbers
        // (see "SEQUENCE NUMBERS" in sacn.c).
        web("<p><table><tr><th>Universe<th>Packets<th>Per second"
            "<th>Lost<th>Out of order<th>Priority<th>Sender");
        for (uint32_t k = 0; k < config_universes(o); k++) {
            const sacn_universe_t *u = &sacn_stats.universe[n][k];
            web("<tr><td>");  web_num(o->universe + k);
            web("<td>");      web_num(u->packets);
            web("<td>");      web_num(u->rate);
            web("<td>");      web_num(u->lost);
            web("<td>");      web_num(u->out_of_order);
            if (!u->seen) {
                // Nothing has arrived for this universe yet
                web("<td>-<td>none yet");
                continue;
            }
            web("<td>");      web_num(u->priority);
            // The sender's own name, then its IP address. The name
            // comes from the network, so it goes through web_safe().
            web("<td>");      web_safe(u->name);
            web(" (");        web_ip(u->source);  web(")");
        }
        web("</table>");
    }
}

/*
 * "Set all counters to 0" was clicked: do it, and send the browser
 * straight back to the Stats tab.
 *
 * The answer is not a page but a "redirect": it tells the browser
 * to fetch /stats instead. That matters, because the Stats page
 * reloads itself every 2 seconds. If the browser stayed on the
 * address /stats?reset, every reload would clear the counters again.
 */
static void page_stats_reset(void)
{
    net_stats_reset();
    sacn_stats_reset();
    pixel_stats_reset();
    web_requests = 0;
    stats_since_sec = uptime_sec;
    web("HTTP/1.1 303 See Other\r\nLocation: /stats\r\n"
        "Content-Length: 0\r\nConnection: close\r\n\r\n");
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

// One text box for a short text such as a server name. The text
// only ever holds letters, digits, dots and dashes (see
// config_host_ok), so it can go into the page as it is.
static void field_text(const char *label, const char *name,
                       const char *text)
{
    web("<p>");  web(label);
    web("<br><input size=40 maxlength=");  web_num(HOST_TEXT_MAX - 1);
    web(" name=");  web(name);
    web(" value='");  web(text);  web("'>");
}

/*
 * Make the name of a per-output form field: the base name with
 * the output number on the end, such as "px" + output 2 = "px2".
 *
 * Inputs : base - "u", "px", "pin" or "ord"
 *          n    - output number, counting from 0
 * Returns: the name. It is kept in one shared buffer, so use it
 *          before calling this again.
 */
static const char *field_name(const char *base, int n)
{
    static char name[8];
    uint32_t len = strlen(base);
    memcpy(name, base, len);
    name[len] = '1' + n;
    name[len + 1] = 0;
    return name;
}

static void page_config(void)
{
    // The hidden "cfg" field comes first on purpose: it is how
    // web_handle_tcp() recognises the form when it comes back.
    web(HTTP_OK);
    page_top(TAB_SETTINGS);
    web("<form method=post action=/save>"
        "<input type=hidden name=cfg value=1>"
        "<h3>Network</h3>"
        "<p>IP address<br><select name=dhcp><option value=1");
    // "selected" marks the choice currently in use
    if (cfg.use_dhcp) web(" selected");
    web(">DHCP (automatic)<option value=0");
    if (!cfg.use_dhcp) web(" selected");
    web(">Static (use the four boxes below)</select>");

    field_ip("Static IP address", "ip", cfg.ip);
    field_ip("Netmask", "mask", cfg.mask);
    field_ip("Gateway (router)", "gw", cfg.gateway);
    field_ip("DNS server, which looks up the time servers' names "
             "(often the router again)", "dns", cfg.dns);

    // The same four settings for each output. Their field names
    // end in the output number: u1, px1, pin1, ord1, then u2 ...
    for (int n = 0; n < NUM_OUTPUTS; n++) {
        const output_cfg_t *o = &cfg.out[n];
        web("<h3>Output ");  web_num(n + 1);  web("</h3>");
        field_num("First sACN universe", field_name("u", n),
                  1, MAX_UNIVERSE, o->universe);
        field_num("Number of pixels (each 170 use one universe, "
                  "counting up from the first)", field_name("px", n),
                  1, MAX_PIXELS, o->num_pixels);

        // Only pins that can really drive a strip are offered: the
        // list comes straight from the table in pixel.c
        web("<p>Pixel data output pin<br><select name=");
        web(field_name("pin", n));  web(">");
        for (uint32_t i = 0; i < pixel_pin_count(); i++) {
            web("<option value=");  web_num(i);
            if (i == o->pin) web(" selected");
            web(">");  web(pixel_pin_name(i));
        }
        web("</select>");

        // The order in which the strip's chips expect the three
        // colors. This list, too, comes from a table in pixel.c.
        web("<p>Color order (if red and green are swapped, try "
            "another)<br><select name=");
        web(field_name("ord", n));  web(">");
        for (uint32_t i = 0; i < pixel_order_count(); i++) {
            web("<option value=");  web_num(i);
            if (i == o->order) web(" selected");
            web(">");  web(pixel_order_name(i));
        }
        web("</select>");
    }
    web("<p>The two outputs must use pins on different timer "
        "channels.<h3>Clock</h3>");

    field_text("Time server (NTP): a name or an IP address, "
               "empty = not used", "ntp1", cfg.ntp_host[0]);
    field_text("Backup time server, asked when the first one does "
               "not answer", "ntp2", cfg.ntp_host[1]);

    // The time zones come from the table in ntp.c
    web("<p>Time zone (daylight saving time is switched on and off "
        "automatically)<br><select name=zone>");
    for (uint32_t i = 0; i < clock_zone_count(); i++) {
        web("<option value=");  web_num(i);
        if (i == cfg.tz_zone) web(" selected");
        web(">");  web(clock_zone_name(i));
    }
    web("</select>");
    field_num("Fixed offset for the last entry of that list: minutes "
              "ahead of UTC (-300 = UTC-5:00)",
              "tz", -720, 840, cfg.tz_minutes);

    web("<p><input type=submit value=Save></form>"
        "<p>New settings are used at once, without a restart. "
        "The pixels pause for a second or two while they are stored."
        "<p>Locked out? Hold the blue USER button while pressing "
        "the black RESET button to return to factory settings.");
}

// ==================== THE ABOUT TAB ====================

/*
 * The About page. Only the top of it is written here: the tabs,
 * the program's version and a link to the repository its source
 * code is kept in. The rest is the file about.html,
 * sent straight from flash after it.
 *
 * Inputs : body, body_len - set to the file to send after the page
 */
static void page_about(const char **body, uint32_t *body_len)
{
    web(HTTP_OK);
    page_top(TAB_ABOUT);
    // VERSION is text from version.h, such as "1.0.1". Written
    // next to other text in quotes, the compiler joins them all
    // into one piece.
    web("<p>" HOST_NAME " version <b>" VERSION "</b>");
    // A link to the repository the source code is kept in.
    // REPO_URL (version.h too) is used twice: once as the address
    // the link goes to, and once as the words the reader clicks.
    // The address sits in '...' because it contains : and /
    // characters. Note the link leaves the board: it only works on
    // a computer that can also reach the internet.
    web("<p>Source code: <a href='" REPO_URL "'>" REPO_URL "</a>");
    *body = about_html;
    *body_len = about_html_end - about_html;
}

/*
 * One part of the document, for the script in about.html. The
 * request looks like "GET /overview.md?23360 ...", where the
 * number is the byte to start from (none means the beginning).
 * A start at or past the end gives an empty answer, which is how
 * the script knows it has everything.
 *
 * Inputs : d, dlen        - the request text
 *          body, body_len - set to the piece of the file to send
 */
static void page_overview(const char *d, uint32_t dlen,
                          const char **body, uint32_t *body_len)
{
    uint32_t size = overview_md_end - overview_md;
    // Skip "GET /overview.md" (16 characters), then read the
    // number after the '?'. At most 7 digits, so it cannot overflow.
    uint32_t i = 16, at = 0, digits = 0;
    if (i < dlen && d[i] == '?')
        for (i++; i < dlen && d[i] >= '0' && d[i] <= '9' && digits < 7;
             i++, digits++)
            at = at * 10 + (d[i] - '0');
    // Never trust a number from the network: keep it inside the file
    if (at > size) at = size;

    // Plain text this time, not a web page. It is sent as it is
    // in flash: UTF-8, which the script decodes.
    web("HTTP/1.1 200 OK\r\nContent-Type: text/plain; charset=utf-8\r\n"
        "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
    *body = overview_md + at;
    *body_len = size - at;
    if (*body_len > DOC_PART) *body_len = DOC_PART;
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
 * Read a server name such as "pool.ntp.org" from a form field.
 * An empty box is allowed (it means "not used").
 *
 * Inputs : out - HOST_TEXT_MAX bytes to fill in
 * Returns: 1 if the field exists and holds only letters, digits,
 *          dots and dashes, and is short enough
 */
static int form_text(const char *b, uint32_t blen, const char *name,
                     char *out)
{
    uint32_t n;
    const char *s = form_value(b, blen, name, &n);
    // (Anything unusual that was typed, such as a space, arrives
    // from the browser in a coded form like "%20" or "+", and
    // fails this check too.)
    if (!s || !config_host_ok(s, n)) return 0;
    // Fill the unused rest with zeros, not just one at the end.
    // Records are compared byte for byte to see whether anything
    // changed, so leftovers of an older, longer name must not stay.
    memset(out, 0, HOST_TEXT_MAX);
    memcpy(out, s, n);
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
    if (!form_ip(b, blen, "dns", n->dns))      return "DNS server";

    // The four fields of each output
    for (int o = 0; o < NUM_OUTPUTS; o++) {
        output_cfg_t *c = &n->out[o];
        if (!form_num(b, blen, field_name("u", o), &v) ||
            v < 1 || v > MAX_UNIVERSE)
            return o ? "first universe of output 2"
                     : "first universe of output 1";
        c->universe = v;
        if (!form_num(b, blen, field_name("px", o), &v) ||
            v < 1 || v > MAX_PIXELS)
            return o ? "number of pixels of output 2"
                     : "number of pixels of output 1";
        c->num_pixels = v;
        if (!form_num(b, blen, field_name("pin", o), &v) || v < 0 ||
            v >= (int32_t)pixel_pin_count())
            return o ? "pin of output 2" : "pin of output 1";
        c->pin = v;
        if (!form_num(b, blen, field_name("ord", o), &v) || v < 0 ||
            v >= (int32_t)pixel_order_count())
            return o ? "color order of output 2"
                     : "color order of output 1";
        c->order = v;
        // A long strip uses several universes in a row. The last
        // of them must still be a real universe number.
        if (c->universe + config_universes(c) - 1 > MAX_UNIVERSE)
            return "first universe: the strip needs more universes "
                   "than are left above it";
    }
    // Each timer channel can drive only one strip (see pixel.c)
    if (pixel_pin_channel(n->out[0].pin) == pixel_pin_channel(n->out[1].pin))
        return "output pins: the two outputs need pins on "
               "different timer channels";

    if (!form_text(b, blen, "ntp1", n->ntp_host[0]))
        return "time server: use a name such as pool.ntp.org, or an "
               "IP address";
    if (!form_text(b, blen, "ntp2", n->ntp_host[1]))
        return "backup time server: use a name such as pool.ntp.org, "
               "or an IP address";
    if (!form_num(b, blen, "zone", &v) || v < 0 ||
        v >= (int32_t)clock_zone_count())
        return "time zone";
    n->tz_zone = v;
    if (!form_num(b, blen, "tz", &v) || v < -720 || v > 840)
        return "fixed time zone offset";
    n->tz_minutes = v;
    // The one check left is in config_valid(): a static address
    // must be a real host address, not 0.x, 127.x or multicast
    if (!config_valid(n)) return "static IP address";
    return 0;
}

// The settings from the last good form. They are stored in flash
// by page_save(), but only start being used after the answer page
// has been sent (see the end of web_handle_tcp).
static config_t new_cfg;

// Where the browser will find the status page once the new
// settings are in use
static void web_new_address(const config_t *n)
{
    if (!config_net_changed(&cfg, n)) {
        // The address stays as it is
        web("/");
    } else if (!n->use_dhcp) {
        // Static: we know exactly where the board will be
        web("http://");  web_ip(n->ip);  web("/");
    } else {
        // Switching to DHCP: the number is unknown, use the name
        web("http://");  web(host_name);  web(".local/");
    }
}

/*
 * Handle a submitted settings form and write the answer page.
 *
 * Inputs : b, blen - the form text, starting at "cfg=1&"
 * Returns: 1 if new settings were stored and are waiting in
 *          new_cfg to be applied, 0 if nothing changed
 */
static int page_save(const char *b, uint32_t blen)
{
    // Start from the current settings and overwrite from the form
    config_t n = cfg;
    const char *bad = read_form(b, blen, &n);

    web(HTTP_OK);
    if (bad) {
        page_top(TAB_SETTINGS);
        web("<h3>Not saved</h3><p>Please check the ");
        web(bad);
        web(".<p><a href=/config>Back to settings</a>");
        return 0;
    }
    // Nothing different? Then don't wear the flash for nothing.
    // (This also makes a repeated request harmless.)
    if (!memcmp(&n, &cfg, sizeof n)) {
        page_top(TAB_SETTINGS);
        web("<h3>No changes</h3>"
            "<p>These settings are already in use.");
        return 0;
    }
    // Store them. The board freezes for 1-2 s while flash erases.
    print("Settings: saving to flash\r\n");
    if (!config_save(&n)) {
        print("Settings: flash write FAILED\r\n");
        page_top(TAB_SETTINGS);
        web("<h3>Not saved</h3>"
            "<p>Writing to flash memory failed."
            "<p><a href=/config>Back to settings</a>");
        return 0;
    }
    // Stored. The caller applies them once this page is sent.
    new_cfg = n;
    // The page moves on to the status page by itself. If the IP
    // address is about to change, that takes a few seconds (DHCP
    // has to answer), so wait longer before following it there.
    int moving = config_net_changed(&cfg, &n);
    web("<meta http-equiv=refresh content='");
    web(moving ? "6" : "2");
    web(";url=");
    web_new_address(&n);
    web("'>");
    page_top(TAB_SETTINGS);
    web("<h3>Saved</h3>"
        "<p>The new settings are in use. No restart is needed.");
    if (moving) web("<p>The board is changing its IP address.");
    web("<p>This page will move on in a few seconds, or go to "
        "<a href='");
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
 * Send the answer, in as many segments as it needs, and close the
 * connection with the last one.
 *
 * The answer is the finished page, followed (for the About tab)
 * by "body": bytes that are sent straight from where they lie in
 * flash. To the browser the two are one continuous stream.
 *
 * Inputs : f, rt - the frame we are answering and its TCP header
 *          seq   - sequence number for the first byte
 *          ack   - the next byte we expect from the browser
 *          body, body_len - extra bytes after the page (len 0 = none)
 */
static void tcp_send_page(const uint8_t *f, const uint8_t *rt,
                          uint32_t seq, uint32_t ack,
                          const char *body, uint32_t body_len)
{
    uint32_t total = page_len + body_len, sent = 0;
    do {
        // Take the next piece, at most one segment's worth
        uint32_t n = total - sent;
        if (n > TCP_MSS) n = TCP_MSS;
        // Fill it from the page first...
        uint32_t from_page = 0;
        if (sent < page_len) {
            from_page = page_len - sent;
            if (from_page > n) from_page = n;
            memcpy(tx_buf + TCP_HDRS, page + sent, from_page);
        }
        // ...and whatever room is left, from the body
        if (n > from_page)
            memcpy(tx_buf + TCP_HDRS + from_page,
                   body + (sent + from_page - page_len), n - from_page);
        // The last piece carries FIN: "that was everything"
        uint8_t flags = TCP_ACK;
        if (sent + n == total) flags |= TCP_PSH | TCP_FIN;
        // Each segment's sequence number is where its data starts
        tcp_reply(f, rt, flags, seq + sent, ack, n);
        sent += n;
    } while (sent < total);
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
    // Bytes to send after the page, straight from flash (if any)
    const char *body = 0;
    uint32_t body_len = 0;
    int apply = 0;
    page_len = 0;
    // Counted for the Stats tab
    web_requests++;
    if (starts_with(d, dlen, "GET / ")) {
        page_status();
    } else if (starts_with(d, dlen, "GET /stats ")) {
        page_stats();
    } else if (starts_with(d, dlen, "GET /stats?reset ")) {
        page_stats_reset();
    } else if (starts_with(d, dlen, "GET /config ")) {
        page_config();
    } else if (starts_with(d, dlen, "GET /about ")) {
        page_about(&body, &body_len);
    } else if (starts_with(d, dlen, "GET /overview.md")) {
        page_overview(d, dlen, &body, &body_len);
    } else if ((form = find_text(d, dlen, "cfg=1&"))) {
        // The settings form, wherever in the segment it starts
        apply = page_save(form, dlen - (form - d));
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
    tcp_send_page(f, t, ack, seq + dlen, body, body_len);

    // New settings start being used only now, after the answer is
    // on its way: if the IP address changes, nothing more could be
    // sent to the browser from the old one.
    if (apply) config_apply(&new_cfg);
}
