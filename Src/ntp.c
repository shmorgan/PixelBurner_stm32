// ntp.c - the real-time clock, time zones, and setting the clock
// from the network
//
// THE CLOCK (RTC)
//   The chip contains a calendar clock, the RTC. It counts from a
//   32.768 kHz watch crystal on the board (called the LSE). That
//   number is 2 to the power 15, so dividing by 32768 gives
//   exactly one tick per second. The RTC keeps the date and time
//   itself, in hardware, with no help from the program.
//
//   The RTC lives in the chip's "backup domain", which survives a
//   reset. So after pressing RESET the time is still correct. It
//   is only lost when power is removed (unless a battery feeds
//   the VBAT pin).
//
// UTC INSIDE, LOCAL TIME OUTSIDE
//   The RTC is set to UTC, the world's common time, which has no
//   time zones and no daylight saving. Local time is worked out
//   only at the moment somebody reads the clock:
//
//       RTC (UTC) + the zone's offset + 1 hour if daylight saving
//                                       time is on right now
//
//   That way the clock never has to be changed when summer time
//   starts or ends, or when the time zone setting is altered:
//   the same UTC is simply read differently.
//
// DAYLIGHT SAVING RULES
//   Whether daylight saving is on is worked out from the date,
//   by the rule of the chosen zone (see zones[] below):
//     United States  from 2:00 on the second Sunday of March
//                    to   2:00 on the first Sunday of November
//     Europe         from 1:00 UTC on the last Sunday of March
//                    to   1:00 UTC on the last Sunday of October
//
// SETTING IT (NTP)
//   NTP is how computers ask a time server for the time. We send
//   one small UDP packet to port 123 and the server answers with
//   the time as "seconds since 1 January 1900", in UTC.
//
//   Two time servers can be named in the settings, a first choice
//   and a backup. Each is a name (looked up by dns.c) or an IP
//   address. A round goes like this:
//
//       look up server 1 -> ask it, up to 3 times -> answer: done
//            | no address        | no answer
//            v                   v
//       look up server 2 -> ask it, up to 3 times -> answer: done
//            | no address        | no answer
//            v                   v
//       wait a minute, then start again with server 1
//
//   After a good answer the next round starts an hour later. A
//   crystal drifts by well under a second in that time.
//
//   Simplification: the answer is used as it is, without
//   correcting for the few milliseconds the packets spent in
//   flight.

#include "board.h"
#include "config.h"
#include "dns.h"
#include "net.h"
#include "ntp.h"

// ---------- Power control and backup-domain registers ----------
// Bit 8 (DBP) unlocks writing to the backup domain
#define PWR_CR1        REG(0x40007000)
// Backup domain control: the crystal and the RTC clock source
#define RCC_BDCR       REG(0x40023870)

// ---------- RTC registers ----------
#define RTC_TR         REG(0x40002800)   // time, as decimal digits
#define RTC_DR         REG(0x40002804)   // date, as decimal digits
#define RTC_ISR        REG(0x4000280C)   // status and "set mode"
#define RTC_PRER       REG(0x40002810)   // dividers: crystal -> 1 Hz
#define RTC_WPR        REG(0x40002824)   // write protection keys

// Seconds between 1 January 1900 (NTP) and 1 January 1970 (Unix)
#define NTP_TO_UNIX    2208988800u
// How long until the next round after a good answer, and after a
// round in which no server answered
#define NTP_RESYNC_SEC 3600
#define NTP_RETRY_SEC  60
// How long to wait for a server's answer, and how many times to ask
#define NTP_ANSWER_SEC 2
#define NTP_TRIES      3

// Uptime (seconds) of the last good answer, 0 = none yet
uint32_t ntp_sync_sec;
// Which server gave it: 0 = the first, 1 = the backup
uint8_t  ntp_source;

// 1 once the crystal is running and the RTC is counting from it
static uint8_t  rtc_running;

// ==================== DATES ====================

/*
 * Turn a count of days since 1 January 1970 into a date.
 *
 * This is a well-known recipe ("civil from days"). It counts in
 * 400-year blocks (146097 days each, always the same length) and
 * uses a year that starts on 1 March, so the leap day comes last
 * and needs no special case.
 *
 * Inputs : days - days since 1 January 1970
 *          y, m, d - set to the year, month (1-12), day (1-31)
 */
static void days_to_date(uint32_t days, uint32_t *y, uint32_t *m,
                         uint32_t *d)
{
    uint32_t z   = days + 719468;            // days since 0000-03-01
    uint32_t era = z / 146097;               // which 400-year block
    uint32_t doe = z - era * 146097;         // day within the block
    // Year within the block (0-399), allowing for leap years
    uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    // Day within that year, counted from 1 March
    uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    // Month, counted from March = 0
    uint32_t mp  = (5 * doy + 2) / 153;
    *d = doy - (153 * mp + 2) / 5 + 1;
    *m = mp < 10 ? mp + 3 : mp - 9;
    // January and February belong to the next calendar year
    *y = yoe + era * 400 + (*m <= 2);
}

/*
 * The other way round: a date to days since 1 January 1970.
 *
 * Inputs : y, m, d - year, month (1-12), day (1-31)
 * Returns: the day count
 */
static uint32_t date_to_days(uint32_t y, uint32_t m, uint32_t d)
{
    // Same trick: let the year start on 1 March
    if (m <= 2) y--;
    uint32_t era = y / 400;                  // which 400-year block
    uint32_t yoe = y - era * 400;            // year within the block
    // Day within the year, counted from 1 March
    uint32_t doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    // Day within the block, allowing for leap years
    uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

/*
 * Find the first Sunday on or after a date. Daylight saving
 * always changes on a Sunday, so every rule can be written this
 * way: "the second Sunday of March" is the first Sunday on or
 * after 8 March, "the last Sunday of October" the first on or
 * after 25 October.
 *
 * Inputs : y, m, d - the date to start looking from
 * Returns: that Sunday, as days since 1 January 1970
 */
static uint32_t sunday_from(uint32_t y, uint32_t m, uint32_t d)
{
    uint32_t days = date_to_days(y, m, d);
    // 1 January 1970 was a Thursday. With Sunday as 0, that is 4.
    uint32_t weekday = (days + 4) % 7;
    // Days to go until Sunday: none if it already is one
    return days + (7 - weekday) % 7;
}

// ==================== TIME ZONES ====================

// How a zone handles daylight saving
enum {
    DST_NONE,       // never changes
    DST_US,         // United States and Canada rule
    DST_EU,         // European rule
    ZONE_CUSTOM     // not a real zone: use the offset typed in
};

// One time zone
typedef struct {
    const char *name;       // shown on the settings page
    int16_t     minutes;    // standard (winter) time: UTC + this
    uint8_t     rule;       // DST_... or ZONE_CUSTOM
} zone_t;

// The zones offered on the settings page.
// IMPORTANT: settings store the INDEX into this table, so only
// ever add new zones at the end. Entry 0 is the default.
static const zone_t zones[] = {
    { "UTC",                                         0, DST_NONE },
    { "US Eastern (New York)",                    -300, DST_US },
    { "US Central (Chicago)",                     -360, DST_US },
    { "US Mountain (Denver)",                     -420, DST_US },
    { "US Mountain, no daylight saving (Arizona)", -420, DST_NONE },
    { "US Pacific (Los Angeles)",                 -480, DST_US },
    { "US Alaska (Anchorage)",                    -540, DST_US },
    { "US Hawaii (Honolulu)",                     -600, DST_NONE },
    { "Atlantic, no daylight saving (Puerto Rico)", -240, DST_NONE },
    { "Canada Atlantic (Halifax)",                -240, DST_US },
    { "UK, Ireland, Portugal (London)",              0, DST_EU },
    { "Central Europe (Paris, Berlin)",             60, DST_EU },
    { "Eastern Europe (Helsinki, Athens)",         120, DST_EU },
    { "Other: the fixed offset typed in below, no daylight saving",
                                                     0, ZONE_CUSTOM },
};
#define ZONE_COUNT  (sizeof zones / sizeof zones[0])

/*
 * Returns: how many time zones can be chosen
 */
uint32_t clock_zone_count(void)
{
    return ZONE_COUNT;
}

/*
 * Inputs : index - 0 to clock_zone_count() - 1
 * Returns: the zone's display name
 */
const char *clock_zone_name(uint32_t index)
{
    return index < ZONE_COUNT ? zones[index].name : "?";
}

/*
 * How far ahead of UTC is local time at a given moment, in the
 * time zone from the settings?
 *
 * Inputs : utc - the moment, in seconds since 1970 (UTC)
 *          dst - set to 1 if daylight saving time is on then
 * Returns: minutes to add to UTC (negative = behind UTC)
 */
static int32_t zone_minutes(uint32_t utc, uint8_t *dst)
{
    const zone_t *z = &zones[cfg.tz_zone];
    // Standard time: from the table, or the number typed in
    int32_t std = z->rule == ZONE_CUSTOM ? cfg.tz_minutes : z->minutes;
    *dst = 0;
    if (z->rule != DST_US && z->rule != DST_EU) return std;

    // Which year is it there? (Standard time is close enough: the
    // changes never happen near New Year.)
    uint32_t y, m, d;
    days_to_date((utc + std * 60) / 86400, &y, &m, &d);

    // The two moments of change this year, in UTC seconds.
    // (The sums below mix unsigned numbers with a negative offset.
    // Unsigned arithmetic wraps round, which gives the right
    // answer here, just as it does for millis() differences.)
    uint32_t start, end;
    if (z->rule == DST_US) {
        // Clocks go forward at 2:00 standard time on the second
        // Sunday of March. Subtracting the offset turns local
        // standard time into UTC.
        start = sunday_from(y, 3, 8) * 86400 + 2 * 3600 - std * 60;
        // They go back at 2:00 DAYLIGHT time on the first Sunday
        // of November, which is 1:00 standard time.
        end   = sunday_from(y, 11, 1) * 86400 + 1 * 3600 - std * 60;
    } else {
        // All of Europe changes at the same instant: 1:00 UTC on
        // the last Sundays of March and October
        start = sunday_from(y, 3, 25) * 86400 + 3600;
        end   = sunday_from(y, 10, 25) * 86400 + 3600;
    }
    if (utc >= start && utc < end) {
        *dst = 1;
        return std + 60;
    }
    return std;
}

// ==================== THE CLOCK ====================

/*
 * Switch on the crystal oscillator. It needs up to a couple of
 * seconds to start swinging, so we do not wait here: ntp_tick()
 * finishes the job once the crystal reports ready.
 */
void ntp_init(void)
{
    RCC_APB1ENR |= 1u << 28;                 // power control clock
    // Reading back gives the clock a moment to start
    (void)RCC_APB1ENR;
    // The backup domain is write-protected after reset. DBP opens it.
    PWR_CR1 |= 1u << 8;

    // Bit 15 = RTC enabled, bits 9:8 = clock source (01 = LSE).
    // If both are already right, the RTC kept running through the
    // reset: leave it completely alone so the time is not lost.
    if ((RCC_BDCR & 0x8300) == 0x8100) {
        rtc_running = 1;
        return;
    }
    // First start since power-on. Reset the backup domain, which
    // is the only way to change the RTC's clock source...
    RCC_BDCR |= 1u << 16;
    RCC_BDCR &= ~(1u << 16);
    // ...and switch the crystal oscillator on (LSEON)
    RCC_BDCR |= 1u;
}

/*
 * Finish starting the RTC once the crystal is stable.
 */
static void rtc_start_when_ready(void)
{
    // Only complain once if the crystal never starts
    static uint8_t warned;

    // Bit 1 (LSERDY) turns to 1 when the crystal is stable
    if (RCC_BDCR & 2u) {
        // Clock the RTC from the crystal (01) and enable it (bit 15)
        RCC_BDCR |= (1u << 8) | (1u << 15);
        rtc_running = 1;
    } else if (uptime_sec >= 10 && !warned) {
        warned = 1;
        print("Clock: the 32.768 kHz crystal did not start\r\n");
    }
}

/*
 * Returns: 1 once the RTC is counting
 */
int clock_running(void)
{
    return rtc_running;
}

// The RTC stores every number as decimal digits, 4 bits each
// ("BCD"): 59 is stored as 0x59. These convert both ways.
static uint32_t to_bcd(uint32_t v)   { return ((v / 10) << 4) | (v % 10); }
static uint32_t from_bcd(uint32_t v) { return (v >> 4) * 10 + (v & 15); }

/*
 * Set the RTC from a count of seconds since 1 January 1970.
 *
 * Inputs : utc - the time, in seconds since 1970, in UTC
 */
static void rtc_set(uint32_t utc)
{
    // Split into whole days and the seconds within today
    uint32_t days = utc / 86400, secs = utc % 86400;
    uint32_t year, month, day;
    days_to_date(days, &year, &month, &day);
    // 1 January 1970 was a Thursday. RTC: 1 = Monday ... 7 = Sunday
    uint32_t weekday = (days + 3) % 7 + 1;

    // ----- write it to the RTC -----
    // The RTC registers are write-protected. These two keys open
    // them; any other value locks them again.
    RTC_WPR = 0xCA;
    RTC_WPR = 0x53;
    // Ask for "set mode" (INIT, bit 7), which stops the counting...
    RTC_ISR |= 1u << 7;
    // ...and wait until the RTC says it is in set mode (INITF, bit
    // 6). It takes a couple of crystal ticks. Give up eventually.
    uint32_t tries = 1000000;
    while (!(RTC_ISR & (1u << 6)) && --tries) {}
    if (tries) {
        // Divide 32768 Hz down to 1 Hz: first by 256, then by 128.
        // The manual wants the two parts written separately.
        RTC_PRER = 255;
        RTC_PRER |= 127u << 16;
        // Time: hours, minutes, seconds as BCD digits
        RTC_TR = (to_bcd(secs / 3600) << 16)
               | (to_bcd(secs / 60 % 60) << 8)
               |  to_bcd(secs % 60);
        // Date: 2-digit year, weekday, month, day
        RTC_DR = (to_bcd(year % 100) << 16) | (weekday << 13)
               | (to_bcd(month) << 8) | to_bcd(day);
    }
    // Leave set mode: counting continues from the new time
    RTC_ISR &= ~(1u << 7);
    // Lock the registers again
    RTC_WPR = 0xFF;
}

/*
 * Read the clock, as local time.
 *
 * Inputs : t - filled with the local date and time
 * Returns: 1 if the time is known, 0 if the clock was never set
 */
int clock_now(clock_time_t *t)
{
    // Bit 4 (INITS) is 1 once a date has been written. Until
    // then the RTC is just counting up from nonsense.
    if (!rtc_running || !(RTC_ISR & (1u << 4))) return 0;
    // Read the time first, then the date. Reading the time
    // freezes the date until it is read too, so the pair always
    // belongs together (even at midnight).
    uint32_t tr = RTC_TR, dr = RTC_DR;

    // ----- what the RTC holds: UTC, as seconds since 1970 -----
    uint32_t utc = date_to_days(2000 + from_bcd((dr >> 16) & 0xFF),
                                from_bcd((dr >> 8) & 0x1F),
                                from_bcd(dr & 0x3F)) * 86400
                 + from_bcd((tr >> 16) & 0x3F) * 3600
                 + from_bcd((tr >> 8) & 0x7F) * 60
                 + from_bcd(tr & 0x7F);

    // ----- shift to local time, and back into a date -----
    int32_t  offset = zone_minutes(utc, &t->dst);
    uint32_t local  = utc + offset * 60;
    uint32_t year, month, day, secs = local % 86400;
    days_to_date(local / 86400, &year, &month, &day);
    t->year   = year;
    t->month  = month;
    t->day    = day;
    t->hour   = secs / 3600;
    t->min    = secs / 60 % 60;
    t->sec    = secs % 60;
    t->offset = offset;
    return 1;
}

// Print a number as exactly two digits: 7 becomes "07"
static void print_2d(uint32_t v)
{
    put_char('0' + v / 10 % 10);
    put_char('0' + v % 10);
}

// ==================== THE NTP CLIENT ====================

// What the client is doing right now
enum {
    NTP_WAITING,    // nothing until next_round_sec
    NTP_LOOKUP,     // dns.c is finding the server's address
    NTP_ASKING      // request sent, waiting for the answer
};
static uint8_t  step;
// Which server this round has got to: 0 = the first, 1 = the backup
static uint8_t  source;
// How many requests it has been sent
static uint8_t  tries;
// 1 once "no answer" has been printed, so it is only said once
static uint8_t  complained;
// 1 if this round found at least one server named in the settings
static uint8_t  any_named;
// The address of the server being asked
static uint8_t  server_ip[4];
// The earliest uptime (seconds) at which to start the next round
static uint32_t next_round_sec;
// When the last request went out (uptime seconds)
static uint32_t asked_sec;
// A number we put in each request; the server must echo it back.
// That proves an answer belongs to OUR question.
static uint32_t request_tag;

/*
 * Start a new round soon. Called when the board gets its IP
 * address, and when the time server settings are changed.
 */
void ntp_restart(void)
{
    step = NTP_WAITING;
    next_round_sec = 0;                      // 0 = at the next tick
    complained = 0;
}

static void try_source(uint32_t which, uint32_t now_sec);

/*
 * The server being tried is no use (no such name, or no answer).
 * Move on to the next one, or end the round if that was the last.
 *
 * Inputs : now_sec - uptime in seconds
 */
static void source_failed(uint32_t now_sec)
{
    if (source + 1 < NUM_TIME_SERVERS) {
        try_source(source + 1, now_sec);
        return;
    }
    // That was the last one. Try the whole list again later.
    step = NTP_WAITING;
    next_round_sec = now_sec + NTP_RETRY_SEC;
    // Say so once, not every minute. (And not at all if no server
    // is named: then the user has switched time-setting off.)
    if (any_named && !complained) {
        complained = 1;
        print("NTP: no time server answered, will keep trying\r\n");
    }
}

/*
 * Begin with one of the servers: have its name looked up.
 *
 * Inputs : which   - 0 = the first server, 1 = the backup
 *          now_sec - uptime in seconds
 */
static void try_source(uint32_t which, uint32_t now_sec)
{
    source = which;
    // An empty name means "not used": straight on to the next
    if (!cfg.ntp_host[which][0]) {
        source_failed(now_sec);
        return;
    }
    any_named = 1;
    // dns.c finds the address in the background. (If the text is
    // already an IP address, it has it at once.)
    dns_start(cfg.ntp_host[which]);
    step = NTP_LOOKUP;
}

/*
 * Send one NTP request to server_ip.
 *
 * Inputs : now_sec - uptime in seconds
 */
static void send_request(uint32_t now_sec)
{
    tries++;
    asked_sec = now_sec;
    // Find the MAC address to send to: the server itself if it
    // is on our network, otherwise the router. The first call
    // sends an ARP question and returns 0; the next try sends.
    const uint8_t *mac = net_next_hop(server_ip);
    if (!mac) return;

    // An NTP request is 48 bytes, almost all zero
    uint8_t *d = tx_buf + 42;
    memset(d, 0, 48);
    // First byte: version 4 (bits 5-3), mode 3 = client (bits 2-0)
    d[0] = 0x23;
    // Bytes 40-43 are "transmit time". A client may put anything
    // there, and the server copies it into its answer.
    request_tag = (millis() << 8) ^ now_sec ^ 0x5AC17E00;
    put32(d + 40, request_tag);
    // From port 123 to port 123
    udp_send(mac, server_ip, 123, 123, 48, 64);
}

/*
 * Called once a second from the main loop. Moves the round along
 * one step. Never waits for anything: answers arrive later
 * through dns.c and ntp_handle().
 *
 * Inputs : now_sec - uptime in seconds
 */
void ntp_tick(uint32_t now_sec)
{
    // No clock to set until the crystal is running
    if (!rtc_running) { rtc_start_when_ready(); return; }
    // Without an address of our own nothing can be asked. A round
    // that was under way is dropped; a new one starts when
    // ntp_restart() is called for the new address.
    if (!my_ip[0]) { step = NTP_WAITING; return; }

    switch (step) {
    case NTP_WAITING:
        // Time for a new round? Begin with the first server.
        if (now_sec < next_round_sec) return;
        any_named = 0;
        try_source(0, now_sec);
        break;

    case NTP_LOOKUP:
        // Has dns.c found the server's address yet?
        if (dns_state() == DNS_BUSY) return;
        if (dns_state() == DNS_DONE) {
            memcpy(server_ip, dns_answer, 4);
            tries = 0;
            step = NTP_ASKING;
            send_request(now_sec);
        } else {
            source_failed(now_sec);
        }
        break;

    case NTP_ASKING:
        // (A good answer ends this step in ntp_handle.) Give each
        // request a couple of seconds, then ask again or give up.
        if (now_sec - asked_sec < NTP_ANSWER_SEC) return;
        if (tries < NTP_TRIES) send_request(now_sec);
        else                   source_failed(now_sec);
        break;
    }
}

/*
 * Handle a UDP packet that arrived on port 123: if it is the
 * answer to our request, set the clock from it.
 *
 * Inputs : src_ip   - who sent it
 *          src_port - the port they sent it from
 *          d, dlen  - the UDP data
 */
void ntp_handle(const uint8_t *src_ip, uint32_t src_port,
                const uint8_t *d, uint32_t dlen)
{
    // Only if we asked, and only from the server we asked
    if (step != NTP_ASKING || !rtc_running) return;
    if (dlen < 48 || src_port != 123) return;
    if (memcmp(src_ip, server_ip, 4)) return;
    // Mode (bits 2-0) must be 4 = server
    if ((d[0] & 7) != 4) return;
    // Stratum 0 means "go away" (for example, asking too often)
    if (d[1] == 0) return;
    // Bytes 24-27 must echo the tag from our request
    if (be32(d + 24) != request_tag) return;

    // Bytes 40-43: the server's time, in seconds since 1900
    uint32_t ntp_secs = be32(d + 40);
    if (!ntp_secs) return;
    // Convert to seconds since 1970. The 1900-based count wraps
    // around in 2036; this unsigned subtraction wraps with it and
    // keeps giving the right answer until 2106.
    uint32_t utc = ntp_secs - NTP_TO_UNIX;
    // The clock is kept in UTC, exactly as the server gave it
    rtc_set(utc);

    // The round is over. Next one in an hour.
    step = NTP_WAITING;
    next_round_sec = uptime_sec + NTP_RESYNC_SEC;
    complained = 0;
    ntp_source = source;
    // Remember when (never 0, because 0 means "not yet")
    ntp_sync_sec = uptime_sec ? uptime_sec : 1;

    // Show the result on the console (and the web page's log), as
    // local time. It is worked out from the number we just used
    // rather than read back from the RTC, which needs a moment
    // before its registers show the new time.
    uint8_t  dst;
    uint32_t today = (utc + zone_minutes(utc, &dst) * 60) % 86400;
    print("NTP: clock set to ");
    print_2d(today / 3600);    put_char(':');
    print_2d(today / 60 % 60); put_char(':');
    print_2d(today % 60);
    print(" by "); print(cfg.ntp_host[source]);
    print("\r\n");
}
