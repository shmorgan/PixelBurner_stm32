// ntp.c - the real-time clock, and setting it from the network
//
// THE CLOCK (RTC)
//   The chip contains a calendar clock, the RTC. It counts from a
//   32.768 kHz watch crystal on the board (called the LSE). That
//   number is 2 to the power 15, so dividing by 32768 gives
//   exactly one tick per second. The RTC keeps the date and time
//   itself, in hardware, with no help from the program.
//
//   The RTC lives in the chip's "backup domain", which survives a
//   reset. So after pressing RESET, or after "Save and restart"
//   on the web page, the time is still correct. It is only lost
//   when power is removed (unless a battery feeds the VBAT pin).
//
// SETTING IT (NTP)
//   NTP is how computers ask a time server for the time. We send
//   one small UDP packet to port 123 and the server answers with
//   the time as "seconds since 1 January 1900", in UTC. We add
//   the time zone from the settings and write the result into the
//   RTC, so the RTC holds LOCAL time.
//
//   We ask once when the network comes up, then once an hour.
//   A crystal drifts by well under a second in that time.
//
//   Simplifications: the answer is used as it is, without
//   correcting for the few milliseconds the packets spent in
//   flight, and there are no daylight-saving rules: change the
//   time zone setting twice a year if you need to.

#include "board.h"
#include "config.h"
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
// How often to ask again after a good answer, and after no answer
#define NTP_RESYNC_SEC 3600
#define NTP_RETRY_SEC  15

// Uptime (seconds) of the last good answer, 0 = none yet
uint32_t ntp_sync_sec;

// 1 once the crystal is running and the RTC is counting from it
static uint8_t  rtc_running;
// 1 while a request is out and we are waiting for the answer
static uint8_t  waiting;
// The earliest uptime (seconds) at which to send the next request
static uint32_t next_try_sec;
// A number we put in each request; the server must echo it back.
// That proves an answer belongs to OUR question.
static uint32_t request_tag;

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
 * Inputs : t - local time, in seconds since 1970
 */
static void rtc_set(uint32_t t)
{
    // Split into whole days and the seconds within today
    uint32_t days = t / 86400, secs = t % 86400;

    // ----- day count -> year, month, day -----
    // This is a well-known recipe ("civil from days"). It counts
    // in 400-year blocks (146097 days each, always the same
    // length) and uses a year that starts on 1 March, so the
    // leap day comes last and needs no special case.
    uint32_t z   = days + 719468;            // days since 0000-03-01
    uint32_t era = z / 146097;               // which 400-year block
    uint32_t doe = z - era * 146097;         // day within the block
    // Year within the block (0-399), allowing for leap years
    uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    // Day within that year, counted from 1 March
    uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    // Month, counted from March = 0
    uint32_t mp  = (5 * doy + 2) / 153;
    uint32_t day   = doy - (153 * mp + 2) / 5 + 1;
    uint32_t month = mp < 10 ? mp + 3 : mp - 9;
    // January and February belong to the next calendar year
    uint32_t year  = yoe + era * 400 + (month <= 2);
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
 * Read the clock.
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
    t->hour  = from_bcd((tr >> 16) & 0x3F);
    t->min   = from_bcd((tr >> 8) & 0x7F);
    t->sec   = from_bcd(tr & 0x7F);
    t->year  = 2000 + from_bcd((dr >> 16) & 0xFF);
    t->month = from_bcd((dr >> 8) & 0x1F);
    t->day   = from_bcd(dr & 0x3F);
    return 1;
}

// Print a number as exactly two digits: 7 becomes "07"
static void print_2d(uint32_t v)
{
    put_char('0' + v / 10 % 10);
    put_char('0' + v % 10);
}

// ==================== THE NTP CLIENT ====================

/*
 * Ask the time server again soon. Called when the board gets its
 * IP address.
 */
void ntp_restart(void)
{
    waiting = 0;
    next_try_sec = 0;                        // 0 = at the next tick
}

/*
 * Called once a second from the main loop. Sends a request when
 * one is due. Never waits for the answer: that arrives later
 * through ntp_handle().
 *
 * Inputs : now_sec - uptime in seconds
 */
void ntp_tick(uint32_t now_sec)
{
    // No clock to set until the crystal is running
    if (!rtc_running) { rtc_start_when_ready(); return; }
    // Need an address of our own, and a server to ask
    if (!my_ip[0] || !cfg.ntp[0]) return;
    if (now_sec < next_try_sec) return;

    // Find the MAC address to send to: the server itself if it
    // is on our network, otherwise the router. The first call
    // sends an ARP question and returns 0; we try again shortly.
    const uint8_t *mac = net_next_hop(cfg.ntp);
    if (!mac) {
        next_try_sec = now_sec + 2;
        return;
    }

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
    udp_send(mac, cfg.ntp, 123, 123, 48, 64);

    waiting = 1;
    // If no answer comes, ask again after this long
    next_try_sec = now_sec + NTP_RETRY_SEC;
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
    if (!waiting || !rtc_running || dlen < 48 || src_port != 123) return;
    if (memcmp(src_ip, cfg.ntp, 4)) return;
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
    uint32_t unix_secs = ntp_secs - NTP_TO_UNIX;
    // Shift to local time and set the clock
    uint32_t local_secs = unix_secs + (int32_t)cfg.tz_minutes * 60;
    rtc_set(local_secs);

    waiting = 0;
    // Remember when (never 0, because 0 means "not yet")
    ntp_sync_sec = uptime_sec ? uptime_sec : 1;
    // Next check in an hour
    next_try_sec = uptime_sec + NTP_RESYNC_SEC;

    // Show the result on the console (and the web page's log).
    // The time of day is worked out from the number we just used
    // rather than read back from the RTC, which needs a moment
    // before its registers show the new time.
    uint32_t today = local_secs % 86400;
    print("NTP: clock set to ");
    print_2d(today / 3600);    put_char(':');
    print_2d(today / 60 % 60); put_char(':');
    print_2d(today % 60);
    print("\r\n");
}
