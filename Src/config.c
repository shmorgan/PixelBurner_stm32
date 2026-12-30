// config.c - the user's settings, stored in the chip's own flash
//
// HOW FLASH MEMORY BEHAVES
//   - Erased flash reads as all 1 bits (0xFFFFFFFF).
//   - Programming can only turn 1 bits into 0 bits.
//   - To get 1s back, a whole "sector" has to be erased at once.
//
// So saving the settings is: erase the sector, then program the
// new record into it. We use the LAST sector of the chip, far
// away from the program itself, which sits at the start. (The
// linker script keeps the program out of this sector.)
//
// Erasing takes 1-2 seconds and the CPU stalls while it happens:
// even the interrupts wait, because their code lives in flash too.
// Pixels keep the colors they have, and Ethernet frames that
// arrive in that time are lost once the receive ring is full.
// That is acceptable here: settings are only saved from the web
// page, and everything carries on by itself afterwards.
//
// APPLYING NEW SETTINGS
//   Nothing needs a restart. config_apply() copies the new record
//   into cfg and then tells each part of the program, which works
//   out for itself what has changed (see the function below).

#include "board.h"
#include "config.h"
#include "net.h"
#include "ntp.h"
#include "pixel.h"
#include "sacn.h"

// ---------- Flash controller registers ----------
// Writing two special values here unlocks the control register
#define FLASH_KEYR     REG(0x40023C04)
// Status: busy flag and error flags
#define FLASH_SR       REG(0x40023C0C)
// Control: what to do (program / erase) and which sector
#define FLASH_CR       REG(0x40023C10)
// Option bits: we only read the "single bank / dual bank" choice
#define FLASH_OPTCR    REG(0x40023C14)

// Where the settings record lives: the start of the last sector.
// (Single-bank layout: sector 11 is 0x081C0000 - 0x081FFFFF.)
#define CFG_ADDR       0x081C0000u
// Marks a stored record. The letters "PXB3": change the last
// digit if the record layout ever changes, so old data is ignored.
// ("PXB1" had one output; "PXB2" had no color order, time zone
// list or time server names.)
#define CFG_MAGIC      0x33425850u

// The settings in use right now
config_t cfg;

/*
 * Fill a record with the factory defaults: DHCP, and two short
 * strips of 3 pixels. Output 1 is on PB0 and starts at universe
 * 10; output 2 is on PB1 and starts at universe 20.
 *
 * Starting from all zeros also chooses the first entry of two
 * tables: color order GRB (pixel.c) and time zone UTC (ntp.c).
 *
 * Inputs : c - the record to fill
 */
void config_defaults(config_t *c)
{
    // Used when "static" is chosen without changing the boxes
    static const uint8_t ip[4]   = {192, 168, 1, 50};
    static const uint8_t mask[4] = {255, 255, 255, 0};
    static const uint8_t gw[4]   = {192, 168, 1, 1};

    // Start from all zeros so no byte is left undefined
    memset(c, 0, sizeof *c);
    c->magic      = CFG_MAGIC;
    c->use_dhcp   = 1;
    // Two public time services. Each name stands for many servers,
    // so one of them being switched off never matters.
    strcpy(c->ntp_host[0], "time.google.com");
    strcpy(c->ntp_host[1], "pool.ntp.org");
    // Output 1
    c->out[0].universe   = 10;
    c->out[0].num_pixels = 3;
    c->out[0].pin        = 0;            // first table entry = PB0
    // Output 2. Its pin must be on a different timer channel from
    // output 1 (see pixel.c): PB0 is channel 3, PB1 is channel 4.
    c->out[1].universe   = 20;
    c->out[1].num_pixels = 3;
    c->out[1].pin        = 1;            // second table entry = PB1
    memcpy(c->ip, ip, 4);
    memcpy(c->mask, mask, 4);
    memcpy(c->gateway, gw, 4);
    // On most home networks the router also answers DNS questions
    memcpy(c->dns, gw, 4);
}

/*
 * Is this text acceptable as a time server name?
 *
 * Inputs : s   - the text (it need not end with a 0 byte)
 *          len - how many characters it has
 * Returns: 1 if it fits and holds only letters, digits, '.', '-'
 */
int config_host_ok(const char *s, uint32_t len)
{
    // One byte must be left over for the 0 that ends the text
    if (len >= HOST_TEXT_MAX) return 0;
    for (uint32_t i = 0; i < len; i++) {
        char ch = s[i];
        if (!((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
              (ch >= '0' && ch <= '9') || ch == '.' || ch == '-'))
            return 0;
    }
    return 1;
}

/*
 * Check that every field of a record makes sense. Used on data
 * read from flash and on data typed into the web page.
 *
 * Inputs : c - the record to check
 * Returns: 1 if good, 0 if anything is out of range
 */
int config_valid(const config_t *c)
{
    if (c->magic != CFG_MAGIC) return 0;
    if (c->use_dhcp > 1) return 0;
    for (int n = 0; n < NUM_OUTPUTS; n++) {
        const output_cfg_t *o = &c->out[n];
        // The pin must be one of the entries in pixel.c's table
        if (o->pin >= pixel_pin_count()) return 0;
        // ...and the color order one of the entries in its other table
        if (o->order >= pixel_order_count()) return 0;
        if (o->num_pixels < 1 || o->num_pixels > MAX_PIXELS) return 0;
        // Every universe the strip uses must be a real one. A long
        // strip uses several in a row, so the LAST one is checked.
        if (o->universe < 1 ||
            o->universe + config_universes(o) - 1 > MAX_UNIVERSE) return 0;
        // Each timer channel can only make one stream of pulses,
        // so no two outputs may sit on the same channel
        for (int m = 0; m < n; m++)
            if (pixel_pin_channel(o->pin) ==
                pixel_pin_channel(c->out[m].pin)) return 0;
    }
    // A usable static address: not 0.x, not 127.x (loopback),
    // and not 224.x or above (multicast and reserved)
    if (!c->use_dhcp &&
        (c->ip[0] == 0 || c->ip[0] == 127 || c->ip[0] >= 224)) return 0;
    // The time zone must be one of the entries in ntp.c's table
    if (c->tz_zone >= clock_zone_count()) return 0;
    // Time zones run from UTC-12:00 to UTC+14:00
    if (c->tz_minutes < -720 || c->tz_minutes > 840) return 0;
    // Each time server name must end inside its own space and
    // hold only characters a host name can have
    for (int n = 0; n < NUM_TIME_SERVERS; n++) {
        uint32_t len = 0;
        while (len < HOST_TEXT_MAX && c->ntp_host[n][len]) len++;
        if (!config_host_ok(c->ntp_host[n], len)) return 0;
    }
    return 1;
}

/*
 * How many universes an output needs. Each holds 170 pixels, and
 * a part-filled one still counts: 171 pixels need two universes.
 *
 * Inputs : o - the output's settings
 * Returns: 1 to 6
 */
uint32_t config_universes(const output_cfg_t *o)
{
    // Adding 169 before dividing rounds the answer up
    return (o->num_pixels + PIXELS_PER_UNIVERSE - 1) / PIXELS_PER_UNIVERSE;
}

/*
 * Would the board's IP address have to be set up again when the
 * settings change from a to b?
 *
 * Returns: 1 if so
 */
int config_net_changed(const config_t *a, const config_t *b)
{
    // Switching between DHCP and static always does
    if (a->use_dhcp != b->use_dhcp) return 1;
    // With DHCP the four static boxes are not used at all, so
    // editing them changes nothing
    if (b->use_dhcp) return 0;
    return memcmp(a->ip, b->ip, 4) || memcmp(a->mask, b->mask, 4) ||
           memcmp(a->gateway, b->gateway, 4) || memcmp(a->dns, b->dns, 4);
}

/*
 * Load the settings at startup. If the flash holds a good record
 * it is used; otherwise we fall back to the defaults.
 */
void config_load(void)
{
    // Flash is ordinary readable memory: just point at it
    const config_t *stored = (const config_t *)CFG_ADDR;

    if (config_valid(stored)) {
        cfg = *stored;
        print("Settings: loaded from flash\r\n");
    } else {
        config_defaults(&cfg);
        print("Settings: none stored, using defaults\r\n");
    }
}

/*
 * Wait for the flash controller to finish, then check and clear
 * its error flags.
 *
 * Returns: 1 if the operation worked, 0 on any error
 */
static int flash_wait(void)
{
    // Bit 16 (BSY) stays 1 while an erase or program is running
    while (FLASH_SR & (1u << 16)) {}
    // Bits 1, 4, 5, 6, 7 are the different error flags
    uint32_t errors = FLASH_SR & 0xF2;
    // Flags are cleared by writing 1 to them
    FLASH_SR = 0xF3;
    return errors == 0;
}

/*
 * Unlock the flash control register. It is locked after reset
 * so that a runaway program cannot erase the chip by accident.
 */
static void flash_unlock(void)
{
    // Bit 31 (LOCK) is 1 while locked. The two keys must be
    // written in this order to open it.
    if (FLASH_CR & (1u << 31)) {
        FLASH_KEYR = 0x45670123;
        FLASH_KEYR = 0xCDEF89AB;
    }
}

/*
 * Erase the settings sector back to all 1 bits. Takes 1-2 s.
 *
 * Returns: 1 if it worked
 */
static int flash_erase_settings(void)
{
    // The sector NUMBER at address 0x081C0000 depends on how the
    // chip's flash is arranged. Bit 29 of the option register
    // (nDBANK) is 1 for the normal single-bank layout, where it
    // is sector 11. In dual-bank layout the same address is
    // sector 22, which is written as 26 in the register.
    uint32_t sector = (FLASH_OPTCR & (1u << 29)) ? 11 : 26;

    // Clear any error flags left over from earlier
    (void)flash_wait();
    // PSIZE = 2 (work in 32-bit units), the sector number in
    // bits 3-7, and SER (bit 1) = "sector erase"
    FLASH_CR = (2u << 8) | (sector << 3) | (1u << 1);
    // STRT (bit 16) starts it
    FLASH_CR |= 1u << 16;
    // The CPU stalls here until the erase has finished
    int ok = flash_wait();
    // Back to "do nothing"
    FLASH_CR = 0;
    return ok;
}

/*
 * Store a settings record in flash: erase, program, read back.
 *
 * Inputs : c - the record to store
 * Returns: 1 if the flash now holds exactly this record
 */
int config_save(const config_t *c)
{
    // Take a copy as plain 32-bit words: flash is programmed one
    // word at a time (the record is 120 bytes = 30 words)
    uint32_t words[sizeof(config_t) / 4];
    memcpy(words, c, sizeof words);

    flash_unlock();
    int ok = flash_erase_settings();

    // PG (bit 0) = "program", PSIZE = 2 (32 bits at a time)
    FLASH_CR = (2u << 8) | 1u;
    // Program from the last word down to the first. Word 0 is
    // the magic number, so the record only becomes "valid" once
    // everything else is safely in place.
    for (int i = sizeof words / 4 - 1; i >= 0 && ok; i--) {
        // An ordinary memory write does the programming
        REG(CFG_ADDR + 4 * i) = words[i];
        // Make sure the write has left the CPU before we wait
        __asm volatile ("dsb");
        ok = flash_wait();
    }
    // Programming off, then lock the controller again (bit 31)
    FLASH_CR = 0;
    FLASH_CR |= 1u << 31;

    // Trust nothing: compare what the flash holds with the record
    return ok && memcmp((const void *)CFG_ADDR, c, sizeof *c) == 0;
}

/*
 * Start using new settings now, without a restart.
 *
 * Each part of the program has an "apply" function that compares
 * the new settings with what it is doing and changes only what it
 * must. A strip whose settings did not change is not disturbed.
 *
 * Call this AFTER the web page's answer has been sent: if the IP
 * address changes, nothing can be sent from the old one afterwards.
 *
 * Inputs : n - the new settings (already checked by config_valid)
 */
void config_apply(const config_t *n)
{
    // Keep the old settings, so the changes can be spotted
    config_t old = cfg;
    cfg = *n;

    // Pixel counts, pins and color order: used from the next frame
    pixel_apply();
    // The Stats tab's notes on universes that are no longer used
    sacn_apply(&old);
    // Universes (multicast groups) and the IP address
    net_apply(&old);
    // Different time servers: ask for the time again now.
    // (A new time zone needs nothing doing. The clock itself keeps
    // UTC, and the zone is only applied when the time is read.)
    if (memcmp(old.ntp_host, cfg.ntp_host, sizeof cfg.ntp_host))
        ntp_restart();
    print("Settings: applied\r\n");
}

/*
 * Factory reset: wipe the stored settings so that the next
 * config_load() uses the defaults.
 */
void config_erase(void)
{
    // Already blank? Then skip the slow erase.
    if (REG(CFG_ADDR) == 0xFFFFFFFFu) return;
    flash_unlock();
    (void)flash_erase_settings();
    // Lock the controller again
    FLASH_CR |= 1u << 31;
}
