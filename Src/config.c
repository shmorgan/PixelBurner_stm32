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
// Erasing takes 1-2 seconds and the CPU stalls while it happens.
// That is fine here: settings are only saved from the web page,
// and the board restarts straight afterwards.

#include "board.h"
#include "config.h"
#include "pixel.h"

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
// Marks a stored record. The letters "PXB1": change the last
// digit if the record layout ever changes, so old data is ignored.
#define CFG_MAGIC      0x31425850u

// The settings in use right now
config_t cfg;

/*
 * Fill a record with the factory defaults: DHCP, 3 pixels on
 * PB0, which is how the board behaved before it had settings.
 *
 * Inputs : c - the record to fill
 */
void config_defaults(config_t *c)
{
    // Used when "static" is chosen without changing the boxes
    static const uint8_t ip[4]   = {192, 168, 1, 50};
    static const uint8_t mask[4] = {255, 255, 255, 0};
    static const uint8_t gw[4]   = {192, 168, 1, 1};
    // time1.google.com: a public time server with a fixed address
    static const uint8_t ntp[4]  = {216, 239, 35, 0};

    // Start from all zeros so no byte is left undefined
    memset(c, 0, sizeof *c);
    c->magic      = CFG_MAGIC;
    c->use_dhcp   = 1;
    c->pin        = 0;                   // first entry = PB0
    c->num_pixels = 3;
    memcpy(c->ip, ip, 4);
    memcpy(c->mask, mask, 4);
    memcpy(c->gateway, gw, 4);
    memcpy(c->ntp, ntp, 4);
    c->tz_minutes = 0;                   // UTC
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
    // The pin must be one of the entries in pixel.c's table
    if (c->pin >= pixel_pin_count()) return 0;
    if (c->num_pixels < 1 || c->num_pixels > MAX_PIXELS) return 0;
    // A usable static address: not 0.x, not 127.x (loopback),
    // and not 224.x or above (multicast and reserved)
    if (!c->use_dhcp &&
        (c->ip[0] == 0 || c->ip[0] == 127 || c->ip[0] >= 224)) return 0;
    // Time zones run from UTC-12:00 to UTC+14:00
    if (c->tz_minutes < -720 || c->tz_minutes > 840) return 0;
    return 1;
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
    // word at a time (the record is 28 bytes = 7 words)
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
