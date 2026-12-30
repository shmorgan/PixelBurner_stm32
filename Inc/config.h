// config.h - the user's settings, kept in flash so they survive
// power off. Changed from the web page (see web.c).
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

// How many pixel strips the board drives, each on its own pin
#define NUM_OUTPUTS          2
// The longest strip one output can drive
#define MAX_PIXELS           1000
// One sACN universe carries 512 channels = 170 whole RGB pixels
// (510 channels; the last two channels are left unused)
#define PIXELS_PER_UNIVERSE  170
// The most universes one output can need: 1000 / 170, rounded up,
// is 6. (Adding 169 before dividing does the rounding up.)
#define MAX_OUT_UNIVERSES \
    ((MAX_PIXELS + PIXELS_PER_UNIVERSE - 1) / PIXELS_PER_UNIVERSE)
// sACN universes are numbered 1 to 63999
#define MAX_UNIVERSE         63999

// How many time servers can be named: a primary and a backup
#define NUM_TIME_SERVERS     2
// Room for one time server's name, such as "time.google.com",
// including the 0 byte that ends the text
#define HOST_TEXT_MAX        40

// The settings of one output, exactly as stored in flash (8 bytes)
typedef struct {
    uint16_t universe;      // first sACN universe this strip uses
    uint16_t num_pixels;    // 1 to MAX_PIXELS
    uint8_t  pin;           // output pin: index into pixel.c's table
    uint8_t  order;         // color order: index into pixel.c's table
    uint8_t  reserved[2];   // keeps the size a multiple of 4
} output_cfg_t;

// The settings record, exactly as it is stored in flash.
// Every field is placed so there are no hidden gaps: that lets
// two records be compared with memcmp. Size: 120 bytes (30 words).
typedef struct {
    uint32_t magic;         // marks "a valid record is stored here"
    uint8_t  use_dhcp;      // 1 = ask a DHCP server, 0 = static
    uint8_t  tz_zone;       // time zone: index into ntp.c's table
    int16_t  tz_minutes;    // for the "custom" zone only:
                            // local time = UTC + this many minutes
    uint8_t  ip[4];         // static IP address
    uint8_t  mask[4];       // static netmask
    uint8_t  gateway[4];    // static router address
    uint8_t  dns[4];        // static DNS server (looks up names)
    // Time servers, best first: a name such as "pool.ntp.org", or
    // an IP address written as text. Empty text = not used. The
    // unused bytes after the text are always 0.
    char     ntp_host[NUM_TIME_SERVERS][HOST_TEXT_MAX];
    output_cfg_t out[NUM_OUTPUTS];  // one entry per pixel strip
} config_t;

// The settings in use right now (a RAM copy, loaded at startup)
extern config_t cfg;

// Fill a record with the factory defaults
void config_defaults(config_t *c);

// Check every field of a record is in range. Returns 1 if good.
int config_valid(const config_t *c);

// Is this text acceptable as a time server name? Letters, digits,
// dots and dashes only, short enough to fit, and empty is allowed.
// Returns 1 if good. len = how many characters to look at.
int config_host_ok(const char *s, uint32_t len);

// How many universes an output needs for its pixels: 170 pixels
// fit in each, so 1000 pixels need 6.
uint32_t config_universes(const output_cfg_t *o);

// Would going from settings a to settings b change how the board
// gets its IP address? Returns 1 if the address must be set up again.
int config_net_changed(const config_t *a, const config_t *b);

// Load cfg from flash, or use the defaults if nothing is stored
void config_load(void);

// Store a record in flash. Blocks for 1-2 seconds while the flash
// sector is erased. Returns 1 if it was written and read back OK.
int config_save(const config_t *c);

// Start using new settings straight away, without a restart:
// copies them into cfg and tells every part of the program.
void config_apply(const config_t *n);

// Wipe the stored settings (factory reset)
void config_erase(void);

#endif
