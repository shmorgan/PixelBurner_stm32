// config.h - the user's settings, kept in flash so they survive
// power off. Changed from the web page (see web.c).
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

// One universe carries 512 channels = 170 whole RGB pixels
#define MAX_PIXELS  170

// The settings record, exactly as it is stored in flash.
// Every field is placed so there are no hidden gaps: that lets
// two records be compared with memcmp. Size: 28 bytes (7 words).
typedef struct {
    uint32_t magic;         // marks "a valid record is stored here"
    uint8_t  use_dhcp;      // 1 = ask a DHCP server, 0 = static
    uint8_t  pin;           // output pin: index into pixel.c's table
    uint16_t num_pixels;    // 1 to MAX_PIXELS
    uint8_t  ip[4];         // static IP address
    uint8_t  mask[4];       // static netmask
    uint8_t  gateway[4];    // static router address
    uint8_t  ntp[4];        // time server (0.0.0.0 = don't ask)
    int16_t  tz_minutes;    // local time = UTC + this many minutes
    uint16_t reserved;      // keeps the size a multiple of 4
} config_t;

// The settings in use right now (a RAM copy, loaded at startup)
extern config_t cfg;

// Fill a record with the factory defaults
void config_defaults(config_t *c);

// Check every field of a record is in range. Returns 1 if good.
int config_valid(const config_t *c);

// Load cfg from flash, or use the defaults if nothing is stored
void config_load(void);

// Store a record in flash. Blocks for 1-2 seconds while the flash
// sector is erased. Returns 1 if it was written and read back OK.
int config_save(const config_t *c);

// Wipe the stored settings (factory reset)
void config_erase(void);

#endif
