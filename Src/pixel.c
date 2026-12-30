// pixel.c - driving WS2811 / WS2812 pixel strips
//
// HOW A STRIP IS DRIVEN
//
//   pixel_levels ("the picture", 3 bytes per pixel)
//        -> encode() -> send buffer (one pulse width per bit)
//        -> a DMA1 stream -> a Timer 3 compare register
//        -> output pin -> strip
//
// A WS2812 bit is one pulse in a 1.25 us period. A short pulse
// means 0, a long pulse means 1. Timer 3 makes the pulses (PWM).
// For every bit, the pulse width has to change, 800 000 times a
// second. The CPU could never keep that up reliably, so the DMA
// hardware does it: each time the timer finishes a period it asks
// the DMA for the next pulse width, and the DMA copies it from
// our buffer into the timer. The CPU only says "start" and is
// then free to handle the network while the bits go out.
//
// TWO STRIPS FROM ONE TIMER
//   Timer 3 has four outputs ("channels"). They share the one
//   counter, so they all tick in step, but each has its own
//   compare register (its own pulse width) and its own DMA stream
//   to refill it:
//
//       channel 1 -> DMA1 stream 4       channel 3 -> DMA1 stream 7
//       channel 2 -> DMA1 stream 5       channel 4 -> DMA1 stream 2
//
//   So each strip needs a timer channel to itself, and two strips
//   can never share one. That is the only rule for choosing pins.
//
// THE PICTURE AND THE SEND BUFFER
//   New colors can arrive at any moment, even while a strip is in
//   the middle of being sent. They are stored in pixel_levels,
//   which the DMA never looks at. Only when a strip is idle is its
//   picture turned into pulse widths (encode) and sent. The DMA
//   therefore never reads a buffer that is being changed.
//
// WHICH PINS CAN BE USED
//   The pin must be wired inside the chip to one of Timer 3's
//   four outputs. pins[] below lists every such pin that is free
//   on the NUCLEO-F767ZI.

#include "board.h"
#include "config.h"
#include "pixel.h"

// ---------- Timer 3 ----------
// (Careful: 0x40000000 is Timer 2. Timer 3 starts 0x400 later.)
#define TIM3_BASE      0x40000400u
// Start/stop the timer
#define TIM3_CR1       REG(TIM3_BASE + 0x00)
// Chooses the moment at which DMA requests are made
#define TIM3_CR2       REG(TIM3_BASE + 0x04)
// Lets the timer request DMA transfers, one switch per channel
#define TIM3_DIER      REG(TIM3_BASE + 0x0C)
// Software-generated timer events
#define TIM3_EGR       REG(TIM3_BASE + 0x14)
// Output mode for channels 1+2 (CCMR1) and 3+4 (CCMR2, at +0x1C)
#define TIM3_CCMR1     (TIM3_BASE + 0x18)
// Connects channels to their pins
#define TIM3_CCER      REG(TIM3_BASE + 0x20)
// The period, in timer ticks
#define TIM3_ARR       REG(TIM3_BASE + 0x2C)
// Pulse width of channel 1. Channels 2, 3, 4 follow at +4 each
#define TIM3_CCR1      (TIM3_BASE + 0x34)

// ---------- DMA1 ----------
#define DMA1_BASE      0x40026000u
// Writing 1s here clears status flags: streams 0-3, and 4-7
#define DMA1_LIFCR     REG(DMA1_BASE + 0x08)
#define DMA1_HIFCR     REG(DMA1_BASE + 0x0C)
// Each stream has the same four registers, 0x18 bytes apart.
// s = stream number, 0 to 7.
// Stream control
#define DMA_CR(s)      REG(DMA1_BASE + 0x10 + 0x18 * (s))
// Number of values still to copy
#define DMA_NDTR(s)    REG(DMA1_BASE + 0x14 + 0x18 * (s))
// Peripheral address: where the values go
#define DMA_PAR(s)     REG(DMA1_BASE + 0x18 + 0x18 * (s))
// Memory address: where the values come from
#define DMA_M0AR(s)    REG(DMA1_BASE + 0x1C + 0x18 * (s))

// The stream that is wired to each timer channel's DMA request.
// This is fixed inside the chip (reference manual, "DMA1 request
// mapping", the row for request number 5). Index 0 = channel 1.
static const uint8_t channel_stream[4] = { 4, 5, 7, 2 };

// ---------- Bit timing ----------
// The timer runs at 96 MHz (10.4 ns per tick).
// BIT_TICKS = one bit period, T0H = high time of a 0, T1H = of a 1.
#define BIT_TICKS  120   // 1.25 us
#define T0H        38    // 0.40 us
#define T1H        77    // 0.80 us

// 24 bits per pixel, plus 2 zeros so the pin ends low
#define BUF_MAX    (MAX_PIXELS * 24 + 2)

// One pin that can drive a strip
typedef struct {
    const char *name;       // shown on the settings page
    uint32_t    port;       // GPIO port base address
    uint8_t     pin;        // 0 to 15
    uint8_t     channel;    // Timer 3 channel, 1 to 4
} pixel_pin_t;

// Every free pin that carries a Timer 3 output (alternate
// function 2). The label in brackets is the name printed on the
// board's Zio connectors. PA7 would also work electrically, but
// Ethernet uses it, so it is deliberately left out.
// IMPORTANT: settings store the INDEX into this table, so only
// ever add new pins at the end.
static const pixel_pin_t pins[] = {
    { "PB0 (D33, also green LED LD1), timer channel 3", GPIOB, 0, 3 },
    { "PB1 (A6), timer channel 4",                      GPIOB, 1, 4 },
    { "PA6 (D12), timer channel 1",                     GPIOA, 6, 1 },
    { "PB4 (D25), timer channel 1",                     GPIOB, 4, 1 },
    { "PB5 (D22), timer channel 2",                     GPIOB, 5, 2 },
    { "PC6 (D16), timer channel 1",                     GPIOC, 6, 1 },
    { "PC7 (D21), timer channel 2",                     GPIOC, 7, 2 },
    { "PC8 (D43), timer channel 3",                     GPIOC, 8, 3 },
    { "PC9 (D44), timer channel 4",                     GPIOC, 9, 4 },
};
#define PIN_COUNT  (sizeof pins / sizeof pins[0])

// One color order: which of red (0), green (1) and blue (2) a
// strip expects first, second and third on its data wire
typedef struct {
    const char *name;       // shown on the settings page
    uint8_t     first, second, third;
} pixel_order_t;

// Pixel chips do not agree on the order. WS2812 strips want
// green first ("GRB"); many WS2811 strings and modules want red
// first ("RGB"); the rest turn up now and then. If red and green
// are swapped on your strip, this setting is the cure.
// IMPORTANT: settings store the INDEX into this table, so only
// ever add new orders at the end. Entry 0 is the default.
static const pixel_order_t orders[] = {
    { "GRB (WS2812 strips)",  1, 0, 2 },
    { "RGB (many WS2811)",    0, 1, 2 },
    { "RBG",                  0, 2, 1 },
    { "GBR",                  1, 2, 0 },
    { "BRG",                  2, 0, 1 },
    { "BGR",                  2, 1, 0 },
};
#define ORDER_COUNT  (sizeof orders / sizeof orders[0])

// ---------- The picture ----------
// The color each pixel should have: red, green, blue, one byte
// each. Not "static": sacn.c writes it and web.c reads it.
// Pixels beyond an output's configured count are always kept 0.
uint8_t pixel_levels[NUM_OUTPUTS][MAX_PIXELS * 3];

// Strip refreshes per second, for the web page and console
uint32_t pixel_fps[NUM_OUTPUTS];

// ---------- Counters for the Stats tab (see pixel.h) ----------
// Transfers started so far (also used to work out pixel_fps)
uint32_t pixel_sent[NUM_OUTPUTS];
// Requests that were merged into a later one: the strip was busy
uint32_t pixel_merged[NUM_OUTPUTS];
// Transfers given up because the hardware did not finish them
uint32_t pixel_faults[NUM_OUTPUTS];
// For the rate: pixel_sent as it was when pixel_fps was last
// worked out
static uint32_t rate_sent[NUM_OUTPUTS];

// ---------- Memory the hardware reads ----------
// One timer compare value per bit, one buffer per strip. Each is
// about 48 KB: 1000 pixels x 24 bits x 2 bytes.
static uint16_t send_buf[NUM_OUTPUTS][BUF_MAX];

// A lookup table that turns one color byte into its 8 pulse
// widths, most significant bit first. Working this out once at
// startup makes encode() several times faster than testing
// every bit of every pixel again for every frame.
static uint16_t width_table[256][8];

// ---------- State of each output ----------
typedef struct {
    uint8_t  attached;      // 1 while a pin and timer channel are ours
    uint8_t  pin;           // which entry of pins[] that is
    uint8_t  stream;        // the DMA1 stream that feeds our channel
    uint8_t  busy;          // 1 while the DMA is clocking a frame out
    uint8_t  pending;       // 1 when the picture is waiting to be sent
    uint8_t  wipe;          // 1 = the next frame covers MAX_PIXELS
    uint8_t  order;         // color order: which entry of orders[]
    uint16_t count;         // pixels on this strip
    uint32_t request_bit;   // our channel's DMA request switch in DIER
    uint32_t ccr_addr;      // address of our channel's compare register
    uint32_t start_ms;      // when the transfer in progress began
    uint32_t done_ms;       // when the last one finished (latch gap)
} output_t;

static output_t outs[NUM_OUTPUTS];

// Which step of the startup sequence we are on right now
static int      led_state = PIXEL_WAIT_IP;
// When this step began
static uint32_t led_state_ms;

// ---------- The pin list, for the settings page ----------

/*
 * Returns: how many pins can be chosen
 */
uint32_t pixel_pin_count(void)
{
    return PIN_COUNT;
}

/*
 * Inputs : index - 0 to pixel_pin_count() - 1
 * Returns: the pin's display name, such as "PC6 (D16), timer channel 1"
 */
const char *pixel_pin_name(uint32_t index)
{
    return index < PIN_COUNT ? pins[index].name : "?";
}

/*
 * Inputs : index - 0 to pixel_pin_count() - 1
 * Returns: the Timer 3 channel the pin is wired to, 1 to 4
 *          (0 for a bad index)
 */
uint32_t pixel_pin_channel(uint32_t index)
{
    return index < PIN_COUNT ? pins[index].channel : 0;
}

/*
 * Returns: how many color orders can be chosen
 */
uint32_t pixel_order_count(void)
{
    return ORDER_COUNT;
}

/*
 * Inputs : index - 0 to pixel_order_count() - 1
 * Returns: the order's display name, such as "GRB (WS2812 strips)"
 */
const char *pixel_order_name(uint32_t index)
{
    return index < ORDER_COUNT ? orders[index].name : "?";
}

// ---------- Sending ----------

/*
 * Turn part of an output's picture into pulse widths.
 *
 * Inputs : n     - output number
 *          count - how many pixels to encode, from the first
 * Returns: the number of values now in the send buffer
 */
static uint32_t encode(uint32_t n, uint32_t count)
{
    const uint8_t *rgb  = pixel_levels[n];
    uint16_t      *slot = send_buf[n];

    // Which color the strip wants first, second and third. In the
    // picture, byte 0 is red, 1 is green, 2 is blue.
    const pixel_order_t *order = &orders[outs[n].order];
    uint32_t a = order->first, b = order->second, c = order->third;

    // Each pixel owns 24 slots: 8 for each color, in the strip's
    // own order. Each memcpy copies the 8 ready-made pulse widths
    // (16 bytes) for one color byte.
    for (uint32_t i = 0; i < count; i++) {
        memcpy(slot,      width_table[rgb[a]], 16);
        memcpy(slot + 8,  width_table[rgb[b]], 16);
        memcpy(slot + 16, width_table[rgb[c]], 16);
        slot += 24;
        rgb  += 3;
    }
    // Two slots of 0 (no pulse at all) after the last pixel, so
    // the pin is left low when the transfer ends
    slot[0] = slot[1] = 0;
    return count * 24 + 2;
}

/*
 * Clear the status flags of one DMA stream. Old "complete" flags
 * would block the stream from being started again.
 *
 * Inputs : s - stream number, 0 to 7
 */
static void dma_clear_flags(uint32_t s)
{
    // Each stream has 6 flag bits. Streams 0-3 are in one
    // register and 4-7 in the other, at these bit positions.
    static const uint8_t shift[4] = { 0, 6, 16, 22 };
    // 0x3D = all the flags of one stream (one bit of the 6 is unused)
    uint32_t bits = 0x3Du << shift[s % 4];
    if (s < 4) DMA1_LIFCR = bits;
    else       DMA1_HIFCR = bits;
}

/*
 * Stop an output's DMA stream, whether or not it has finished.
 *
 * Inputs : o - the output
 */
static void stop_stream(output_t *o)
{
    // The timer stops asking for values...
    TIM3_DIER &= ~o->request_bit;
    // ...and the stream is switched off (bit 0 = enable)
    DMA_CR(o->stream) &= ~1u;
    // The bit reads back as 0 once the stream has really stopped.
    // Give up eventually instead of hanging forever.
    uint32_t tries = 100000;
    while ((DMA_CR(o->stream) & 1u) && --tries) {}
    o->busy = 0;
}

/*
 * Encode an output's picture and start clocking it out.
 * Returns once the DMA is running; service() notices when it is
 * done. Only call this while the output is idle.
 *
 * Inputs : n - output number
 */
static void start_send(uint32_t n)
{
    output_t *o = &outs[n];
    uint32_t  s = o->stream;

    // Normally only the configured pixels are sent. A "wipe" sends
    // black to every pixel that could be out there as well, so
    // that a strip which was made shorter does not keep old colors
    // on the pixels beyond its new end. (The picture is always 0
    // there, and a "0" bit is still a short pulse.)
    uint32_t len = encode(n, o->wipe ? MAX_PIXELS : o->count);
    o->wipe = 0;

    // No DMA requests while the stream is being set up
    TIM3_DIER &= ~o->request_bit;
    dma_clear_flags(s);
    // Destination stays fixed: our channel's pulse width register
    DMA_PAR(s)  = o->ccr_addr;
    // Source starts at the first bit of the first pixel
    DMA_M0AR(s) = (uint32_t)send_buf[n];
    // Counts down to 0 as values are copied
    DMA_NDTR(s) = len;
    // CHSEL=5 (the Timer 3 requests), MSIZE=16 bit, PSIZE=16 bit,
    // MINC (advance in memory), DIR = memory to peripheral
    DMA_CR(s) = (5u << 25) | (1u << 13) | (1u << 11)
              | (1u << 10) | (1u << 6);
    // The stream is now armed and waiting for requests
    DMA_CR(s) |= 1u;
    // Every timer period now moves one value
    TIM3_DIER |= o->request_bit;

    o->busy = 1;
    o->pending = 0;
    o->start_ms = millis();
    // Counted for the Stats tab and for the refresh rate
    pixel_sent[n]++;
}

/*
 * Look after one output: spot the end of a transfer, and start
 * the next one once the line has rested low. WS2812 pixels only
 * show their new color after the data line has been quiet for a
 * moment (the "latch gap"), so two frames must never run together.
 *
 * Inputs : n   - output number
 *          now - current time in milliseconds
 */
static void service(uint32_t n, uint32_t now)
{
    output_t *o = &outs[n];
    if (!o->attached) return;

    if (o->busy) {
        // The DMA counts NDTR down to 0 as it works. 0 = all sent.
        if (DMA_NDTR(o->stream) == 0) {
            o->busy = 0;
            // Stop the timer asking for more
            TIM3_DIER &= ~o->request_bit;
            // The latch gap starts now
            o->done_ms = now;
        } else if (now - o->start_ms > 100) {
            // The longest possible transfer takes 30 ms. Still not
            // done after 100? Something is wrong with the timer or
            // DMA setup. Give up on this frame, so that a fault
            // here can never stop new frames from being tried.
            stop_stream(o);
            o->done_ms = now;
            pixel_faults[n]++;
            print("Pixels: output "); print_num(n + 1);
            print(" did not finish, check pixel.c\r\n");
        }
    }
    // "2 ticks later" guarantees at least 1 full millisecond of
    // quiet line, whatever moment within a tick we finished at
    if (o->pending && !o->busy && now - o->done_ms >= 2) start_send(n);
}

/*
 * Housekeeping, called on every pass of the main loop.
 */
void pixel_task(void)
{
    // For the rate: when we last measured. (The counts at that
    // moment are in rate_sent, near the top of this file.)
    static uint32_t rate_ms;
    uint32_t now = millis();

    for (uint32_t n = 0; n < NUM_OUTPUTS; n++) service(n, now);

    // ----- refreshes per second, measured every 2 seconds -----
    if (now - rate_ms >= 2000) {
        for (uint32_t n = 0; n < NUM_OUTPUTS; n++) {
            pixel_fps[n] = (pixel_sent[n] - rate_sent[n]) * 1000
                         / (now - rate_ms);
            rate_sent[n] = pixel_sent[n];
        }
        rate_ms = now;
    }
}

/*
 * Ask for an output's picture to be shown.
 * Never waits: if the strip is still busy with the last frame,
 * the newest picture goes out as soon as it is free.
 *
 * Inputs : out - output number
 */
void pixel_show(uint32_t out)
{
    if (out >= NUM_OUTPUTS) return;
    // Is a picture already waiting for the strip to become free?
    // Then that request and this one go out as a single refresh.
    // The strip gets the newest colors either way; the Stats tab
    // shows how often it happens.
    if (outs[out].pending) pixel_merged[out]++;
    outs[out].pending = 1;
    // Start straight away if the strip is idle
    service(out, millis());
}

/*
 * Set the counters shown on the Stats tab back to 0.
 */
void pixel_stats_reset(void)
{
    memset(pixel_sent, 0, sizeof pixel_sent);
    memset(pixel_merged, 0, sizeof pixel_merged);
    memset(pixel_faults, 0, sizeof pixel_faults);
    // The refresh rate is the difference between two readings of
    // pixel_sent, so the older reading must go back to 0 as well
    memset(rate_sent, 0, sizeof rate_sent);
}

/*
 * Store one pixel's color in the picture. Nothing is sent until
 * pixel_show() is called.
 *
 * Inputs : out - output number
 *          n   - pixel number, 0 is nearest the data input
 *          r, g, b - brightness 0 to 255
 */
void pixel_set(uint32_t out, uint32_t n, uint8_t r, uint8_t g, uint8_t b)
{
    // Never write past the configured strip length
    if (out >= NUM_OUTPUTS || n >= outs[out].count) return;
    uint8_t *rgb = pixel_levels[out] + n * 3;
    rgb[0] = r;
    rgb[1] = g;
    rgb[2] = b;
}

/*
 * Make every pixel of one output black.
 *
 * Inputs : out - output number
 */
void pixel_clear(uint32_t out)
{
    if (out >= NUM_OUTPUTS) return;
    memset(pixel_levels[out], 0, outs[out].count * 3);
    pixel_show(out);
}

/*
 * Show a status color on pixel 1 of every strip, the others off.
 *
 * Inputs : r, g, b - the color
 */
void pixel_status(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint32_t n = 0; n < NUM_OUTPUTS; n++) {
        // All pixels off...
        memset(pixel_levels[n], 0, outs[n].count * 3);
        // ...then pixel 1 gets the status color
        pixel_set(n, 0, r, g, b);
        // Send it to the strip
        pixel_show(n);
    }
}

// ---------- Setup ----------

/*
 * Connect an output to a pin and that pin's timer channel.
 *
 * Inputs : n     - output number
 *          index - which entry of pins[]
 */
static void attach(uint32_t n, uint32_t index)
{
    output_t          *o = &outs[n];
    const pixel_pin_t *p = &pins[index];
    // Timer channels are numbered 1-4; ch counts from 0
    uint32_t ch = p->channel - 1;

    o->pin    = index;
    o->stream = channel_stream[ch];
    // DIER bits 9 to 12 are the DMA request switches of
    // channels 1 to 4 (CC1DE ... CC4DE)
    o->request_bit = 1u << (9 + ch);
    // The pulse width register of our channel (4 bytes apart)
    o->ccr_addr = TIM3_CCR1 + ch * 4;
    // Pulse width 0: the line rests low
    REG(o->ccr_addr) = 0;

    // Output mode. CCMR1 holds channels 1 and 2, CCMR2 (4 bytes
    // on) holds 3 and 4, each channel using 8 bits. Within them:
    // mode 6 = PWM 1 (high for the first part of each period),
    // bit 3 = "preload": a new width takes effect cleanly at the
    // start of the next period, never in the middle of a pulse.
    // Only our channel's 8 bits are changed: the other half of the
    // register may belong to the other output.
    uint32_t ccmr  = TIM3_CCMR1 + (ch / 2) * 4;
    uint32_t shift = (ch % 2) * 8;
    REG(ccmr) = (REG(ccmr) & ~(0xFFu << shift))
              | (((6u << 4) | (1u << 3)) << shift);
    // CCER has 4 bits per channel; the lowest enables the output
    TIM3_CCER |= 1u << (ch * 4);

    // Alternate function 2 connects the pin to Timer 3
    pin_af(p->port, p->pin, 2);
    // The pin drives a long wire: slow edges reduce ringing.
    // OSPEEDR (+0x08) has two bits per pin, 00 = slowest.
    REG(p->port + 0x08) &= ~(3u << (p->pin * 2));

    o->attached = 1;
}

/*
 * Let go of an output's pin and timer channel. The pin is left
 * as a plain output held low, so a strip still wired to it sees a
 * quiet data line rather than a floating one.
 *
 * Inputs : n - output number
 */
static void detach(uint32_t n)
{
    output_t          *o = &outs[n];
    const pixel_pin_t *p = &pins[o->pin];
    uint32_t ch = p->channel - 1;

    stop_stream(o);
    // Disconnect the channel from its pin, pulse width back to 0
    TIM3_CCER &= ~(1u << (ch * 4));
    REG(o->ccr_addr) = 0;
    // BSRR (+0x18): writing bit n+16 sets the pin's level to low
    REG(p->port + 0x18) = 1u << (p->pin + 16);
    // MODER, two bits per pin: 01 = plain output
    REG(p->port) = (REG(p->port) & ~(3u << (p->pin * 2)))
                 | (1u << (p->pin * 2));

    o->attached = 0;
    o->pending = 0;
}

/*
 * Make the outputs match the settings in cfg. Called once at
 * startup and again every time the settings are changed, so it
 * looks at what each output is doing now and changes only what
 * is different:
 *
 *   pixel count changed -> used from the next frame on. If the
 *                          strip got shorter, the pixels beyond
 *                          the new end are blanked once.
 *   color order changed -> the picture is sent again, encoded
 *                          in the new order.
 *   pin changed         -> the strip on the old pin is blanked,
 *                          then the output moves to the new pin.
 *
 * Moving a pin is the one case that waits (for the blanking
 * frame, up to about 65 ms). It only happens when someone saves
 * new settings, which has just paused the board for far longer.
 */
void pixel_apply(void)
{
    // ----- Step 1: leave any pin that is no longer wanted -----
    // All the leaving is done before any of the joining, so that
    // two outputs can even swap pins with each other.
    for (uint32_t n = 0; n < NUM_OUTPUTS; n++) {
        output_t *o = &outs[n];
        if (!o->attached || o->pin == cfg.out[n].pin) continue;

        // Send black to every pixel that could be on the old pin
        memset(pixel_levels[n], 0, sizeof pixel_levels[n]);
        o->wipe = 1;
        o->pending = 1;
        // Wait for it to go out: at worst the frame in progress
        // (30 ms), the latch gap, and then the black one (30 ms)
        uint32_t start_ms = millis();
        while ((o->pending || o->busy) && millis() - start_ms < 200)
            pixel_task();
        detach(n);
    }

    // ----- Step 2: pins and pixel counts as the settings say -----
    for (uint32_t n = 0; n < NUM_OUTPUTS; n++) {
        output_t *o = &outs[n];
        uint32_t  count = cfg.out[n].num_pixels;

        if (!o->attached) {
            // A pin we were not driving until now. The strip on it
            // may still show old colors: blank all of it once.
            attach(n, cfg.out[n].pin);
            o->wipe = 1;
        } else if (count == o->count && cfg.out[n].order == o->order) {
            // Nothing about this output changed: leave it alone
            continue;
        }
        // The color order is used by encode() from the next frame
        o->order = cfg.out[n].order;
        if (count < o->count) {
            // Shorter strip: forget the colors beyond the new end,
            // and blank those pixels on the strip itself
            memset(pixel_levels[n] + count * 3, 0, (MAX_PIXELS - count) * 3);
            o->wipe = 1;
        }
        o->count = count;
        // Send a frame with the new length
        o->pending = 1;
    }
}

/*
 * One-time setup of Timer 3, shared by all the outputs, then
 * connect the outputs as the settings say.
 */
void pixel_init(void)
{
    RCC_AHB1ENR |= 1u << 21;                 // DMA1 clock
    RCC_APB1ENR |= 1u << 1;                  // TIM3 clock
    // Reading back gives the clocks a moment to start
    (void)RCC_APB1ENR;

    // Fill the lookup table: for each possible color byte, the
    // 8 pulse widths that send it, highest bit first. A 1 bit
    // gets a long pulse, a 0 bit a short one.
    for (uint32_t value = 0; value < 256; value++)
        for (uint32_t bit = 0; bit < 8; bit++)
            width_table[value][bit] = (value & (0x80u >> bit)) ? T1H : T0H;

    // 120 ticks at 96 MHz = 1.25 us, one pixel bit
    TIM3_ARR = BIT_TICKS - 1;
    // CCDS (bit 3): each channel asks its DMA stream for the next
    // value when the timer PERIOD ends, rather than at the moment
    // within the period when the pulse ends. That gives every
    // channel the same steady rhythm: one value per bit.
    TIM3_CR2 = 1u << 3;
    // Load the settings now. Without this they would wait for
    // the first overflow.
    TIM3_EGR = 1;
    // Bit 7 = buffer ARR changes, bit 0 = count
    TIM3_CR1 = (1u << 7) | 1u;

    // Pins, channels and pixel counts from the settings. This
    // also queues a first, all-black frame for each strip; the
    // main loop's pixel_task() sends it.
    pixel_apply();
}

// ---------- Startup light sequence ----------

/*
 * Returns: the current step of the startup sequence (PIXEL_...)
 */
int pixel_state(void)
{
    return led_state;
}

/*
 * Run the startup sequence: yellow until we have an IP, then
 * green 1 s, black 1 s, then live. It never blocks; it checks
 * the clock and returns, so the network stays serviced.
 *
 * Inputs : ip     - our address (first byte 0 = none)
 *          now_ms - current time in milliseconds
 */
void pixel_startup_task(const uint8_t *ip, uint32_t now_ms)
{
    if (!ip[0]) {                        // no address (or lost it)
        // Only redraw when the state actually changes
        if (led_state != PIXEL_WAIT_IP) {
            led_state = PIXEL_WAIT_IP;
            pixel_status(32, 24, 0);     // yellow
        }
    } else if (led_state == PIXEL_WAIT_IP) {
        // Address just arrived: go green and start the 1 s timer
        led_state = PIXEL_GREEN;
        led_state_ms = now_ms;
        pixel_status(0, 32, 0);          // green
    // Green has been shown for 1000 ms
    } else if (led_state == PIXEL_GREEN && now_ms - led_state_ms >= 1000) {
        led_state = PIXEL_BLACK;
        led_state_ms = now_ms;
        pixel_status(0, 0, 0);           // black
    // Black has been shown for 1000 ms: sACN may now drive the pixels
    } else if (led_state == PIXEL_BLACK && now_ms - led_state_ms >= 1000) {
        led_state = PIXEL_LIVE;
        print("Listening for sACN\r\n");
    }
}
