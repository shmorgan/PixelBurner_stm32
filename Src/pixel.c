// pixel.c - driving a WS2811 / WS2812 pixel strip
//
// HOW THE STRIP IS DRIVEN
//
//   pixel_set() -> draw buffer -> (swap) -> send buffer
//               -> DMA1 stream 2 -> Timer 3 compare register
//               -> output pin -> strip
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
// TWO BUFFERS
//   The DMA reads the "send" buffer while it is busy, so new
//   colors are written to a separate "draw" buffer. The two swap
//   places at the moment a new transfer starts.
//
// WHICH PINS CAN BE USED
//   The pin must be wired inside the chip to one of Timer 3's
//   four outputs. pins[] below lists every such pin that is free
//   on the NUCLEO-F767ZI. All four timer channels share the same
//   timer and the same DMA stream, so only the pin, the compare
//   register and a couple of control bits differ between them.

#include "board.h"
#include "config.h"
#include "pixel.h"

// ---------- Timer 3 ----------
// (Careful: 0x40000000 is Timer 2. Timer 3 starts 0x400 later.)
#define TIM3_BASE      0x40000400u
// Start/stop the timer
#define TIM3_CR1       REG(TIM3_BASE + 0x00)
// Lets the timer request DMA transfers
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

// ---------- DMA1 stream 2 (serves "Timer 3 update") ----------
// Writing 1s here clears DMA status flags
#define DMA1_LIFCR     REG(0x40026008)
// Stream control
#define DMA_CR         REG(0x40026040)
// Number of values still to copy
#define DMA_NDTR       REG(0x40026044)
// Peripheral address: where the values go
#define DMA_PAR        REG(0x40026048)
// Memory address: where the values come from
#define DMA_M0AR       REG(0x4002604C)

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
    { "PB0 (D33, also green LED LD1)", GPIOB, 0, 3 },
    { "PB1 (A6)",                      GPIOB, 1, 4 },
    { "PA6 (D12)",                     GPIOA, 6, 1 },
    { "PB4 (D25)",                     GPIOB, 4, 1 },
    { "PB5 (D22)",                     GPIOB, 5, 2 },
    { "PC6 (D16)",                     GPIOC, 6, 1 },
    { "PC7 (D21)",                     GPIOC, 7, 2 },
    { "PC8 (D43)",                     GPIOC, 8, 3 },
    { "PC9 (D44)",                     GPIOC, 9, 4 },
};
#define PIN_COUNT  (sizeof pins / sizeof pins[0])

// ---------- Memory the hardware reads ----------
// One timer compare value per bit. Two buffers, see the top.
static uint16_t  buf_a[BUF_MAX], buf_b[BUF_MAX];
// Where pixel_set() writes
static uint16_t *draw_buf = buf_a;
// What the DMA is sending (or sent last)
static uint16_t *send_buf = buf_b;

// ---------- State ----------
// Number of values in one transfer: pixels * 24 + 2
static uint32_t send_len;
// Address of the compare register of the chosen timer channel
static uint32_t ccr_addr;
// 1 while the DMA is clocking a frame out
static uint8_t  busy;
// 1 when new colors are waiting to be sent
static uint8_t  pending;
// When the last transfer finished (for the latch gap)
static uint32_t done_ms;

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
 * Returns: the pin's display name, such as "PC6 (D16)"
 */
const char *pixel_pin_name(uint32_t index)
{
    return index < PIN_COUNT ? pins[index].name : "?";
}

// ---------- Sending ----------

/*
 * Hand the draw buffer to the DMA and start clocking it out.
 * Returns immediately; pixel_task() notices when it is done.
 */
static void start_send(void)
{
    // Swap: what was drawn becomes what is sent
    uint16_t *t = send_buf;
    send_buf = draw_buf;
    draw_buf = t;
    // Give the new draw buffer the same picture, so that setting
    // just one pixel later does not bring back an old frame
    memcpy(draw_buf, send_buf, send_len * 2);

    // No DMA requests while the stream is being set up
    TIM3_DIER = 0;
    // Old "complete" flags would block restarting the stream
    DMA1_LIFCR = 0x3Du << 16;
    // Destination stays fixed: the timer's pulse width register
    DMA_PAR  = ccr_addr;
    // Source starts at the first bit of the first pixel
    DMA_M0AR = (uint32_t)send_buf;
    // Counts down to 0 as values are copied
    DMA_NDTR = send_len;
    // CHSEL=5 (Timer 3 update), MSIZE=16 bit, PSIZE=16 bit,
    // MINC (advance in memory), DIR = memory to peripheral
    DMA_CR = (5u << 25) | (1u << 13) | (1u << 11)
           | (1u << 10) | (1u << 6);
    // The stream is now armed and waiting for requests
    DMA_CR |= 1u;
    // UDE bit: every timer period now moves one value
    TIM3_DIER = 1u << 8;

    busy = 1;
    pending = 0;
}

/*
 * Housekeeping, called on every pass of the main loop.
 *
 * It spots the end of a transfer, and starts the next one once
 * the line has rested low. WS2812 pixels only show their new
 * color after the data line has been quiet for a moment (the
 * "latch gap"), so two frames must never run together.
 */
void pixel_task(void)
{
    uint32_t now = millis();

    // The DMA counts NDTR down to 0 as it works. 0 = all sent.
    if (busy && DMA_NDTR == 0) {
        busy = 0;
        // Stop the timer asking for more
        TIM3_DIER = 0;
        // The latch gap starts now
        done_ms = now;
    }
    // "2 ticks later" guarantees at least 1 full millisecond of
    // quiet line, whatever moment within a tick we finished at
    if (pending && !busy && now - done_ms >= 2) start_send();
}

/*
 * Ask for the colors stored with pixel_set() to be shown.
 * Never waits: if the strip is still busy with the last frame,
 * the newest colors go out as soon as it is free.
 */
void pixel_show(void)
{
    pending = 1;
    // Start straight away if the strip is idle
    pixel_task();
}

/*
 * Store one pixel's color as 24 pulse widths. Nothing is sent
 * until pixel_show() is called.
 *
 * Inputs : n - pixel number, 0 is nearest the data input
 *          r, g, b - brightness 0 to 255
 */
void pixel_set(uint32_t n, uint8_t r, uint8_t g, uint8_t b)
{
    // Never write past the configured strip length
    if (n >= cfg.num_pixels) return;
    // Pack the color into one 24-bit number: GGGGGGGG RRRRRRRR BBBBBBBB
    uint32_t c = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b; // GRB
    // Each pixel owns 24 slots in the buffer
    uint16_t *slot = draw_buf + n * 24;
    // Walk the 24 bits from the top (bit 23) downward.
    // A 1 bit gets a long pulse, a 0 bit a short one.
    for (int i = 0; i < 24; i++)
        slot[i] = (c & (0x800000u >> i)) ? T1H : T0H;
}

/*
 * Show a status color on pixel 1 with the others off.
 *
 * Inputs : r, g, b - the color
 */
void pixel_status(uint8_t r, uint8_t g, uint8_t b)
{
    // Pixel 1 shows the status color
    pixel_set(0, r, g, b);
    // All other pixels off
    for (uint32_t i = 1; i < cfg.num_pixels; i++) pixel_set(i, 0, 0, 0);
    // Send it to the strip
    pixel_show();
}

// ---------- Setup ----------

/*
 * Set up Timer 3 and its DMA stream to produce pulses on the pin
 * chosen in the settings, then blank the strip.
 */
void pixel_init(void)
{
    // The chosen pin (config_valid() made sure the index is good)
    const pixel_pin_t *p = &pins[cfg.pin];
    // Timer channels are numbered 1-4; ch counts from 0
    uint32_t ch = p->channel - 1;

    RCC_AHB1ENR |= 1u << 21;                 // DMA1 clock
    RCC_APB1ENR |= 1u << 1;                  // TIM3 clock
    // Reading back gives the clocks a moment to start
    (void)RCC_APB1ENR;

    // Alternate function 2 connects the pin to Timer 3
    pin_af(p->port, p->pin, 2);
    // The pin drives a long wire: slow edges reduce ringing.
    // OSPEEDR (+0x08) has two bits per pin, 00 = slowest.
    REG(p->port + 0x08) &= ~(3u << (p->pin * 2));

    // 120 ticks at 96 MHz = 1.25 us, one pixel bit
    TIM3_ARR = BIT_TICKS - 1;
    // The pulse width register of our channel (4 bytes apart)
    ccr_addr = TIM3_CCR1 + ch * 4;
    // Pulse width 0: the line rests low
    REG(ccr_addr) = 0;
    // Output mode. CCMR1 holds channels 1 and 2, CCMR2 (4 bytes
    // on) holds 3 and 4, each channel using 8 bits. Within them:
    // mode 6 = PWM 1 (high for the first part of each period),
    // bit 3 = "preload": a new width takes effect cleanly at the
    // start of the next period, never in the middle of a pulse.
    REG(TIM3_CCMR1 + (ch / 2) * 4) = ((6u << 4) | (1u << 3)) << ((ch % 2) * 8);
    // CCER has 4 bits per channel; the lowest enables the output
    TIM3_CCER = 1u << (ch * 4);
    // Load the settings now. Without this they would wait for
    // the first overflow.
    TIM3_EGR = 1;
    // Bit 7 = buffer ARR changes, bit 0 = count
    TIM3_CR1 = (1u << 7) | 1u;

    // ----- Blank the longest possible strip, once -----
    // After a restart the strip still shows its old colors. If
    // the pixel count was just made smaller, the pixels beyond
    // the new end would stay lit forever, so send "black" to all
    // MAX_PIXELS this one time. A "0" bit is still a short pulse.
    for (uint32_t i = 0; i < MAX_PIXELS * 24; i++) draw_buf[i] = T0H;
    send_len = BUF_MAX;
    pixel_show();
    // Startup is the one place where we simply wait for the DMA.
    // It needs about 5 ms. Give up after 100 ms, so that a fault
    // in the pixel output can never stop the rest of the board
    // (network, web page, console) from starting.
    uint32_t start_ms = millis();
    while ((pending || busy) && millis() - start_ms < 100) pixel_task();
    if (pending || busy) {
        print("Pixels: output did not start, check pixel.c\r\n");
        busy = 0;
        pending = 0;
    }

    // ----- From now on, send only the configured pixels -----
    send_len = cfg.num_pixels * 24 + 2;
    // The two slots after the last pixel must be 0 (no pulse),
    // so the pin is left low when the transfer ends
    draw_buf[send_len - 2] = draw_buf[send_len - 1] = 0;
    send_buf[send_len - 2] = send_buf[send_len - 1] = 0;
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
