// pixelburner: an sACN (E1.31) pixel controller on a NUCLEO-F767ZI
// Bare metal: no HAL, no network library, no operating system.
// Debug console on the ST-LINK COM port (115200 8N1).

/*
 * THE SOURCE FILES
 *   main.c   - this file: clocks, console, the Ethernet driver,
 *              the small network protocols and the main loop
 *   pixel.c  - driving the two pixel strips (timer + DMA)
 *   sacn.c   - understanding sACN lighting packets
 *   web.c    - the web pages: status and settings
 *   ntp.c    - the real-time clock, time zones, and setting the
 *              clock from a time server
 *   dns.c    - names: looking up other computers (DNS) and
 *              answering to our own name (mDNS)
 *   config.c - the settings: stored in flash, applied on the fly
 *
 * HOW THE DATA FLOWS
 *
 *   sACN tool -> Ethernet cable -> PHY chip -> Ethernet MAC + its DMA
 *             -> frame buffers in RAM -> handle_frame() -> sacn.c
 *             -> the picture (3 bytes per pixel) -> pulse-width buffer
 *             -> DMA1 -> Timer 3 -> pin -> pixels      (once per strip)
 *
 * ORDER OF EVENTS
 *   1. Speed the chip up to 96 MHz.
 *   2. Start the 1 ms tick and the serial console.
 *   3. Load the settings from flash, start the pixel outputs.
 *   4. Set up Ethernet and wait for a cable link.
 *   5. Get an IP address: from a DHCP server, or the static one.
 *   6. Loop forever: handle received frames, and once a second
 *      check the link, the DHCP, DNS and NTP timers and print
 *      status.
 *      When there is nothing to do, sleep until an interrupt.
 *
 * WHO DOES THE WORK
 *   DMA engines move the bulk data without the CPU: one stores
 *   arriving Ethernet frames, and one per strip feeds pulse widths
 *   to the pixel timer. Three small interrupts help:
 *     SysTick  - counts milliseconds
 *     USART3   - sends console text from a buffer, one character
 *                at a time, so printing never makes anyone wait
 *     Ethernet - wakes the CPU when a frame has arrived
 *   Everything else is this one loop. It never waits for anything:
 *   it either has work to do or it sleeps.
 *
 * WORDS USED BELOW
 *   Register   : a fixed memory address that controls hardware.
 *   |=         : set bits, leaving the others alone.
 *   &= ~       : clear bits, leaving the others alone.
 *   1u << n    : a number with only bit n set.
 *   DMA        : hardware that copies data without the CPU.
 *   Descriptor : a small record telling DMA where data goes.
 *   Interrupt  : hardware making the CPU run a function at once.
 */

// REG(), the shared registers, and the services declared for
// the other files (millis, print, pin_af ...)
#include "board.h"
// The network variables and helpers the other files use
#include "net.h"
#include "config.h"
#include "pixel.h"
#include "sacn.h"
#include "web.h"
#include "ntp.h"
#include "dns.h"
// The program's version number, printed in the console banner
#include "version.h"

// ---------- Clocks and flash ----------
// Clock control: turns oscillators and the PLL on and off
#define RCC_CR         REG(0x40023800)
// PLL multiply and divide factors
#define RCC_PLLCFGR    REG(0x40023804)
// Chooses the system clock and the bus dividers
#define RCC_CFGR       REG(0x40023808)
// Holds AHB1 peripherals in reset
#define RCC_AHB1RSTR   REG(0x40023810)
// Clock switches: SYSCFG
#define RCC_APB2ENR    REG(0x40023844)
// Flash wait states and caches
#define FLASH_ACR      REG(0x40023C00)
// Selects MII or RMII for Ethernet
#define SYSCFG_PMC     REG(0x40013804)

// ---------- Console UART (USART3), SysTick, chip unique ID ----------
// UART on/off, transmitter enable, and its interrupt switches
#define USART3_CR1     REG(0x40004800)
// Baud rate divider
#define USART3_BRR     REG(0x4000480C)
// Status flags (is there room to send?)
#define USART3_ISR     REG(0x4000481C)
// Byte written here goes out on the wire
#define USART3_TDR     REG(0x40004828)
// SysTick control: on/off, interrupt on/off, clock source
#define SYST_CSR       REG(0xE000E010)
// SysTick reload value
#define SYST_RVR       REG(0xE000E014)
// SysTick current count
#define SYST_CVR       REG(0xE000E018)
// Interrupt enable switches for interrupt numbers 32 to 63.
// Writing a 1 to bit (number - 32) lets that interrupt through
// to the CPU; writing 0s changes nothing.
#define NVIC_ISER1     REG(0xE000E104)
// Interrupt numbers, from the chip's vector table
#define IRQ_USART3     39
#define IRQ_ETH        61
// Debug control: what the debugger may do while the CPU sleeps
#define DBGMCU_CR      REG(0xE0042004)
// Factory-programmed 96-bit serial number, unique per chip
#define UID_WORD(n)    REG(0x1FF0F420 + 4 * (n))

// ---------- Ethernet ----------
#define ETH_MACA0HR    REG(0x40028040)  // our MAC address, high
#define ETH_MACA0LR    REG(0x40028044)  // our MAC address, low
#define ETH_DMATPDR    REG(0x40029004)  // transmit poll demand
#define ETH_DMATDLAR   REG(0x40029010)  // first TX descriptor
#define ETH_MACCR      REG(0x40028000)  // MAC control
#define ETH_MACFFR     REG(0x40028004)  // frame filter
#define ETH_MACMIIAR   REG(0x40028010)  // PHY address
#define ETH_MACMIIDR   REG(0x40028014)  // PHY data
#define ETH_DMABMR     REG(0x40029000)  // DMA bus mode
#define ETH_DMARPDR    REG(0x40029008)  // receive poll demand
#define ETH_DMARDLAR   REG(0x4002900C)  // first RX descriptor
#define ETH_DMASR      REG(0x40029014)  // DMA status
#define ETH_DMAOMR     REG(0x40029018)  // DMA operation mode
#define ETH_DMAIER     REG(0x4002901C)  // DMA interrupt switches
#define ETH_MACIMR     REG(0x4002803C)  // MAC interrupt masks
#define ETH_MMCRIMR    REG(0x4002810C)  // receive counter int. masks
#define ETH_MMCTIMR    REG(0x40028110)  // transmit counter int. masks
// Two counters the Ethernet hardware keeps by itself, read for the
// web page's Stats tab (see stats_tick() further down):
// frames it had to drop because there was nowhere to put them...
#define ETH_DMAMFBOCR  REG(0x40029020)
// ...and frames that arrived damaged (wrong checksum, the "CRC")
#define ETH_MMCRFCECR  REG(0x40028194)

// 32 receive buffers, each big enough for a full Ethernet frame.
// Two full outputs use 12 universes, and a sender puts all 12
// packets on the wire back to back, so the ring must hold a whole
// burst (and the next one) while the CPU is busy with other work.
#define RX_COUNT   32
#define RX_SIZE    1536

// An RX descriptor tells the Ethernet DMA where to put a frame
// One entry in a DMA ring. The hardware reads this layout directly,
// so the field order must not change.
typedef struct {
    volatile uint32_t status;   // bit 31 = DMA owns it
    uint32_t control;           // buffer size + flags
    uint32_t buffer;            // where the bytes go
    uint32_t next;              // next descriptor
} rx_desc_t;            // TX descriptors have the same shape

// ---------- Memory the hardware reads and writes ----------
// "static" = only this file can see it.
// "aligned" = start address suits the DMA hardware.
// Ring of receive descriptors
static rx_desc_t rx_desc[RX_COUNT] __attribute__((aligned(16)));
// The frames themselves land here
static uint8_t   rx_buf[RX_COUNT][RX_SIZE] __attribute__((aligned(4)));
// The single transmit descriptor
static rx_desc_t tx_desc __attribute__((aligned(16)));
// Outgoing frames are built here (not "static": the web, sACN
// and NTP files build their packets in it too)
uint8_t          tx_buf[1514] __attribute__((aligned(4)));

// ---------- Program state ----------
// The ones without "static" are shared with other files (net.h)
static uint32_t link_up;         // 1 while the cable is linked
// Counters for the web page's Stats tab: frames received, sent,
// dropped ... (net.h explains each one)
net_stats_t net_stats;
// For the frames-per-second figure: net_stats.rx_frames as it was
// one second ago
static uint32_t rate_frames;
// Where the hardware's CRC error counter stood when the counters
// were last reset (see net_stats_reset)
static uint32_t crc_base;
uint8_t  my_mac[6];              // our hardware (MAC) address
uint8_t  my_ip[4];               // 0.0.0.0 until we have an address
uint8_t  net_mask[4];            // which addresses are local
uint8_t  net_gateway[4];         // the router, for all the others
uint8_t  net_dns[4];             // the DNS server that looks up names
uint32_t uptime_sec;             // seconds since start
uint16_t phy_status;             // negotiated speed and duplex
// How many times the Ethernet interrupt has run. "volatile"
// because an interrupt changes it behind the main program's back.
volatile uint32_t rx_irq_count;

// A copy of recent console messages, so the web page can show them
#define LOG_SIZE 500
char            event_log[LOG_SIZE + 1];
static uint32_t log_len;
static uint8_t  log_enabled = 1; // off while printing status lines

// Milliseconds since start. "volatile" because an interrupt
// changes it behind the main program's back.
static volatile uint32_t ms_ticks;

/*
 * THE CONSOLE'S WAITING ROOM (a "ring buffer")
 *
 * The serial port sends one character in about 87 microseconds,
 * which is an age for a CPU. So put_char() does not send anything
 * itself. It drops the character into this buffer and returns at
 * once. The USART3 interrupt takes characters out, one each time
 * the serial port is ready for the next.
 *
 *            con_tail                 con_head
 *               v                        v
 *     ... . . . H e l l o , _ w o r l d . . . ...
 *               ^ the interrupt          ^ put_char() stores
 *                 sends this one next      the next one here
 *
 * Both positions move to the right and wrap round to the start
 * when they reach the end. Head == tail means "empty".
 * Each position has exactly one writer (put_char moves the head,
 * the interrupt moves the tail), so the two can never trip over
 * each other.
 */
#define CON_SIZE 2048
static char              con_buf[CON_SIZE];
static volatile uint32_t con_head;
static volatile uint32_t con_tail;

/*
 * Pause by counting in a loop. Rough timing only.
 *
 * Inputs : n - number of loop passes
 */
void delay(uint32_t n)
{
    for (volatile uint32_t i = 0; i < n; i++) {}
}

// ---------- Console ----------

/*
 * Queue one character for the console. Never waits: the USART3
 * interrupt below does the actual sending in the background.
 *
 * Only call this (and the print functions built on it) from the
 * main program, never from inside an interrupt handler.
 *
 * Inputs : c - the character
 */
void put_char(char c)
{
    // Keep a copy for the web page. When the log is full,
    // throw away the older half.
    if (log_enabled && c != '\r') {
        if (log_len >= LOG_SIZE) {
            memmove(event_log, event_log + LOG_SIZE / 2, LOG_SIZE / 2);
            log_len = LOG_SIZE / 2;
        }
        event_log[log_len++] = c;
        event_log[log_len] = 0;
    }
    // Where the head will be after this character
    uint32_t next = (con_head + 1) % CON_SIZE;
    // Buffer full (the head would catch up with the tail)? Then
    // the character is dropped. Losing a little text is better
    // than stopping the pixels to wait for a serial port.
    if (next == con_tail) return;
    // Store the character first, and only then move the head: the
    // interrupt must never see a head that points past real data
    con_buf[con_head] = c;
    con_head = next;
    // TXEIE (bit 7): interrupt whenever the serial port has room
    // for a character. If it is idle that is right now, so the
    // handler runs at once and sends the first one.
    USART3_CR1 |= 1u << 7;
}

/*
 * INTERRUPT: the serial port is ready for another character.
 *
 * Runs once per character while there is text waiting. When the
 * buffer is empty it switches its own interrupt off; put_char()
 * switches it on again with the next character.
 *
 * The startup file's vector table already points at this name.
 */
void USART3_IRQHandler(void)
{
    // TXE flag (bit 7) is 1 when the data register is empty
    if (!(USART3_ISR & (1u << 7))) return;
    if (con_tail != con_head) {
        // Writing the register starts sending the byte (and
        // clears the TXE flag until that byte is on its way)
        USART3_TDR = (uint8_t)con_buf[con_tail];
        con_tail = (con_tail + 1) % CON_SIZE;
    } else {
        // Nothing left to send. The TXE flag stays 1 while the
        // port is idle, so the interrupt must be turned off or it
        // would run again and again forever.
        USART3_CR1 &= ~(1u << 7);
    }
}

/*
 * Send a whole text string to the console.
 *
 * Inputs : s - zero-terminated string
 */
void print(const char *s)
{
    // C strings end with a 0 byte, which stops the loop
    while (*s) put_char(*s++);
}

/*
 * Print an unsigned number in decimal (we have no printf).
 *
 * Inputs : v - the value
 */
void print_num(uint32_t v)
{
    // A 32-bit number has at most 10 digits
    char t[10];
    int n = 0;
    // Collect digits from right to left: 123 gives '3','2','1'
    do { t[n++] = '0' + v % 10; v /= 10; } while (v);
    // Then print them in reverse so they read correctly
    while (n) put_char(t[--n]);
}

/*
 * Print an IP address as 192.168.1.50.
 *
 * Inputs : ip - 4 bytes
 */
void print_ip(const uint8_t *ip)
{
    // An IPv4 address is 4 numbers separated by dots
    for (int i = 0; i < 4; i++) {
        if (i) put_char('.');
        print_num(ip[i]);
    }
}

/*
 * Print a MAC address as 02:00:AB:CD:EF:12.
 *
 * Inputs : m - 6 bytes
 */
static void print_mac(const uint8_t *m)
{
    // Lookup table to turn 0-15 into a hex character
    static const char hex[] = "0123456789ABCDEF";
    for (int i = 0; i < 6; i++) {
        if (i) put_char(':');
        // High 4 bits, then low 4 bits of the byte
        put_char(hex[m[i] >> 4]);
        put_char(hex[m[i] & 15]);
    }
}

// ---------- Run the chip at 96 MHz (Ethernet needs >= 25) ----------

/*
 * Raise the CPU from 16 MHz to 96 MHz using the PLL.
 * Ethernet needs at least 25 MHz.
 */
static void clock_init(void)
{
    FLASH_ACR = 3 | (1u << 8) | (1u << 9);   // 3 wait states
    // M=8, N=96, P=2: 16 MHz / 8 x 96 / 2 = 96 MHz
    RCC_PLLCFGR = 8 | (96u << 6) | (4u << 24) | (2u << 28);
    RCC_CR |= 1u << 24;                      // PLL on
    while (!(RCC_CR & (1u << 25))) {}        // wait for lock
    RCC_CFGR = (4u << 10);                   // APB1 = HCLK / 2
    RCC_CFGR |= 2u;                          // switch to PLL
    // wait until the switch has happened
    // SWS bits read back which clock is really in use
    while ((RCC_CFGR & (3u << 2)) != (2u << 2)) {}
}

/*
 * Connect a GPIO pin to a peripheral ("alternate function").
 *
 * Inputs : port - GPIO base address
 *          pin  - 0 to 15
 *          af   - function number from the datasheet
 */
void pin_af(uint32_t port, int pin, uint32_t af)
{
    // Which 4-bit slot inside the register belongs to this pin
    int shift = (pin % 8) * 4;
    // AFRL (+0x20) covers pins 0-7, AFRH (+0x24) pins 8-15
    uint32_t afr = port + (pin < 8 ? 0x20 : 0x24);
    // Clear the old 4 bits, then write the new function number
    REG(afr)  = (REG(afr) & ~(0xFu << shift)) | (af << shift);
    // Two bits per pin: 11 = very high edge speed
    REG(port + 0x08) |= 3u << (pin * 2);
    // Two bits per pin: 10 = alternate function mode
    REG(port) = (REG(port) & ~(3u << (pin * 2))) | (2u << (pin * 2));
}

/*
 * Start the console: USART3 transmit on PD8, 115200 8N1.
 */
static void uart_init(void)
{
    RCC_APB1ENR |= 1u << 18;                 // USART3 clock
    // Reading back gives the clock a moment to start
    (void)RCC_APB1ENR;
    pin_af(GPIOD, 8, 7);                     // PD8 = USART3_TX
    USART3_BRR = 417;                        // 48 MHz / 115200
    USART3_CR1 = (1u << 3) | 1u;             // transmit on, enable
    // Let the USART3 interrupt through to the CPU. It stays quiet
    // until put_char() sets TXEIE for the first character.
    NVIC_ISER1 = 1u << (IRQ_USART3 - 32);
}

// ---------- Time ----------

/*
 * INTERRUPT: one millisecond has passed.
 *
 * SysTick is a small timer inside the CPU. It counts down from
 * 95999 to 0 (1 ms at 96 MHz) and starts again. Each time it
 * reaches 0 the CPU drops whatever it is doing, runs this
 * function, and carries on where it left off. That costs well
 * under a microsecond, and it means time is counted correctly
 * however busy the main loop is.
 *
 * The startup file's vector table already points at this name.
 */
void SysTick_Handler(void)
{
    ms_ticks++;
}

/*
 * Returns: milliseconds since start. Differences such as
 *          (millis() - start) stay correct when it wraps around.
 */
uint32_t millis(void)
{
    // Reading one 32-bit value is a single step for this CPU,
    // so the interrupt cannot catch us halfway through it
    return ms_ticks;
}

/*
 * Make PF13 an output for the logic analyzer (see board.h).
 */
static void debug_pin_init(void)
{
    RCC_AHB1ENR |= 1u << 5;                  // GPIOF clock
    (void)RCC_AHB1ENR;                       // wait for it
    // MODER bits 27:26 = 01 makes PF13 a plain output
    REG(GPIOF) = (REG(GPIOF) & ~(3u << 26)) | (1u << 26);
    DEBUG_LOW();
}

/*
 * Is the blue USER button (PC13) being held down?
 * Holding it during reset means "factory reset".
 *
 * Returns: 1 if pressed
 */
static int user_button(void)
{
    // PUPDR (+0x0C), two bits per pin: 10 = pull-down. The
    // board has its own pull-down too; this just makes sure an
    // unconnected pin can never read as "pressed".
    REG(GPIOC + 0x0C) = (REG(GPIOC + 0x0C) & ~(3u << 26)) | (2u << 26);
    // Let the pin settle
    delay(10000);
    // IDR (+0x10) holds the pin levels. Pressed = high.
    return (REG(GPIOC + 0x10) >> 13) & 1;
}

// ---------- Ethernet ----------

/*
 * Read one register from the Ethernet PHY chip.
 *
 * Inputs : reg - register number
 * Returns: the register's 16-bit value
 */
static uint16_t phy_read(uint32_t reg)
{
    // PHY address 0, register number, busy bit starts the read
    ETH_MACMIIAR = (reg << 6) | 1u;          // MDC = HCLK/42, busy
    // Hardware clears "busy" when the answer is ready
    while (ETH_MACMIIAR & 1u) {}
    // The 16-bit register value
    return (uint16_t)ETH_MACMIIDR;
}

/*
 * One-time Ethernet setup: RMII pins, clocks, reset, our MAC
 * address and the DMA descriptor rings.
 */
static void eth_init(void)
{
    // RMII pins, all alternate function 11
    pin_af(GPIOA, 1, 11);   // REF_CLK (50 MHz from PHY)
    pin_af(GPIOA, 2, 11);   // MDIO
    pin_af(GPIOA, 7, 11);   // CRS_DV
    pin_af(GPIOC, 1, 11);   // MDC
    pin_af(GPIOC, 4, 11);   // RXD0
    pin_af(GPIOC, 5, 11);   // RXD1
    pin_af(GPIOG, 11, 11);  // TX_EN
    pin_af(GPIOG, 13, 11);  // TXD0
    pin_af(GPIOB, 13, 11);  // TXD1

    // Choose RMII while the MAC is held in reset
    RCC_APB2ENR |= 1u << 14;                 // SYSCFG clock
    (void)RCC_APB2ENR;
    // Hold the MAC in reset...
    RCC_AHB1RSTR |= 1u << 25;
    // ...while choosing RMII (required by the chip)
    SYSCFG_PMC |= 1u << 23;
    // Clocks for MAC, MAC transmit and MAC receive
    RCC_AHB1ENR |= (1u << 25) | (1u << 26) | (1u << 27);
    // Release reset
    RCC_AHB1RSTR &= ~(1u << 25);

    // DMA software reset: only finishes if REF_CLK is present
    ETH_DMABMR |= 1u;
    // Hangs here if the PHY is not supplying its 50 MHz clock
    while (ETH_DMABMR & 1u) {}

    // Our own MAC: "locally administered", made from the chip ID
    // Mix the three ID words so each board gets its own address
    uint32_t id = UID_WORD(0) ^ UID_WORD(1) ^ UID_WORD(2);
    // "2" marks a locally chosen address
    my_mac[0] = 0x02;
    // Second byte of the address
    my_mac[1] = 0x00;
    // Last four bytes come from the chip ID
    memcpy(my_mac + 2, &id, 4);
    // Upper 2 bytes of the MAC address register
    ETH_MACA0HR = my_mac[4] | (my_mac[5] << 8);
    // Lower 4 bytes. The MAC uses this to accept frames sent to us
    ETH_MACA0LR = my_mac[0] | (my_mac[1] << 8) | (my_mac[2] << 16)
                | ((uint32_t)my_mac[3] << 24);
    // Accept all multicast: sACN and mDNS both arrive that way
    ETH_MACFFR = 1u << 4;

    // ----- Interrupts: we want exactly one, "a frame arrived" -----
    // The MAC can also interrupt for things we never use, and a
    // handler that does not deal with them would be called over
    // and over. So first mask those (a 1 bit = "keep quiet"):
    // the time-stamp (bit 9) and wake-up packet (bit 3) events...
    ETH_MACIMR = (1u << 9) | (1u << 3);
    // ...and the statistics counters, which would otherwise
    // interrupt when one of them is half full, weeks from now
    ETH_MMCRIMR = (1u << 17) | (1u << 6) | (1u << 5);
    ETH_MMCTIMR = (1u << 21) | (1u << 15) | (1u << 14);
    // RIE (bit 6) = interrupt when a frame has been received.
    // NISE (bit 16) = the master switch for that group.
    ETH_DMAIER = (1u << 16) | (1u << 6);
    // Let the Ethernet interrupt through to the CPU
    NVIC_ISER1 = 1u << (IRQ_ETH - 32);

    // Set up each receive descriptor and link them in a circle
    for (int i = 0; i < RX_COUNT; i++) {
        rx_desc[i].control = (1u << 14) | RX_SIZE;  // chained
        // Where this descriptor's frame is stored
        rx_desc[i].buffer  = (uint32_t)rx_buf[i];
        // The last one points back to the first
        rx_desc[i].next    = (uint32_t)&rx_desc[(i + 1) % RX_COUNT];
        rx_desc[i].status  = 1u << 31;       // give to DMA
    }
    // Transmit uses one buffer
    tx_desc.buffer = (uint32_t)tx_buf;
    // "next" points to itself: a ring of one
    tx_desc.next   = (uint32_t)&tx_desc;
    // We own it for now
    tx_desc.status = 0;
    // Make sure RAM is written before the hardware looks at it
    __asm volatile ("dsb");
    // Tell the DMA where the receive ring starts
    ETH_DMARDLAR = (uint32_t)rx_desc;
    // ...and where the transmit descriptor is
    ETH_DMATDLAR = (uint32_t)&tx_desc;
}

/*
 * INTERRUPT: the Ethernet DMA has stored a frame in the ring.
 *
 * The frame is NOT handled here. Handling it means building and
 * sending answers in tx_buf, which the main loop may be in the
 * middle of using; doing that from an interrupt would need locks
 * everywhere. Instead this handler's whole job is to WAKE the
 * CPU: the main loop sleeps when it has nothing to do, any
 * interrupt ends the sleep, and the loop then finds the frame by
 * looking at the ring exactly as before.
 *
 * The startup file's vector table already points at this name.
 */
void ETH_IRQHandler(void)
{
    // Say "seen it", or the interrupt would run again at once.
    // Status bits are cleared by writing 1 to them: RS (bit 6) =
    // frame received, NIS (bit 16) = the summary bit above it.
    ETH_DMASR = (1u << 16) | (1u << 6);
    // Counted for the web page. Several frames arriving close
    // together can share one interrupt, so this is usually a
    // little lower than the frame count.
    rx_irq_count++;
}

/*
 * Match the MAC speed to the link and enable transmit and
 * receive. Called each time the cable link comes up.
 */
static void eth_start(void)
{
    // PHY register 31 holds the negotiated speed and duplex
    uint16_t s = phy_read(31);
    // Remember it for the web page
    phy_status = s;
    uint32_t cr = 1u << 25;                  // strip CRC
    if (s & 0x0008) cr |= 1u << 14;          // 100 Mbit
    if (s & 0x0010) cr |= 1u << 11;          // full duplex
    ETH_MACCR = cr | (1u << 3) | (1u << 2);  // TX and RX on
    ETH_DMAOMR = (1u << 25) | (1u << 21)     // store and forward
               | (1u << 13) | (1u << 1);     // start TX and RX DMA
}

/*
 * Transmit the frame currently in tx_buf and wait for it.
 *
 * Inputs : len - bytes, including the 14-byte Ethernet header
 */
void eth_send(uint32_t len)
{
    // Number of bytes to send
    tx_desc.control = len;
    // Finish writing the frame before handing it over
    __asm volatile ("dsb");
    // OWN, last segment, first segment, chained
    tx_desc.status = (1u << 31) | (1u << 29) | (1u << 28) | (1u << 20);
    // Make sure OWN is in RAM before we poke the DMA
    __asm volatile ("dsb");
    ETH_DMASR = 1u << 2;                     // clear "no buffer"
    ETH_DMATPDR = 0;                         // go
    // Give up eventually instead of hanging forever
    uint32_t tries = 1000000;
    // The DMA clears OWN when the frame has gone
    while ((tx_desc.status & (1u << 31)) && --tries) {}
    // Counted for the Stats tab. "tries" only reaches 0 if the
    // hardware never took the frame (no link, for example).
    net_stats.tx_frames++;
    if (!tries) net_stats.tx_failed++;
}

// ---------- Counters for the Stats tab ----------

/*
 * Once a second: work out how many frames arrived in that second,
 * and collect the two counts the Ethernet hardware keeps itself.
 */
static void stats_tick(void)
{
    // Frames per second = how far the counter moved in one second
    net_stats.rx_rate = net_stats.rx_frames - rate_frames;
    rate_frames = net_stats.rx_frames;

    // DROPPED FRAMES. When a frame arrives and the hardware has
    // nowhere to put it, the frame is gone, and the program never
    // sees it. But the hardware counts those, in one register:
    //   bits 15-0  : dropped because all the receive buffers in
    //                our ring were full (the program was too slow
    //                to empty them)
    //   bits 27-17 : dropped still earlier, because the MAC's own
    //                small buffer overflowed
    // Reading the register sets it back to 0, so each reading is
    // "the drops since last time", which we add to our totals.
    uint32_t dropped = ETH_DMAMFBOCR;
    net_stats.rx_missed   += dropped & 0xFFFF;
    net_stats.rx_overflow += (dropped >> 17) & 0x7FF;

    // DAMAGED FRAMES. Every frame ends in a checksum (the CRC).
    // The MAC checks it and throws away frames that fail, again
    // without telling the program, and counts them in a register
    // that just keeps counting up. We show how far it has moved
    // since the counters were last reset.
    net_stats.rx_crc = ETH_MMCRFCECR - crc_base;
}

/*
 * Set the network counters back to 0 (the Stats tab's "reset").
 */
void net_stats_reset(void)
{
    memset(&net_stats, 0, sizeof net_stats);
    rx_irq_count = 0;
    rate_frames = 0;
    // The hardware's CRC counter carries on from where it is, so
    // remember that value: only what comes after it is shown
    crc_base = ETH_MMCRFCECR;
    // Reading this one clears it. What it held is thrown away.
    (void)ETH_DMAMFBOCR;
}

// ==================== NETWORK ====================
// The frame layout these functions work with is drawn in net.h.

/*
 * Read a 16-bit big-endian number from network data.
 *
 * Inputs : p - first of two bytes
 * Returns: the number
 */
uint32_t be16(const uint8_t *p) { return (p[0] << 8) | p[1]; }

/*
 * Read a 32-bit big-endian number from network data.
 */
uint32_t be32(const uint8_t *p)
{
    return (be16(p) << 16) | be16(p + 2);
}

/*
 * Write a 16-bit number in network (big-endian) order.
 *
 * Inputs : p - destination
 *          v - value
 */
void put16(uint8_t *p, uint32_t v)
{
    // High byte first
    p[0] = v >> 8;
    // Then low byte
    p[1] = v;
}

/*
 * Write a 32-bit number in network (big-endian) order.
 */
void put32(uint8_t *p, uint32_t v)
{
    put16(p, v >> 16);
    put16(p + 2, v);
}

/*
 * The standard Internet checksum (IP, ICMP, IGMP).
 *
 * Inputs : p - data
 *          len - bytes
 * Returns: the checksum
 */
uint16_t checksum(const uint8_t *p, uint32_t len)
{
    // Add the data as 16-bit words
    uint32_t sum = 0;
    for (uint32_t i = 0; i + 1 < len; i += 2) sum += be16(p + i);
    // A leftover odd byte counts as the high half
    if (len & 1) sum += p[len - 1] << 8;
    // Fold any carry back into the low 16 bits
    while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
    // The checksum is the inverse of the sum
    return (uint16_t)~sum;
}

/*
 * Fill in the Ethernet header at the start of tx_buf.
 *
 * Inputs : dst  - destination MAC
 *          type - 0x0800 IPv4, 0x0806 ARP
 */
void eth_header(const uint8_t *dst, uint32_t type)
{
    // Bytes 0-5: who it is for
    memcpy(tx_buf, dst, 6);
    // Bytes 6-11: who it is from (us)
    memcpy(tx_buf + 6, my_mac, 6);
    // Bytes 12-13: what is inside
    put16(tx_buf + 12, type);
}

/*
 * Send a UDP packet. The data must already be at tx_buf + 42;
 * this adds the Ethernet, IP and UDP headers in front of it.
 *
 * Inputs : dst_mac  - MAC address to send the frame to
 *          dst_ip   - IP address the packet is for
 *          src_port - our UDP port
 *          dst_port - their UDP port
 *          dlen     - bytes of data
 *          ttl      - how many routers it may pass through
 */
void udp_send(const uint8_t *dst_mac, const uint8_t *dst_ip,
              uint32_t src_port, uint32_t dst_port,
              uint32_t dlen, uint8_t ttl)
{
    eth_header(dst_mac, 0x0800);
    // Pointers to the IP and UDP headers inside the buffer
    uint8_t *ip = tx_buf + 14, *udp = ip + 20;
    // Unused header fields must be zero (the data is not touched)
    memset(ip, 0, 28);
    // IPv4, 20-byte header
    ip[0] = 0x45;
    // IP length = IP header + UDP header + data
    put16(ip + 2, 28 + dlen);
    // Time to live
    ip[8] = ttl;
    // Protocol 17 = UDP
    ip[9] = 17;
    memcpy(ip + 12, my_ip, 4);
    memcpy(ip + 16, dst_ip, 4);
    // IP header checksum
    put16(ip + 10, checksum(ip, 20));
    put16(udp, src_port);
    put16(udp + 2, dst_port);
    // UDP length. The UDP checksum stays 0, which means "unused".
    put16(udp + 4, 8 + dlen);
    eth_send(42 + dlen);
}

// ---------- ARP: "who has this IP?" ----------

/*
 * Ethernet frames are addressed by MAC address, not IP address.
 * ARP is how one is turned into the other: a device broadcasts
 * "who has IP x?" and the owner replies with its MAC address.
 *
 * Nearly everything this board sends is an answer, which simply
 * goes back to the MAC address the question came from. Only the
 * name lookup (DNS) and the time request (NTP) start a
 * conversation themselves, one after the other and never at the
 * same moment, so one remembered answer is all the "ARP table" we
 * need.
 */
// The IP we asked about, and the MAC address that answered
static uint8_t  arp_ip[4], arp_mac[6];
// 1 once arp_mac is filled in, and when (uptime seconds)
static uint8_t  arp_known;
static uint32_t arp_sec;

/*
 * Find the MAC address a packet for dst_ip must be sent to.
 * Addresses on our own network are reached directly; everything
 * else is handed to the router (the "gateway").
 *
 * Inputs : dst_ip - where the packet is going
 * Returns: the MAC address, or 0 if we don't know it yet. In that
 *          case an ARP question has been sent: call again later.
 */
const uint8_t *net_next_hop(const uint8_t *dst_ip)
{
    // Broadcast MAC: every device receives it
    static const uint8_t everyone[6] = {255, 255, 255, 255, 255, 255};
    const uint8_t *hop = dst_ip;

    // The netmask marks which bits must match ours for an address
    // to be local. Any difference there means: use the router.
    for (int i = 0; i < 4; i++)
        if ((dst_ip[i] ^ my_ip[i]) & net_mask[i]) hop = net_gateway;
    // Not local, and no router known: nowhere to send it
    if (!hop[0]) return 0;

    // Already known, and learned within the last minute?
    if (arp_known && !memcmp(arp_ip, hop, 4) && uptime_sec - arp_sec < 60)
        return arp_mac;

    // Ask. handle_arp() stores the answer when it arrives.
    arp_known = 0;
    memcpy(arp_ip, hop, 4);
    eth_header(everyone, 0x0806);
    uint8_t *a = tx_buf + 14;
    put16(a, 1);                         // hardware type: Ethernet
    put16(a + 2, 0x0800);                // protocol type: IPv4
    a[4] = 6;                            // MAC addresses are 6 bytes
    a[5] = 4;                            // IP addresses are 4 bytes
    put16(a + 6, 1);                     // 1 = question
    // Who is asking: our MAC and IP
    memcpy(a + 8, my_mac, 6);
    memcpy(a + 14, my_ip, 4);
    // The MAC we want to know: left as zeros
    memset(a + 18, 0, 6);
    // The IP we are asking about
    memcpy(a + 24, hop, 4);
    // An ARP packet is 42 bytes; the MAC pads it
    eth_send(42);
    return 0;
}

/*
 * Handle an ARP frame: learn from answers, and answer "who has
 * my IP?" so that others can find us.
 *
 * Inputs : f - received frame
 *          len - its length
 */
static void handle_arp(const uint8_t *f, uint32_t len)
{
    if (len < 42) return;
    // Is the sender the device we asked about? Then bytes 22-27
    // are the MAC address we were waiting for.
    if (arp_ip[0] && !memcmp(f + 28, arp_ip, 4)) {
        memcpy(arp_mac, f + 22, 6);
        arp_known = 1;
        arp_sec = uptime_sec;
    }
    // From here on we only deal with questions
    if (be16(f + 20) != 1) return;                       // request
    // Ignore it unless they are asking about our IP
    if (!my_ip[0] || memcmp(f + 38, my_ip, 4)) return;   // for us
    // Answer directly to the asker (type 0x0806 = ARP)
    eth_header(f + 6, 0x0806);
    // Hardware type, protocol type and address sizes are copied
    memcpy(tx_buf + 14, f + 14, 6);
    put16(tx_buf + 20, 2);                               // reply
    // "This IP is at this MAC address": our MAC
    memcpy(tx_buf + 22, my_mac, 6);
    // ...and our IP
    memcpy(tx_buf + 28, my_ip, 4);
    memcpy(tx_buf + 32, f + 22, 10);                     // asker
    // An ARP packet is 42 bytes; the MAC pads it
    eth_send(42);
}

// ---------- ping reply ----------

/*
 * Reply to a ping, handy for testing the connection.
 *
 * Inputs : f - received frame
 *          len - its length
 */
static void handle_ping(const uint8_t *f, uint32_t len)
{
    // Total IP packet length
    uint32_t total = be16(f + 16);
    // Sanity check the header and length
    if (f[14] != 0x45 || total < 28 || 14 + total > len) return;
    // Must fit our buffer and be an echo REQUEST (8)
    if (14 + total > sizeof tx_buf || f[34] != 8) return;
    // Must be addressed to us
    if (!my_ip[0] || memcmp(f + 30, my_ip, 4)) return;
    // Start from a copy of the request
    memcpy(tx_buf, f, 14 + total);
    // Send it back to whoever asked
    eth_header(f + 6, 0x0800);
    // Source IP is now us
    memcpy(tx_buf + 26, my_ip, 4);
    // Destination IP is the original sender
    memcpy(tx_buf + 30, f + 26, 4);
    // Checksum field must be 0 while calculating
    put16(tx_buf + 24, 0);
    // New IP header checksum
    put16(tx_buf + 24, checksum(tx_buf + 14, 20));
    tx_buf[34] = 0;                                      // reply
    // Same again for the ping (ICMP) checksum
    put16(tx_buf + 36, 0);
    put16(tx_buf + 36, checksum(tx_buf + 34, total - 20));
    // Send the reply
    eth_send(14 + total);
}

// ---------- IGMP: tell switches which multicast we want ----------

// The two IGMP messages we send
#define IGMP_JOIN   0x16     // "membership report": I want this group
#define IGMP_LEAVE  0x17     // "leave group": I no longer want it

/*
 * Tell the network we want to receive a multicast group, so that
 * managed switches forward it to our port, or that we have
 * stopped wanting it.
 *
 * Inputs : group - the group's IP address, such as 239.255.0.10
 *          type  - IGMP_JOIN or IGMP_LEAVE
 */
static void send_igmp(const uint8_t *group, uint8_t type)
{
    // A join is sent to the group itself. A leave is sent to
    // 224.0.0.2, the address every multicast router listens on.
    static const uint8_t all_routers[4] = {224, 0, 0, 2};
    const uint8_t *to = (type == IGMP_LEAVE) ? all_routers : group;
    // Every multicast IP has a matching multicast MAC address:
    // 01:00:5E followed by the low 23 bits of the IP address
    const uint8_t mac[6] = {0x01, 0x00, 0x5E, to[1] & 0x7F,
                            to[2], to[3]};
    // Start with a blank minimum-size frame
    memset(tx_buf, 0, 60);
    // Ethernet header, type IPv4
    eth_header(mac, 0x0800);
    // IP header starts after it
    uint8_t *ip = tx_buf + 14;
    ip[0] = 0x46;                    // header with one option
    // Total length: 24 header + 8 IGMP
    put16(ip + 2, 32);
    ip[8] = 1;                       // TTL 1
    ip[9] = 2;                       // protocol IGMP
    // From us
    memcpy(ip + 12, my_ip, 4);
    // To the group (or to the routers, for a leave)
    memcpy(ip + 16, to, 4);
    ip[20] = 0x94; ip[21] = 0x04;    // router alert
    // IP checksum
    put16(ip + 10, checksum(ip, 24));
    ip[24] = type;                   // IGMPv2 report or leave
    // The group we are joining or leaving
    memcpy(ip + 28, group, 4);
    // IGMP checksum
    put16(ip + 26, checksum(ip + 24, 8));
    eth_send(60);
}

/*
 * Join or leave the multicast group of every universe that a set
 * of settings uses. Each universe has its own group, so two full
 * outputs mean 12 short frames.
 *
 * Inputs : c    - the settings whose universes are meant
 *          type - IGMP_JOIN or IGMP_LEAVE
 */
static void sacn_groups(const config_t *c, uint8_t type)
{
    uint8_t group[4];
    for (int n = 0; n < NUM_OUTPUTS; n++) {
        // The first universe of this output, and how many follow
        uint32_t first = c->out[n].universe;
        uint32_t count = config_universes(&c->out[n]);
        for (uint32_t u = first; u < first + count; u++) {
            // 239.255.x.x for this universe (sacn.c knows the details)
            sacn_group(u, group);
            send_igmp(group, type);
        }
    }
}

/*
 * Join the multicast group of one more universe. sacn.c calls this
 * when the lighting data names a "sync universe" (see sacn.c), so
 * that the sync packets sent to that universe reach us too.
 *
 * Inputs : universe - 1 to 63999
 */
void net_join_universe(uint32_t universe)
{
    uint8_t group[4];
    // Nothing can be sent without an address of our own
    if (!my_ip[0]) return;
    sacn_group(universe, group);
    send_igmp(group, IGMP_JOIN);
}

/*
 * Join every group we listen to: sACN for all our universes, any
 * sync universes in use, and mDNS. Repeated every 30 seconds so
 * switches don't forget us.
 */
static void join_groups(void)
{
    sacn_groups(&cfg, IGMP_JOIN);
    // The sync universes are not in the settings: the sender names
    // them in its data, and sacn.c remembers them (0 = none)
    for (int n = 0; n < NUM_OUTPUTS; n++)
        if (sacn_sync_universe[n]) net_join_universe(sacn_sync_universe[n]);
    // mdns_ip is the group all mDNS devices listen on (see dns.c)
    send_igmp(mdns_ip, IGMP_JOIN);
}

// ---------- Getting an address ----------

/*
 * Called once we have an IP address (from DHCP or the settings):
 * tell the user, and announce ourselves to the network.
 */
static void address_ready(void)
{
    print("Web page: http://"); print_ip(my_ip); print("\r\n");
    // Ask switches to send us sACN and mDNS multicast
    join_groups();
    // Check that our name is free, then announce it. This takes
    // about a second; dns.c prints the name once it is ours.
    mdns_start();
    // Now that the network works, fetch the time
    ntp_restart();
}

/*
 * Use the fixed address from the settings instead of DHCP.
 */
static void static_start(void)
{
    memcpy(my_ip, cfg.ip, 4);
    memcpy(net_mask, cfg.mask, 4);
    memcpy(net_gateway, cfg.gateway, 4);
    // With no DHCP server to tell us, the DNS server is a setting too
    memcpy(net_dns, cfg.dns, 4);
    print("Static IP address "); print_ip(my_ip); print("\r\n");
    address_ready();
}

// ---------- DHCP ----------

/*
 * DHCP is a four-step conversation:
 *   us: DISCOVER   server: OFFER   us: REQUEST   server: ACK
 * The address is only lent for a "lease" time, so we renew it
 * halfway through. xid is a tag that matches replies to us.
 */
// Where we are in the DHCP conversation
enum { DHCP_DISCOVERING, DHCP_REQUESTING, DHCP_BOUND, DHCP_RENEWING };
// Current DHCP state
static int      dhcp_state;
// Tag to recognize replies to our requests
static uint32_t dhcp_xid;
// What the server offered, and which server
static uint8_t  offer_ip[4], server_id[4];
// Lease length, and when it was granted (seconds)
static uint32_t lease_sec, bound_sec;

/*
 * Build and broadcast a DHCP DISCOVER or REQUEST, chosen by
 * dhcp_state.
 */
static void dhcp_send(void)
{
    // Broadcast MAC: every device receives it
    const uint8_t everyone[6] = {255, 255, 255, 255, 255, 255};
    // Unused fields must be zero
    memset(tx_buf, 0, sizeof tx_buf);
    eth_header(everyone, 0x0800);

    // Pointers to the IP, UDP and DHCP parts of the buffer
    uint8_t *ip = tx_buf + 14, *udp = ip + 20, *d = udp + 8;
    d[0] = 1; d[1] = 1; d[2] = 6;            // request, Ethernet
    // Transaction ID
    memcpy(d + 4, &dhcp_xid, 4);
    d[10] = 0x80;                            // reply by broadcast
    if (dhcp_state == DHCP_RENEWING) memcpy(d + 12, my_ip, 4);
    // Our MAC, so the server can identify us
    memcpy(d + 28, my_mac, 6);
    // "Magic cookie" that marks the start of DHCP options
    d[236] = 99; d[237] = 130; d[238] = 83; d[239] = 99;

    // Options are appended one after another from here
    uint8_t *o = d + 240;
    *o++ = 53; *o++ = 1;                     // message type
    // 1 = DISCOVER, 3 = REQUEST
    *o++ = (dhcp_state == DHCP_DISCOVERING) ? 1 : 3;
    // A first REQUEST must name the offered address and server
    if (dhcp_state == DHCP_REQUESTING) {
        // Option 50: requested IP address
        *o++ = 50; *o++ = 4; memcpy(o, offer_ip, 4);  o += 4;
        // Option 54: server identifier
        *o++ = 54; *o++ = 4; memcpy(o, server_id, 4); o += 4;
    }
    // Option 12: host name, the name your router will show.
    // host_name is the name in use right now (see dns.c): it may
    // have a number on the end if another board had the name first.
    uint32_t name_len = strlen(host_name);
    *o++ = 12; *o++ = name_len;
    memcpy(o, host_name, name_len);
    o += name_len;
    // Option 55: please send netmask (1), router (3), DNS server
    // (6) and lease time (51)
    *o++ = 55; *o++ = 4; *o++ = 1; *o++ = 3; *o++ = 6; *o++ = 51;
    // End of options
    *o++ = 255;

    uint32_t dlen = 300;                     // BOOTP minimum
    // UDP source port: DHCP client
    put16(udp, 68);
    // UDP destination port: DHCP server
    put16(udp + 2, 67);
    put16(udp + 4, 8 + dlen);                // checksum 0 = unused
    // IPv4, 20-byte header
    ip[0] = 0x45;
    // IP length = IP + UDP + DHCP
    put16(ip + 2, 28 + dlen);
    // Time to live
    ip[8] = 64;
    // Protocol 17 = UDP
    ip[9] = 17;
    // When renewing we already have a source address
    if (dhcp_state == DHCP_RENEWING) memcpy(ip + 12, my_ip, 4);
    // Destination 255.255.255.255
    memset(ip + 16, 255, 4);
    // IP header checksum
    put16(ip + 10, checksum(ip, 20));
    // Add the 14-byte Ethernet header and send
    eth_send(14 + 28 + dlen);
}

/*
 * Drop any current address and start DHCP from the beginning.
 */
static void dhcp_start(void)
{
    // Forget the old address (the pixels return to yellow)
    memset(my_ip, 0, 4);
    dhcp_state = DHCP_DISCOVERING;
    // A reasonably unique transaction ID
    dhcp_xid = UID_WORD(0) ^ (net_stats.rx_frames << 8) ^ 0x5AC17E00;
    print("DHCP: asking for an address...\r\n");
    dhcp_send();
}

/*
 * Process a DHCP server's reply: OFFER, ACK or NAK.
 *
 * Inputs : d - start of the DHCP data
 *          len - its length
 *          now_sec - current time in seconds
 */
static void handle_dhcp(const uint8_t *d, uint32_t len, uint32_t now_sec)
{
    if (len < 244 || d[0] != 2) return;                  // a reply
    if (memcmp(d + 4, &dhcp_xid, 4)) return;             // ours
    // Addressed to our MAC
    if (memcmp(d + 28, my_mac, 6)) return;

    // Defaults, and i = where options begin
    uint32_t type = 0, lease = 3600, i = 240;
    uint8_t sid[4] = {0};
    // Used if the server does not say: a common home network
    uint8_t mask[4] = {255, 255, 255, 0}, router[4] = {0};
    // No DNS server unless the DHCP server names one
    uint8_t dns[4] = {0};
    while (i < len && d[i] != 255) {         // walk the options
        // Code 0 is padding with no length
        if (d[i] == 0) { i++; continue; }
        // Stop if an option would run past the packet
        if (i + 2 > len || i + 2 + d[i + 1] > len) break;
        // v points at this option's value
        const uint8_t *v = d + i + 2;
        // 53: message type
        if (d[i] == 53 && d[i + 1] == 1) type = v[0];
        // 54: server identifier
        if (d[i] == 54 && d[i + 1] == 4) memcpy(sid, v, 4);
        // 51: lease time in seconds
        if (d[i] == 51 && d[i + 1] == 4)
            lease = (be16(v) << 16) | be16(v + 2);
        // 1: netmask
        if (d[i] == 1 && d[i + 1] == 4) memcpy(mask, v, 4);
        // 3: routers (there may be several; we take the first)
        if (d[i] == 3 && d[i + 1] >= 4) memcpy(router, v, 4);
        // 6: DNS servers (again we take the first)
        if (d[i] == 6 && d[i + 1] >= 4) memcpy(dns, v, 4);
        // Jump over code, length and value
        i += 2 + d[i + 1];
    }

    if (type == 2 && dhcp_state == DHCP_DISCOVERING) {   // OFFER
        // "Your IP" field of the reply
        memcpy(offer_ip, d + 16, 4);
        // Remember which server made the offer
        memcpy(server_id, sid, 4);
        print("DHCP: offered "); print_ip(offer_ip); print("\r\n");
        dhcp_state = DHCP_REQUESTING;
        // Ask to have that address
        dhcp_send();
    } else if (type == 5 && (dhcp_state == DHCP_REQUESTING ||
                             dhcp_state == DHCP_RENEWING)) {  // ACK
        // The address is now ours
        memcpy(my_ip, d + 16, 4);
        // Needed to reach devices beyond our own network (NTP)
        memcpy(net_mask, mask, 4);
        memcpy(net_gateway, router, 4);
        // Needed to look up names (the time servers)
        memcpy(net_dns, dns, 4);
        lease_sec = lease;
        // Note when, so we know when to renew
        bound_sec = now_sec;
        dhcp_state = DHCP_BOUND;
        print("DHCP: my IP address is "); print_ip(my_ip);
        print("\r\n");
        // Join the multicast groups and announce our name
        address_ready();
    } else if (type == 6) {                              // NAK
        print("DHCP: refused, starting over\r\n");
        dhcp_start();
    }
}

// ---------- New settings ----------

/*
 * The network's share of applying new settings without a restart
 * (see config_apply() in config.c). cfg already holds the new
 * settings; "old" is what was in use until a moment ago.
 *
 *   universes changed -> leave the old multicast groups, join
 *                        the new ones
 *   address changed   -> start again with DHCP, or take the new
 *                        static address at once
 *
 * Inputs : old - the settings before the change
 */
void net_apply(const config_t *old)
{
    // ----- which universes we listen to -----
    // A different pixel count can change it too: a longer strip
    // may need more universes.
    int groups_changed = 0;
    for (int n = 0; n < NUM_OUTPUTS; n++)
        if (old->out[n].universe != cfg.out[n].universe ||
            config_universes(&old->out[n]) != config_universes(&cfg.out[n]))
            groups_changed = 1;
    // Only possible while we have an address to send from. (If
    // not, address_ready() joins the right groups later anyway.)
    if (groups_changed && my_ip[0]) {
        // Leaving first matters: a universe that is in both the
        // old and the new list is then joined again straight after
        sacn_groups(old, IGMP_LEAVE);
        join_groups();
    }

    // ----- how we get our address -----
    // With the cable out there is nothing to do: the main loop
    // reads the settings when the link comes up.
    if (link_up && config_net_changed(old, &cfg)) {
        print("Network settings changed\r\n");
        // The MAC address we learned may belong to another network
        arp_known = 0;
        if (cfg.use_dhcp) dhcp_start();
        else              static_start();
    }
}

// ---------- Sorting received frames ----------

/*
 * Look at a received frame and pass it to the right handler.
 *
 * Inputs : f - the frame
 *          len - its length
 *          now_sec - current time in seconds
 * Returns: what kind of frame it was (KIND_... from net.h), so
 *          that the main loop can count it for the Stats tab
 */
static int handle_frame(const uint8_t *f, uint32_t len, uint32_t now_sec)
{
    // Too small to be anything we care about
    if (len < 42) return KIND_OTHER;
    // ARP
    if (be16(f + 12) == 0x0806) { handle_arp(f, len); return KIND_ARP; }
    // Everything else must be IPv4
    if (be16(f + 12) != 0x0800) return KIND_OTHER;
    // Ping
    if (f[23] == 1) { handle_ping(f, len); return KIND_PING; }
    // TCP: the web pages
    if (f[23] == 6) { web_handle_tcp(f, len); return KIND_WEB; }
    // All that is left is UDP
    if (f[23] != 17) return KIND_OTHER;

    // The IP header length varies; find where UDP starts
    uint32_t udp = 14 + (f[14] & 0x0F) * 4;
    if (udp + 8 > len) return KIND_OTHER;
    // The UDP header says how long header + data are
    uint32_t ulen = be16(f + udp + 4);
    if (ulen < 8 || udp + ulen > len) return KIND_OTHER;
    // d = the data inside the UDP packet, dlen = its length
    const uint8_t *d = f + udp + 8;
    uint32_t dlen = ulen - 8;

    // The destination port says which protocol it is
    switch (be16(f + udp + 2)) {
    case 68:                             // DHCP reply
        // Ignored when the user chose a static address
        if (cfg.use_dhcp) handle_dhcp(d, dlen, now_sec);
        return KIND_DHCP;
    case 5353:                           // mDNS: our own name
        // Bytes 26-29 of the frame are the sender's IP address
        mdns_handle(f + 26, d, dlen);
        return KIND_MDNS;
    case DNS_LOCAL_PORT:                 // answer to our DNS question
        dns_handle(f + 26, be16(f + udp), d, dlen);
        return KIND_DNS;
    case 123:                            // NTP answer
        ntp_handle(f + 26, be16(f + udp), d, dlen);
        return KIND_NTP;
    case 5568:                           // sACN lighting data or sync
        sacn_handle(f, len);
        return KIND_SACN;
    }
    // A UDP port nobody here listens on
    return KIND_OTHER;
}

// ==================== MAIN ====================

/*
 * Program entry: set everything up, then loop forever.
 */
int main(void)
{
    // 96 MHz
    clock_init();
    RCC_AHB1ENR |= (1u << 0) | (1u << 1) | (1u << 2)   // GPIO A B C
                 | (1u << 3) | (1u << 6);              // GPIO D G
    (void)RCC_AHB1ENR;
    SYST_RVR = 96000 - 1;                    // 1 ms tick
    // Restart the count
    SYST_CVR = 0;
    // Bit 2 = use the CPU clock, bit 1 = call SysTick_Handler
    // at every tick, bit 0 = start
    SYST_CSR = (1u << 2) | (1u << 1) | 1u;
    // Console first, so we can print messages
    uart_init();
    debug_pin_init();                        // PF13 for the analyzer
    // The main loop sleeps when idle (see the end of the loop).
    // Normally a sleeping CPU also cuts the debugger off. Bit 0
    // (DBG_SLEEP) keeps the debugger connected during sleep, at
    // the cost of a little of the power that sleeping saves.
    DBGMCU_CR |= 1u;

    // Banner on the console, with the version from version.h
    print("\r\n=== " HOST_NAME " " VERSION ", sACN pixel node ===\r\n");

    // Blue button held during reset: forget the stored settings
    if (user_button()) {
        print("USER button held: factory reset\r\n");
        config_erase();
    }
    // Settings from flash (or defaults). Everything after this
    // point may depend on them.
    config_load();
    // One line per output: pixel count, universes and pin
    for (int n = 0; n < NUM_OUTPUTS; n++) {
        const output_cfg_t *o = &cfg.out[n];
        print("Output "); print_num(n + 1);
        print(": "); print_num(o->num_pixels);
        print(" pixels, universes "); print_num(o->universe);
        print(" to "); print_num(o->universe + config_universes(o) - 1);
        print(", pin "); print(pixel_pin_name(o->pin)); print("\r\n");
    }

    // Timer and DMA for the strips, on the configured pins
    pixel_init();
    pixel_status(32, 24, 0);                 // yellow: starting up
    // Start the clock crystal (it needs a moment to get going)
    ntp_init();

    // Set up the Ethernet hardware
    eth_init();
    print("MAC "); print_mac(my_mac);
    print("\r\nWaiting for Ethernet link...\r\n");

    // i = next receive descriptor to check
    int i = 0;
    // Seconds counter and time of the last tick
    uint32_t sec = 0, last_ms = 0;
    // When the pass of the loop before this one began
    uint32_t pass_ms = millis();
    // Main loop: runs forever
    for (;;) {
        // ----- once a second: link, address timers, status -----
        // "sec" counts seconds since start. Link state is compared
        // with last time to spot a cable being plugged or pulled.
        uint32_t ms = millis();
        // For the Stats tab: the longest any pass has taken. The
        // loop sleeps at most until the next 1 ms tick, so this
        // stays at 0 or 1 unless some job held the loop up.
        if (ms - pass_ms > net_stats.loop_max_ms)
            net_stats.loop_max_ms = ms - pass_ms;
        pass_ms = ms;
        // True once every 1000 ms
        if (ms - last_ms >= 1000) {
            last_ms = ms;
            sec++;
            uptime_sec = sec;
            (void)phy_read(1);               // link bit is latched
            // Bit 2 = link up, bit 5 = auto-negotiation done
            uint32_t up = (phy_read(1) & 0x24) == 0x24;

            // Cable just connected
            if (up && !link_up) {
                print("Link up\r\n");
                eth_start();
                // Forget any MAC address learned on the old link
                arp_known = 0;
                // Get an address, whichever way the user chose
                if (cfg.use_dhcp) dhcp_start();
                else              static_start();
            // Cable just removed
            } else if (!up && link_up) {
                print("Link down\r\n");
                memset(my_ip, 0, 4);
            }
            // Remember for next time
            link_up = up;

            if (link_up) {
                // Retry unanswered DHCP every 4 s, and renew at
                // half the lease. (Skipped for a static address.)
                if (cfg.use_dhcp) {
                    // Not bound yet: try again every 4 seconds
                    if (dhcp_state != DHCP_BOUND && sec % 4 == 0)
                        dhcp_send();             // retry
                    // Past half of the lease: ask to extend it
                    if (dhcp_state == DHCP_BOUND &&
                        sec - bound_sec > lease_sec / 2) {
                        dhcp_state = DHCP_RENEWING;
                        dhcp_send();
                    }
                    // The lease expired without a renewal
                    if (dhcp_state == DHCP_RENEWING &&
                        sec - bound_sec >= lease_sec)
                        dhcp_start();            // lease ran out
                }
                // Refresh the multicast memberships every 30 s
                if (my_ip[0] && sec % 30 == 0) join_groups();
            }
            // A name lookup still waiting for its answer: ask again
            dns_tick();
            // Start the clock crystal, and ask for the time when
            // it is due (does nothing while we have no address)
            ntp_tick(sec);
            // Frames per second, and the hardware's own counters
            stats_tick();

            // Status line every 2 seconds.
            if (my_ip[0] && sec % 2 == 0) {
                log_enabled = 0;             // keep these off the web log
                print("IP "); print_ip(my_ip);
                print("  frames="); print_num(net_stats.rx_frames);
                // Per output: packets used, strip refreshes per second
                for (int n = 0; n < NUM_OUTPUTS; n++) {
                    print("  out"); print_num(n + 1);
                    print(": sACN="); print_num(sacn_count[n]);
                    print(" fps="); print_num(pixel_fps[n]);
                }
                print("  out1 ch1-9:");
                // The first 9 levels of output 1 (its first 3 pixels)
                for (int n = 0; n < 9; n++) {
                    put_char(' ');
                    print_num(pixel_levels[0][n]);
                }
                print("\r\n");
                log_enabled = 1;
            }
        }

        // ----- background jobs: each checks the time and returns -----
        // Advance the yellow / green / black sequence if due
        pixel_startup_task(my_ip, ms);
        // sACN data-loss and sync timeouts of each output
        sacn_task(ms);
        // Checking that our network name is free (see dns.c)
        mdns_task(ms);
        // Notice finished pixel transfers, start the next ones
        pixel_task();

        // ----- received frames -----
        // Look at the next descriptor in the ring. While the DMA
        // still owns it (bit 31), nothing has arrived.
        rx_desc_t *d = &rx_desc[i];
        // One frame per pass, so the jobs above are never kept
        // waiting behind a long queue of frames
        if (link_up && !(d->status & (1u << 31))) {
            // Read the result: status flags and frame length.
            uint32_t st  = d->status;
            // Frame length is in bits 16-29
            uint32_t len = (st >> 16) & 0x3FFF;
            // Count every frame
            net_stats.rx_frames++;

            // Whole frame in one buffer (bits 9, 8), no error (15)
            if ((st & 0x8300) == 0x0300)
                // Hand the good frame to the dispatcher, and count
                // it under the kind the dispatcher says it was
                net_stats.kind[handle_frame(rx_buf[i], len, sec)]++;
            else
                // Damaged, or too long for one buffer: not looked at
                net_stats.rx_bad++;

            d->status = 1u << 31;                // give buffer back
            // Make sure the DMA sees the change
            __asm volatile ("dsb");
            if (ETH_DMASR & (1u << 7)) {         // DMA ran dry
                // Clear the "receive buffer unavailable" flag
                ETH_DMASR = 1u << 7;
                ETH_DMARPDR = 0;                 // restart it
            }
            // Advance around the ring
            i = (i + 1) % RX_COUNT;
        }

        // ----- nothing left to do? sleep until an interrupt -----
        // "wfi" (wait for interrupt) stops the CPU clock until any
        // interrupt arrives: a received frame, the 1 ms tick, or a
        // console character going out. So the loop still comes
        // round at least 1000 times a second for its timed jobs,
        // and at once when a frame arrives.
        //
        // The order matters. If we checked the ring and THEN went
        // to sleep, a frame arriving between the two steps would
        // be missed until the next tick. So interrupts are held
        // back first ("cpsid i"). An interrupt that arrives while
        // they are held back is remembered, and wfi does not sleep
        // (or wakes at once) when one is waiting. "cpsie i" then
        // lets its handler run.
        __asm volatile ("cpsid i");
        // Sleep unless another frame is already waiting
        if (!link_up || (rx_desc[i].status & (1u << 31)))
            __asm volatile ("wfi");
        __asm volatile ("cpsie i");
    }
}
