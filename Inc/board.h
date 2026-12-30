// board.h - things every source file needs: register access, the
// few registers that more than one file touches, and the small
// services that main.c provides (time, console, pin setup).
#ifndef BOARD_H
#define BOARD_H

// Standard integer types with exact sizes (uint8_t = 1 byte, etc.)
#include <stdint.h>
// memcpy (copy bytes), memset (fill bytes), memcmp (compare bytes)
#include <string.h>

// REG(address) lets us read or write a hardware register.
// "volatile" tells the compiler the value can change by itself,
// so every read and write must really happen.
#define REG(a)         (*(volatile uint32_t *)(a))

// ---------- Clock switches used by several files ----------
// Clock switches: GPIO ports, DMA1, Ethernet
#define RCC_AHB1ENR    REG(0x40023830)
// Clock switches: TIM3, USART3, power control
#define RCC_APB1ENR    REG(0x40023840)

// ---------- GPIO port base addresses ----------
#define GPIOA          0x40020000u
#define GPIOB          0x40020400u
#define GPIOC          0x40020800u
#define GPIOD          0x40020C00u
#define GPIOF          0x40021400u
#define GPIOG          0x40021800u

// ---------- DEBUG PIN ----------
// PF13 (labelled D7 on the board) is high while one sACN packet
// is being handled. Watch it with the logic analyzer:
//   rising edge to rising edge = how often packets are handled
//   pulse width                = CPU time spent on one packet
// BSRR (+0x18): writing bit n sets the pin, bit n+16 clears it.
#define DEBUG_HIGH()   (REG(GPIOF + 0x18) = 1u << 13)
#define DEBUG_LOW()    (REG(GPIOF + 0x18) = 1u << (13 + 16))

// ---------- Services provided by main.c ----------

// Pause by counting in a loop. Rough timing only.
void delay(uint32_t n);

// Milliseconds since start, counted by the SysTick interrupt.
uint32_t millis(void);

// Connect a GPIO pin to a peripheral ("alternate function").
void pin_af(uint32_t port, int pin, uint32_t af);

// Console output on the ST-LINK COM port (115200 8N1). Everything
// printed is also copied into event_log for the web page.
// These never wait: the text is queued and an interrupt sends it
// in the background. Do not call them from an interrupt handler.
void put_char(char c);
void print(const char *s);
void print_num(uint32_t v);
void print_ip(const uint8_t *ip);

// Recent console messages (zero-terminated text)
extern char     event_log[];
// Whole seconds since start
extern uint32_t uptime_sec;

#endif
