#ifndef HARDWARECONFIG_H_
#define HARDWARECONFIG_H_

#include <cstdint>

// STM32 CMSIS compatibility — moduleInterrupt.h uses IRQn_Type for IRQ numbers.
// On RP2350 IRQ numbers are plain unsigned integers; map the type accordingly.
typedef uint32_t IRQn_Type;

// remora-core's Interrupt class dispatches through a static table indexed by
// "slot".  Slots 0..51 are RP2350 peripheral IRQ numbers (DMA_IRQ_0 = 10,
// DMA_IRQ_1 = 11, ...).  GPIO interrupts get their own slots after those:
// GPIO_IRQ_SLOT(n) = 52 + n for GPIO0..47.
//
// (Previously GPIO numbers were used directly as slots, so a QEI index on
// GP10 or GP11 overwrote the DMA_IRQ_0 / DMA_IRQ_1 handlers.)
#define RP2350_NUM_PERIPH_IRQS 52
#define RP2350_NUM_GPIOS       48
#define GPIO_IRQ_SLOT(gpio)    (RP2350_NUM_PERIPH_IRQS + (gpio))
#define PERIPH_COUNT_IRQn      (RP2350_NUM_PERIPH_IRQS + RP2350_NUM_GPIOS)

// ARM CMSIS intrinsic — single NOP instruction.
// SoftwareSerial uses __NOP() for bit-timing; pico-sdk doesn't define it.
#ifndef __NOP
#  define __NOP() __asm__ volatile ("nop")
#endif

// STM32 GPIO pull-mode constants used by remora-core QEI module.
// Values match the PULLUP/PULLDOWN/NONE defines in pin.h.
#ifndef GPIO_NOPULL
#  define GPIO_NOPULL   0
#  define GPIO_PULLUP   1
#  define GPIO_PULLDOWN 2
#endif

#endif // HARDWARECONFIG_H_
