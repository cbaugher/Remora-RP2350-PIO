#pragma once
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "spi_slave.pio.h"
#include "remora-core/comms/commsInterface.h"
#include "hardware.h"
#include "remora-core/modules/moduleInterrupt.h"
#include "remora-core/data.h"

// SPI slave communications — PIO-based replacement for the defective RP2350 A2 PL022.
//
// The PL022 hardware SPI slave on RP2350 A2 silicon captures exactly 1 byte per
// CS assertion regardless of configuration.  This class replaces it with a PIO
// state machine (spi_slave.pio, SPI Mode-0, MSB-first) that directly samples
// GPIO pins, immune to PL022 bugs.
//
// SCK limit: about 10-15 MHz at the 150 MHz system clock (MISO is updated a
// few PIO cycles after each SCK falling edge).  Run the Pi at ~12 MHz.
//
// PIO assignment: PIO0 (leaves PIO1/PIO2 free for up to 8 QEI decoders).
// The SCK and CS pins are patched into the PIO program's 'wait gpio'
// instructions at load time, so any pins can be used (board profile).
//
// Framing is driven by the CS line, not by byte counts:
//   CS RISE (end of a transaction) → handleNssInterrupt() on Core 1:
//     - parks the SM at wait_cs (cancels the BCM2835 "phantom byte")
//     - if exactly Config::dataBuffSize bytes arrived, hands that RX buffer
//       to tasks() and points RX DMA at the other buffer
//     - otherwise discards the partial packet (counted in rxFraming) — a
//       glitch can no longer shift every later packet out of alignment
//     - clears the PIO FIFOs and re-arms TX DMA with the newest TX packet
//   tasks() (Core 1 main loop):
//     - validates the received packet (header + CRC32) and copies a WRITE
//       into rxData (CommsInterface::acceptRxPacket)
//     - keeps a fresh TX packet (txData + seq + CRC32) ready for the next
//       transaction (triple-buffered so the in-flight one is never touched)

class RP2350_SPIComms : public CommsInterface {
private:
    PIO  pio;
    uint pio_sm;
    uint pio_prog_offset;
    pio_program_t patchedProgram;
    uint16_t patchedInstructions[32];

    int gpioMosi;
    int gpioMiso;
    int gpioClk;
    int gpioCs;

    int dmaRxChan;
    int dmaTxChan;

    // RX double buffer
    volatile uint8_t rxActive;          // buffer DMA is writing into
    volatile int8_t  rxPending;         // complete buffer waiting for tasks(), -1 = none

    // TX triple buffer
    volatile uint8_t txInFlight;        // buffer armed in TX DMA
    volatile int8_t  txReady;           // newest complete buffer, -1 = none

    ModuleInterrupt<RP2350_SPIComms>* nssInterrupt;

    void handleNssInterrupt();
    void initDMA();
    void armRx();
    void armTx(uint8_t idx);
    void buildNextTx();

public:
    static RP2350_SPIComms* instance;

    // Diagnostics
    volatile uint32_t rxFraming = 0;    // transactions with the wrong byte count
    volatile uint32_t rxOverrun = 0;    // packet overwritten before tasks() handled it

    RP2350_SPIComms(volatile rxData_t* ptrRxData, volatile txData_t* ptrTxData,
                    int mosiGpio, int misoGpio, int clkGpio, int csGpio);

    void init()   override;
    void start()  override;
    void tasks()  override;
};
