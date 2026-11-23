#include "RP2350_SPIComms.h"
#include "irqHandlers.h"
#include "hardware/sync.h"
#include "hardware/irq.h"
#include "remora-core/configuration.h"
#include <cstring>
#include <cstdio>

RP2350_SPIComms* RP2350_SPIComms::instance = nullptr;

static DMA_RxBuffer_t s_rxDMABuffer;
static uint8_t __attribute__((aligned(4))) s_txBuffer[3][Config::dataBuffSize];

// RP2350 DMA TRANS_COUNT: bits 31:28 are the MODE field, 27:0 the count.
static constexpr uint32_t DMA_COUNT_MASK = 0x0FFFFFFFu;

RP2350_SPIComms::RP2350_SPIComms(volatile rxData_t* _ptrRxData,
                                   volatile txData_t* _ptrTxData,
                                   int mosiGpio, int misoGpio,
                                   int clkGpio,  int csGpio)
    : pio(pio0), pio_sm(0), pio_prog_offset(0),
      gpioMosi(mosiGpio), gpioMiso(misoGpio),
      gpioClk(clkGpio), gpioCs(csGpio),
      dmaRxChan(-1), dmaTxChan(-1),
      rxActive(0), rxPending(-1),
      txInFlight(0), txReady(-1),
      nssInterrupt(nullptr)
{
    // These are the CommsInterface members used by acceptRxPacket() and
    // buildTxPacket().  (The previous version declared its own private copies
    // with the same names, which left the base-class pointers unset.)
    ptrRxData = _ptrRxData;
    ptrTxData = _ptrTxData;
    instance = this;
}

void RP2350_SPIComms::armRx() {
    dma_channel_set_write_addr(dmaRxChan,
        (void*)s_rxDMABuffer.buffer[rxActive].rxBuffer, false);
    dma_channel_set_trans_count(dmaRxChan, Config::dataBuffSize, true);
}

void RP2350_SPIComms::armTx(uint8_t idx) {
    dma_channel_set_read_addr(dmaTxChan, s_txBuffer[idx], false);
    dma_channel_set_trans_count(dmaTxChan, Config::dataBuffSize, true);
}

void RP2350_SPIComms::initDMA() {
    dmaRxChan = dma_claim_unused_channel(true);
    dmaTxChan = dma_claim_unused_channel(true);

    uint rxDreq = pio_get_dreq(pio, pio_sm, false);
    uint txDreq = pio_get_dreq(pio, pio_sm, true);

    // RX FIFO: byte 0 (LSB) of the 32-bit word holds ISR[7:0] = received byte.
    volatile uint8_t* rxFifoAddr = (volatile uint8_t*)&pio->rxf[pio_sm];
    // TX FIFO: byte 3 (MSB) so that SHIFT_LEFT outputs bit31 first = MSB of byte.
    volatile uint8_t* txFifoAddr = ((volatile uint8_t*)&pio->txf[pio_sm]) + 3;

    dma_channel_config cfgRx = dma_channel_get_default_config(dmaRxChan);
    channel_config_set_transfer_data_size(&cfgRx, DMA_SIZE_8);
    channel_config_set_dreq(&cfgRx, rxDreq);
    channel_config_set_read_increment(&cfgRx, false);
    channel_config_set_write_increment(&cfgRx, true);
    dma_channel_configure(dmaRxChan, &cfgRx,
        (void*)s_rxDMABuffer.buffer[0].rxBuffer, (void*)rxFifoAddr,
        Config::dataBuffSize, false);

    dma_channel_config cfgTx = dma_channel_get_default_config(dmaTxChan);
    channel_config_set_transfer_data_size(&cfgTx, DMA_SIZE_8);
    channel_config_set_dreq(&cfgTx, txDreq);
    channel_config_set_read_increment(&cfgTx, true);
    channel_config_set_write_increment(&cfgTx, false);
    dma_channel_configure(dmaTxChan, &cfgTx,
        (void*)txFifoAddr, s_txBuffer[0],
        Config::dataBuffSize, false);
}

void RP2350_SPIComms::init() {
    // The PIO program waits on SCK and CS with 'wait gpio' instructions, which
    // encode an absolute GPIO number.  Patch them for this board's pins.
    if (gpioClk > 31 || gpioCs > 31 || gpioMosi > 31 || gpioMiso > 31) {
        printf("RP2350_SPIComms: SPI pins must be GPIO0-31 (got MOSI=%d MISO=%d CLK=%d CS=%d)\n",
               gpioMosi, gpioMiso, gpioClk, gpioCs);
        return;
    }

    const uint len = spi_slave_mode0_program.length;
    for (uint i = 0; i < len; i++) {
        uint16_t instr = spi_slave_mode0_program.instructions[i];
        bool isWaitGpio = (instr & 0xE060u) == 0x2000u;   // WAIT, source = GPIO
        if (isWaitGpio) {
            uint idx = instr & 0x1Fu;
            if (idx == spi_slave_mode0_SCK_GPIO) {
                instr = (uint16_t)((instr & ~0x1Fu) | (uint)gpioClk);
            } else if (idx == spi_slave_mode0_CSN_GPIO) {
                instr = (uint16_t)((instr & ~0x1Fu) | (uint)gpioCs);
            }
        }
        patchedInstructions[i] = instr;
    }
    patchedProgram = spi_slave_mode0_program;
    patchedProgram.instructions = patchedInstructions;

    pio            = pio0;
    pio_prog_offset = pio_add_program(pio, &patchedProgram);
    pio_sm         = pio_claim_unused_sm(pio, true);

    pio_sm_config c = spi_slave_mode0_program_get_default_config(pio_prog_offset);

    sm_config_set_out_pins(&c, gpioMiso, 1);   // OUT pin 0 = MISO (driven by PIO)
    sm_config_set_in_pins(&c, gpioMosi);        // IN  pin 0 = MOSI (sampled by PIO)

    // Out shift: LEFT (MSB first), no autopull — explicit pull noblock in program.
    // In  shift: LEFT (MSB first), no autopush — explicit push noblock in program
    // (autopush would double-push, see spi_slave.pio).
    sm_config_set_out_shift(&c, false, false, 32);
    sm_config_set_in_shift(&c, false, false, 32);

    // Run at system clock (150 MHz).  MISO changes ~3-4 PIO cycles after SCK
    // falls (input synchroniser + instruction), which limits SCK to roughly
    // 10-15 MHz; the LinuxCNC component defaults to ~12 MHz.
    sm_config_set_clkdiv(&c, 1.0f);

    // ---- GPIO setup ----
    pio_gpio_init(pio, gpioMiso);
    pio_sm_set_consecutive_pindirs(pio, pio_sm, gpioMiso, 1, true);

    // MOSI, SCK, CSn: SIO inputs readable by PIO (wait gpio / in pins read the
    // raw GPIO input bus regardless of function).
    gpio_init(gpioMosi);
    gpio_set_dir(gpioMosi, GPIO_IN);
    gpio_pull_up(gpioMosi);   // float → 0xFF when disconnected

    gpio_init(gpioClk);
    gpio_set_dir(gpioClk, GPIO_IN);
    // No internal pull on SCK: the RasPiCNC boards have an external pull-up
    // (RP23-SV-P R35, 47k), which an internal pull-down would fight
    // (mid-rail when undriven).  CS is high whenever SCK is undriven, and the
    // PIO waits on CS, so SCK's idle level does not matter.
    gpio_disable_pulls(gpioClk);

    gpio_init(gpioCs);
    gpio_set_dir(gpioCs, GPIO_IN);
    gpio_pull_up(gpioCs);     // deasserted (high) when master absent

    // Timing margin at ~12 MHz:
    //  - bypass the 2-cycle input synchroniser on SCK and MOSI (saves ~13 ns
    //    of MISO delay).  CS keeps it: CS edges are asynchronous to SCK and
    //    gate the whole transaction.
    //  - MISO: slow slew, 4 mA, to reduce ringing on the line to the Pi.
    pio->input_sync_bypass |= (1u << gpioClk) | (1u << gpioMosi);
    gpio_set_slew_rate(gpioMiso, GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(gpioMiso, GPIO_DRIVE_STRENGTH_4MA);

    pio_sm_init(pio, pio_sm,
                pio_prog_offset + spi_slave_mode0_offset_wait_cs,
                &c);
    // SM enabled in start() after DMA is armed

    printf("RP2350_SPIComms: PIO%u SM%u offset=%u MISO=GP%d MOSI=GP%d CLK=GP%d CS=GP%d, %lu-byte packets\n",
           pio_get_index(pio), pio_sm, pio_prog_offset,
           gpioMiso, gpioMosi, gpioClk, gpioCs, (unsigned long)Config::dataBuffSize);

    initDMA();

    // CS edge interrupt (Core 1 — init() runs there)
    nssInterrupt = new ModuleInterrupt<RP2350_SPIComms>(
        GPIO_IRQ_SLOT(gpioCs),
        this,
        &RP2350_SPIComms::handleNssInterrupt
    );
    gpio_set_irq_enabled(gpioCs, GPIO_IRQ_EDGE_RISE, true);
}

void RP2350_SPIComms::start() {
    memset((void*)s_rxDMABuffer.buffer[0].rxBuffer, 0, Config::dataBuffSize);
    memset((void*)s_rxDMABuffer.buffer[1].rxBuffer, 0, Config::dataBuffSize);

    // First TX packet so the first transaction has a valid response.
    buildTxPacket(s_txBuffer[0], Config::pruData);
    txInFlight = 0;
    txReady = -1;

    // Wait for CS to be HIGH (between transactions) before starting the SM,
    // so the SM starts on a clean CS LOW at the start of a transaction.
    {
        absolute_time_t dl = make_timeout_time_ms(2000);
        while (!gpio_get(gpioCs) && !time_reached(dl)) tight_loop_contents();
        if (time_reached(dl))
            printf("RP2350_SPIComms: warning — CS never went HIGH during start()\n");
    }

    rxActive = 0;
    rxPending = -1;
    armRx();
    armTx(txInFlight);

    pio_sm_set_enabled(pio, pio_sm, true);

    printf("RP2350_SPIComms: PIO SM started, DMA RX=%d TX=%d\n", dmaRxChan, dmaTxChan);
}

__attribute__((section(".time_critical.spi_nss_irq")))
void RP2350_SPIComms::handleNssInterrupt() {
    if (gpio_get(gpioCs) == 0) {
        return;     // only the rising (end of transaction) edge matters
    }

    // BCM2835 SPI holds CS low for ~1 SCK period after the final clock edge.
    // During that window the SM wraps to wait_cs, finds CSN=0, falls through
    // and starts a phantom byte.  Park the SM at wait_cs and clear its shift
    // registers so the next transaction starts clean.
    pio_sm_exec(pio, pio_sm,
        pio_encode_jmp(pio_prog_offset + spi_slave_mode0_offset_wait_cs));
    pio_sm_exec(pio, pio_sm, pio_encode_mov(pio_isr, pio_null));
    pio_sm_exec(pio, pio_sm, pio_encode_mov(pio_osr, pio_null));

    // Let RX DMA take the last byte out of the FIFO (it is pushed on the
    // final SCK rising edge, before CS rises; DMA moves it within ns).
    for (int i = 0; i < 32 && !pio_sm_is_rx_fifo_empty(pio, pio_sm); i++) {
        tight_loop_contents();
    }

    uint32_t remaining = dma_channel_hw_addr(dmaRxChan)->transfer_count & DMA_COUNT_MASK;
    dma_channel_abort(dmaRxChan);
    dma_channel_abort(dmaTxChan);
    pio_sm_clear_fifos(pio, pio_sm);

    if (remaining == 0) {
        // Exactly one packet: hand it to tasks(), receive into the other buffer.
        if (rxPending >= 0) {
            rxOverrun = rxOverrun + 1;
        }
        rxPending = (int8_t)rxActive;
        rxActive ^= 1;
    } else if (remaining != Config::dataBuffSize) {
        // Wrong length (glitch, or a host built for another packet size).
        // Drop it; the next transaction starts from byte 0 again.
        rxFraming = rxFraming + 1;
    }
    armRx();

    // Newest complete TX packet, or resend the previous one.
    if (txReady >= 0) {
        txInFlight = (uint8_t)txReady;
        txReady = -1;
    }
    armTx(txInFlight);
}

void RP2350_SPIComms::buildNextTx() {
    // Pick a buffer that is neither in flight nor the current ready one.
    uint32_t irq = save_and_disable_interrupts();
    uint8_t inFlight = txInFlight;
    int8_t ready = txReady;
    restore_interrupts(irq);

    uint8_t idx = 0;
    while (idx == inFlight || (int)idx == ready) {
        idx++;
    }

    buildTxPacket(s_txBuffer[idx], Config::pruData);

    irq = save_and_disable_interrupts();
    txReady = (int8_t)idx;
    restore_interrupts(irq);
}

void RP2350_SPIComms::tasks() {
    int8_t pending = rxPending;
    if (pending >= 0) {
        acceptRxPacket(s_rxDMABuffer.buffer[pending].rxBuffer);

        uint32_t irq = save_and_disable_interrupts();
        if (rxPending == pending) {
            rxPending = -1;
        }
        restore_interrupts(irq);
    }

    // Keep the next TX packet fresh (encoder counts, inputs, seq echo).
    buildNextTx();
}
