#include "hardware_qei.h"
#include "pin/pin.h"   // for PULLUP / PULLDOWN / NONE constants
#include <cstdio>

// The pico-examples quadrature_encoder PIO program.
#ifdef HAS_QUADRATURE_ENCODER_PIO_H
#  include "quadrature_encoder.pio.h"
#endif

namespace {

// Per-PIO-block bookkeeping for the encoder program.  The GPIO window is
// read from the hardware each time (a PIO Stepgen may have set it).
struct EncoderPioBlock {
    PIO  pio;
    bool programLoaded;
};

EncoderPioBlock s_blocks[] = {
    { pio1, false },
    { pio2, false },
};

uint blockBase(PIO pio) {
#if NUM_BANK0_GPIOS > 32
    return pio_get_gpio_base(pio);
#else
    (void)pio;
    return 0;
#endif
}

bool blockIsEmpty(PIO pio) {
    for (uint i = 0; i < NUM_PIO_STATE_MACHINES; i++) {
        if (pio_sm_is_claimed(pio, i)) return false;
    }
    return true;
}

void applyPull(int gpio, int modifier) {
    if (modifier == PULLUP || modifier == OPENDRAIN) {
        gpio_pull_up(gpio);
    } else if (modifier == PULLDOWN) {
        gpio_pull_down(gpio);
    } else {
        gpio_disable_pulls(gpio);
    }
}

} // namespace

Hardware_QEI::Hardware_QEI(bool hasIndex, int modifier,
                            int chAPin, int chBPin, int indexPin,
                            bool indexInvert)
    : pioInst(nullptr), smNum(-1),
      chAPin(chAPin), chBPin(chBPin), indexPin(indexPin),
      hasIndex(hasIndex), indexInvert(indexInvert), modifier(modifier), initialised(false),
      indexInterrupt(nullptr),
      armed(false), indexDetected(false), indexCount(0)
{}

bool Hardware_QEI::claimStateMachine() {
#ifdef HAS_QUADRATURE_ENCODER_PIO_H
    for (auto& block : s_blocks) {
        // Does the pair fit the block's current GPIO window (0-31 or 16-47)?
        uint base = blockBase(block.pio);
        bool fits = chAPin >= (int)base && chBPin <= (int)base + 31;

#if NUM_BANK0_GPIOS > 32
        if (!fits && !block.programLoaded && blockIsEmpty(block.pio)) {
            // Untouched block: move its window to suit this pair.
            uint wanted = (chBPin > 31) ? 16u : 0u;
            if (chAPin >= (int)wanted && chBPin <= (int)wanted + 31 &&
                pio_set_gpio_base(block.pio, wanted) == PICO_OK) {
                fits = true;
            }
        }
#endif
        if (!fits) {
            continue;
        }

        // The program uses .origin 0 and most of the instruction memory: it
        // only fits a block that nothing else has loaded a program into.
        if (!block.programLoaded && !pio_can_add_program(block.pio, &quadrature_encoder_program)) {
            continue;
        }

        int sm = pio_claim_unused_sm(block.pio, false);
        if (sm < 0) {
            continue;
        }

        if (!block.programLoaded) {
            if (pio_add_program(block.pio, &quadrature_encoder_program) < 0) {
                pio_sm_unclaim(block.pio, (uint)sm);
                continue;
            }
            block.programLoaded = true;
        }

        pioInst = block.pio;
        smNum = sm;
        return true;
    }
#endif
    return false;
}

void Hardware_QEI::init() {
    printf("Hardware_QEI: initialising on GP%d/GP%d%s\n",
           chAPin, chBPin, hasIndex ? " with index" : "");

#ifdef HAS_QUADRATURE_ENCODER_PIO_H
    if (chBPin != chAPin + 1) {
        printf("Hardware_QEI: ChB (GP%d) must be ChA + 1 (GP%d)\n", chBPin, chAPin + 1);
        return;
    }
    if (!claimStateMachine()) {
        printf("Hardware_QEI: no free PIO state machine for GP%d/GP%d (max 8 encoders on PIO1/PIO2; "
               "pins must fit the block's GPIO window; a 5th+ PIO Stepgen listed before the "
               "QEIs takes a block — list QEI modules first)\n", chAPin, chBPin);
        return;
    }

    quadrature_encoder_program_init(pioInst, (uint)smNum, (uint)chAPin, 0); // max_step_rate=0 (unlimited)
    // The program init always enables pull-ups; apply the configured modifier.
    applyPull(chAPin, modifier);
    applyPull(chBPin, modifier);

    if (hasIndex && indexPin >= 0) {
        indexInterrupt = new ModuleInterrupt<Hardware_QEI>(
            GPIO_IRQ_SLOT(indexPin),
            this,
            &Hardware_QEI::handleIndexInterrupt
        );

        gpio_init(indexPin);
        gpio_set_dir(indexPin, GPIO_IN);
        applyPull(indexPin, modifier);
        // Latch on the leading edge of the index pulse.
        gpio_set_irq_enabled(indexPin, indexInvert ? GPIO_IRQ_EDGE_FALL : GPIO_IRQ_EDGE_RISE, true);
    }
    initialised = true;
    printf("Hardware_QEI: PIO%u SM%d\n", pio_get_index(pioInst), smNum);
#else
    printf("Hardware_QEI: PIO program header not included — "
           "define HAS_QUADRATURE_ENCODER_PIO_H and include the generated header.\n");
#endif
}

int32_t Hardware_QEI::get() {
#ifdef HAS_QUADRATURE_ENCODER_PIO_H
    if (!initialised) return 0;
    return quadrature_encoder_get_count(pioInst, (uint)smNum);
#else
    return 0;
#endif
}

void Hardware_QEI::handleIndexInterrupt() {
    if (armed && !indexDetected) {
        indexCount = get();
        __sync_synchronize();   // count visible before the flag
        indexDetected = true;
    }
}
