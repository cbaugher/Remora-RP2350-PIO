#include "hardware_qei.h"
#include "pin/pin.h"   // for PULLUP / PULLDOWN / NONE constants
#include <cstdio>

// The pico-examples quadrature_encoder PIO program.
#ifdef HAS_QUADRATURE_ENCODER_PIO_H
#  include "quadrature_encoder.pio.h"
#endif

namespace {

// Per-PIO-block bookkeeping for the encoder program.
struct EncoderPioBlock {
    PIO  pio;
    bool programLoaded;
    int  gpioBase;      // -1 until the first encoder fixes the window
};

EncoderPioBlock s_blocks[] = {
    { pio1, false, -1 },
    { pio2, false, -1 },
};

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
        // The window this encoder needs: GPIO0-31 if possible, else GPIO16-47.
        int neededBase = (chBPin <= 31) ? 0 : 16;
        if (block.gpioBase >= 0 && block.gpioBase != neededBase) {
            // Block already serves the other window.  A pin pair inside
            // 16..31 fits either window.
            if (!(chAPin >= block.gpioBase && chBPin <= block.gpioBase + 31)) {
                continue;
            }
            neededBase = block.gpioBase;
        }

        int sm = pio_claim_unused_sm(block.pio, false);
        if (sm < 0) {
            continue;
        }

        if (!block.programLoaded) {
            if (block.gpioBase < 0) {
                pio_set_gpio_base(block.pio, (uint)neededBase);
                block.gpioBase = neededBase;
            }
            if (!pio_can_add_program(block.pio, &quadrature_encoder_program)) {
                pio_sm_unclaim(block.pio, (uint)sm);
                continue;
            }
            pio_add_program(block.pio, &quadrature_encoder_program);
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
        printf("Hardware_QEI: no free PIO state machine for GP%d/GP%d (max 8 encoders; "
               "pins must fit one PIO GPIO window)\n", chAPin, chBPin);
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
