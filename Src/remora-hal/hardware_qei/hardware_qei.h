#pragma once
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/gpio.h"
#include "hardware.h"
#include "remora-core/modules/moduleInterrupt.h"

// RP2350 hardware quadrature encoder using PIO.
//
// The PIO quadrature encoder program (quadrature_encoder.pio from pico-examples)
// is loaded into a PIO state machine.  It decodes all four transitions per
// electrical cycle and accumulates a signed 32-bit count accessible via
// quadrature_encoder_get_count().
//
// PIO allocation: the program uses '.origin 0' and fills the instruction
// memory, so each PIO block holds it once and runs up to 4 encoders.  PIO0
// is the SPI slave, so encoders use PIO1 then PIO2: up to 8 encoders.
// Each PIO block sees a 32-GPIO window (GPIO0-31, or GPIO16-47 on RP2350B);
// the window is fixed by the first encoder placed in a block.
//
// The index pin (Z channel) is handled by a GPIO interrupt.  It only records
// the count while 'armed' is set (by the QEI module, when the host has asked
// for an index event), so a stale index from before arming is never used.
//
// NOTE: chA and chB must be consecutive GPIOs (chB = chA + 1) because the PIO
// program reads them with IN PINS 2.

class Hardware_QEI {
private:
    PIO  pioInst;
    int  smNum;

    int  chAPin;
    int  chBPin;
    int  indexPin;
    bool hasIndex;
    bool indexInvert;   // latch on the falling edge (index inverted by the board)
    int  modifier;
    bool initialised;

    ModuleInterrupt<Hardware_QEI>* indexInterrupt;

    void handleIndexInterrupt();
    bool claimStateMachine();

public:
    volatile bool    armed;           // capture the next index edge
    volatile bool    indexDetected;   // set by the ISR, cleared by the QEI module
    volatile int32_t indexCount;      // count at the index edge (valid when indexDetected)

    // hasIndex: true to enable the Z-channel interrupt
    // modifier: PULLUP / PULLDOWN / NONE for all encoder inputs
    // chAPin, chBPin: consecutive GPIO numbers for the A and B encoder channels
    // indexPin: GPIO for the Z channel (-1 if unused)
    // indexInvert: true if the index pulse is active-low at the GPIO (e.g.
    //   RP23-PP2-E, where the 74LVC14 input buffers invert it)
    Hardware_QEI(bool hasIndex, int modifier,
                 int chAPin = 14, int chBPin = 15, int indexPin = -1,
                 bool indexInvert = false);

    void     init();
    bool     ok() const { return initialised; }
    int32_t  get();   // current signed encoder count
};
