#pragma once
#include <cstdint>
#include "pico/stdlib.h"
#include "hardware/pio.h"

// PIO step/dir generator for one joint (stepgen.pio).
//
// Exact step pulse width and direction setup/hold, independent of the
// thread rates.  Steps for each servo period are sent as one burst, spread
// evenly over ~99.5% of the period, so the rate is limited only by the pulse
// timing: max ≈ 1 / (2 × step length).  2.5 µs pulses → ≈ 200 kHz.
//
// PIO allocation: on Ethernet builds PIO0 first (free there), then PIO2,
// then PIO1; SPI builds skip PIO0 (SPI slave).  The program is loaded once
// per block.  A block's GPIO window (0-31 or 16-47 on RP2350B) is fixed by
// the first program placed in it; step and dir must both be inside it.

class Hardware_Stepgen {
private:
    PIO      pio;
    int      sm;
    uint     offset;
    int      stepGpio;
    int      dirGpio;
    bool     initialised;

    uint32_t highWait;          // H (cycles)
    uint32_t minLowWait;        // smallest L allowed
    uint32_t dirSetupWait;      // smallest L for the first step after DIR changes
    uint32_t dirHoldWait;       // delay command before a reversal
    uint32_t burstCycles;       // usable cycles per servo period
    int      lastDir;           // -1 = none yet, 0 = reverse, 1 = forward

    bool claim();
    void loadIsr();

public:
    // stepLengthNs / dirSetupNs: pulse width and DIR setup (and hold) time
    // servoFreq: rate update() is called at (bursts per second)
    Hardware_Stepgen(int stepGpio, int dirGpio, uint32_t stepLengthNs,
                     uint32_t dirSetupNs, uint32_t servoFreq,
                     bool invertStep, bool invertDir);

    bool ok() const { return initialised; }

    // Largest step count one servo period can hold.
    uint32_t maxStepsPerPeriod() const;

    // Queue a burst of |steps| steps (sign = direction) for one servo
    // period.  Returns false (nothing queued) if the FIFO has no room.
    bool queue(int32_t steps);

    // Abort everything queued and park STEP low (disable / safe state).
    void stop();
};
