#pragma once
#include <cstdint>
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "step_timeline.h"

// PIO step/dir generator for one joint (stepgen.pio + StepTimeline).
//
// Exact step pulse width and DIR setup/hold.  Steps are spaced by the
// commanded rate on a continuous timeline that runs one servo period behind
// the commands (see step_timeline.h).  Max rate ≈ 1 / (2 × step length):
// ≈198 kHz at 2.5 µs.
//
// Feedback: executedSteps() counts only steps that have left the board, from
// the timeline and the time since start.  On stop() (disable, safe state)
// the count is taken at the moment the state machine is halted, so steps
// that were queued but never output are not counted.
//
// PIO allocation: on Ethernet builds PIO0 first (free there), then PIO2,
// then PIO1; SPI builds skip PIO0 (SPI slave).  The program is loaded once
// per block.  A block's GPIO window (0-31 or 16-47 on RP2350B) is fixed once
// anything is loaded in it; step and dir must both be inside it.

class Hardware_Stepgen {
private:
    PIO      pio;
    int      sm;
    uint     offset;
    int      stepGpio;
    int      dirGpio;
    bool     initialised;
    uint32_t highWait;          // H (cycles)
    uint32_t cyclesPerUs;
    uint64_t startUs;           // time of timeline cycle 0
    StepTimeline timeline;
    uint32_t overruns;          // planning failures / FIFO underruns (diagnostic)

    bool claim();
    void loadIsr();
    void haltAndPark();
    bool push(const StepTimeline::Command& cmd);
    int64_t nowCycles() const;

public:
    // stepLengthNs / dirSetupNs: pulse width and DIR setup (and hold) time
    // servoFreq: rate run() is called at
    Hardware_Stepgen(int stepGpio, int dirGpio, uint32_t stepLengthNs,
                     uint32_t dirSetupNs, uint32_t servoFreq,
                     bool invertStep, bool invertDir);

    bool ok() const { return initialised; }

    // Max step rate (steps/s) for the configured pulse timing.
    uint32_t maxRate() const { return timeline.maxRate(); }

    // Plan the next servo period at 'freq' steps/s (sign = direction).
    // Starts the timeline (one period of pre-roll) if it is not running.
    void run(int32_t freq);

    // Steps output so far (signed, since power-up).
    int64_t executedSteps();

    // Halt now: drop everything not yet output, park STEP low.
    void stop();

    uint32_t overrunCount() const { return overruns; }
};
