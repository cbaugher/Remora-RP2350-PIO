#pragma once
#include <string>
#include <cstdint>
#include "pico/stdlib.h"

// RP2350 hardware PWM.
//
// Every GPIO can produce PWM output; the slice and channel come from
// pwm_gpio_to_slice_num() / pwm_gpio_to_channel() (12 slices on RP2350B).
//
// Resolution: the counter runs as fast as the 16-bit wrap allows.  The clock
// divider is the smallest whole number that fits the period into 65536
// counts, so a 1 kHz output has 50000 steps (150 MHz / 3) instead of the
// 1000 steps of a fixed 1 MHz counter.  A whole-number divider avoids the
// period jitter a fractional divider adds.
//
// Two GPIOs on the same slice share the counter and therefore the period.
// Both channels are tracked, so a period change keeps the sibling channel's
// duty correct.

class HardwarePWM {
private:
    uint     gpioNum;
    uint     sliceNum;
    uint     channel;       // PWM_CHAN_A or PWM_CHAN_B
    bool     valid;

    struct Slice {
        HardwarePWM* chan[2];
        uint32_t     periodUs;
        uint32_t     top;       // wrap value; counts per period = top + 1
    };
    static Slice slices[12];

    static void configureSlice(uint slice, uint32_t periodUs);

public:
    float    dutyPercent;

    // pin: "GPn" string, e.g. "GP1"
    HardwarePWM(uint32_t initialPeriodUs, float initialDutyPercent,
                const std::string& pin);
    ~HardwarePWM();

    void changePeriod(uint32_t newPeriodUs);

    // Pad drive strength in mA: 2, 4 (reset default), 8 or 12.  Returns false
    // for any other value (pad left unchanged).
    bool setDriveStrength(int mA);
    void changePulsewidth(float newDutyPercent);

    // Snake-case aliases for compatibility with remora-core's PWM module
    void change_period(uint32_t p)  { changePeriod(p); }
    void change_pulsewidth(float d) { changePulsewidth(d); }
};
