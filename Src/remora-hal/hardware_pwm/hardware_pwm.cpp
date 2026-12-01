#include "hardware_pwm.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include <cstdio>

HardwarePWM::Slice HardwarePWM::slices[12] = {};

static int parseGpioNum(const std::string& pin) {
    if (pin.size() >= 3 && pin.substr(0, 2) == "GP") {
        try {
            int n = std::stoi(pin.substr(2));
            if (n >= 0 && n < (int)NUM_BANK0_GPIOS) return n;
        }
        catch (...) {}
    }
    printf("HardwarePWM: invalid pin '%s'\n", pin.c_str());
    return -1;
}

void HardwarePWM::configureSlice(uint slice, uint32_t periodUs) {
    if (periodUs == 0) periodUs = 1;
    uint64_t countsPerPeriod = ((uint64_t)clock_get_hz(clk_sys) * periodUs) / 1000000u;
    // counts per period <= 65535 so a 100% level (= counts) still fits 16 bits
    uint32_t div = (uint32_t)((countsPerPeriod + 65534u) / 65535u);   // ceil
    if (div < 1)   div = 1;
    if (div > 255) div = 255;   // longest period ~111 ms at 150 MHz
    uint32_t top = (uint32_t)(countsPerPeriod / div);
    if (top < 2)      top = 2;
    if (top > 65535u) top = 65535u;

    Slice& s = slices[slice];
    s.periodUs = periodUs;
    s.top = top - 1;

    pwm_set_clkdiv_int_frac(slice, (uint8_t)div, 0);
    pwm_set_wrap(slice, (uint16_t)s.top);

    // The wrap changed: recompute both channels' compare levels.
    for (auto* ch : s.chan) {
        if (ch) ch->changePulsewidth(ch->dutyPercent);
    }
}

HardwarePWM::HardwarePWM(uint32_t initialPeriodUs, float initialDutyPercent,
                          const std::string& pin)
    : gpioNum(0), sliceNum(0), channel(0), valid(false),
      dutyPercent(initialDutyPercent)
{
    int gpio = parseGpioNum(pin);
    if (gpio < 0) return;

    gpioNum  = (uint)gpio;
    sliceNum = pwm_gpio_to_slice_num(gpioNum);
    channel  = pwm_gpio_to_channel(gpioNum);
    valid    = true;

    Slice& s = slices[sliceNum];
    HardwarePWM* sibling = s.chan[channel ^ 1u];
    s.chan[channel] = this;

    if (!sibling) {
        pwm_config cfg = pwm_get_default_config();
        pwm_init(sliceNum, &cfg, false);
        configureSlice(sliceNum, initialPeriodUs);
        pwm_set_enabled(sliceNum, true);
    } else if (sibling && s.periodUs != initialPeriodUs) {
        printf("HardwarePWM: GP%u shares slice %u with another PWM; using that PWM's period (%lu us, not %lu us)\n",
               gpioNum, sliceNum, (unsigned long)s.periodUs, (unsigned long)initialPeriodUs);
    }

    changePulsewidth(initialDutyPercent);
    gpio_set_function(gpioNum, GPIO_FUNC_PWM);

    printf("HardwarePWM: GP%u (slice %u chan %u) period=%lu us, %lu steps, duty=%.1f%%\n",
           gpioNum, sliceNum, channel, (unsigned long)s.periodUs,
           (unsigned long)s.top + 1, (double)initialDutyPercent);
}

bool HardwarePWM::setDriveStrength(int mA) {
    if (!valid) return false;
    gpio_drive_strength d;
    switch (mA) {
        case 2:  d = GPIO_DRIVE_STRENGTH_2MA;  break;
        case 4:  d = GPIO_DRIVE_STRENGTH_4MA;  break;
        case 8:  d = GPIO_DRIVE_STRENGTH_8MA;  break;
        case 12: d = GPIO_DRIVE_STRENGTH_12MA; break;
        default: return false;
    }
    gpio_set_drive_strength(gpioNum, d);
    printf("HardwarePWM: GP%u drive %d mA\n", gpioNum, mA);
    return true;
}

HardwarePWM::~HardwarePWM() {
    if (!valid) return;
    Slice& s = slices[sliceNum];
    s.chan[channel] = nullptr;
    if (!s.chan[channel ^ 1u]) {
        pwm_set_enabled(sliceNum, false);
    }
}

void HardwarePWM::changePeriod(uint32_t newPeriodUs) {
    if (!valid || newPeriodUs == 0) return;
    if (newPeriodUs == slices[sliceNum].periodUs) return;
    configureSlice(sliceNum, newPeriodUs);
}

void HardwarePWM::changePulsewidth(float newDutyPercent) {
    dutyPercent = newDutyPercent;
    if (!valid) return;

    const Slice& s = slices[sliceNum];
    uint32_t counts = s.top + 1u;
    float d = newDutyPercent;
    if (!(d > 0.0f)) d = 0.0f;
    if (d > 100.0f)  d = 100.0f;
    // level = counts gives 100% (output high for the whole period).
    uint32_t level = (uint32_t)((d / 100.0f) * (float)counts + 0.5f);
    if (level > counts) level = counts;
    pwm_set_chan_level(sliceNum, channel, (uint16_t)level);
}
