// RP2350 implementations of the optional remora-core HAL hooks
// (remora-core/halHooks.h).  The watchdog hooks are in hal_watchdog.cpp.

#include <cstdio>
#include <cstring>
#include <cstdlib>

#include "hardware/gpio.h"
#include "../remora-core/halHooks.h"
#include "../remora-core/modules/module.h"
#include "modules/pioStepgen/pioStepgen.h"

// RP2350-specific modules.
std::shared_ptr<Module> hal_create_module(const char* thread, const char* type,
                                          JsonVariant config, Remora* instance,
                                          bool& handled)
{
    handled = false;
    if (strcmp(thread, "Servo") == 0 && strcmp(type, "PIO Stepgen") == 0) {
        handled = true;
        return PioStepgen::create(config, instance);
    }
    return nullptr;
}

// "Drive mA": RP2350 pads support 2, 4 (reset default), 8 and 12 mA.
bool hal_set_pin_drive(const std::string& pin, int mA)
{
    if (pin.size() < 3 || pin.compare(0, 2, "GP") != 0) return false;
    int gpio = atoi(pin.c_str() + 2);
    if (gpio < 0 || gpio >= (int)NUM_BANK0_GPIOS) return false;

    gpio_drive_strength d;
    switch (mA) {
        case 2:  d = GPIO_DRIVE_STRENGTH_2MA;  break;
        case 4:  d = GPIO_DRIVE_STRENGTH_4MA;  break;
        case 8:  d = GPIO_DRIVE_STRENGTH_8MA;  break;
        case 12: d = GPIO_DRIVE_STRENGTH_12MA; break;
        default: return false;
    }
    gpio_set_drive_strength((uint)gpio, d);
    printf("GP%d drive %d mA\n", gpio, mA);
    return true;
}
