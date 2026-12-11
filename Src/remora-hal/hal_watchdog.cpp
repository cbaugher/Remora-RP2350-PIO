#include "hal_watchdog.h"

#include <cstdio>
#include "pico/stdlib.h"
#include "hardware/watchdog.h"

static volatile uint32_t beats[WDG_SRC_COUNT];
static uint32_t seen[WDG_SRC_COUNT];
static uint32_t timeoutMs = 0;
static volatile bool running = false;
static volatile bool rebooting = false;

void hal_watchdog_start(uint32_t timeout_ms)
{
    // Armed here; enabled by hal_watchdog_service() once every source has
    // beaten at least once, so a slow Core 1 start (W5500 link-up) can't
    // cause a reset loop.
    timeoutMs = timeout_ms;
}

static bool allSourcesBeat()
{
    for (unsigned i = 0; i < WDG_SRC_COUNT; ++i) {
        if (beats[i] == seen[i]) return false;
    }
    for (unsigned i = 0; i < WDG_SRC_COUNT; ++i) {
        seen[i] = beats[i];
    }
    return true;
}

void hal_watchdog_heartbeat(unsigned source)
{
    if (source < WDG_SRC_COUNT) {
        beats[source] = beats[source] + 1;
    }
}

void hal_watchdog_service()
{
    if (rebooting || timeoutMs == 0) return;
    if (!allSourcesBeat()) return;          // a source hasn't run since the last feed
    if (!running) {
        // pause_on_debug: don't reset while halted in a debugger.
        watchdog_enable(timeoutMs, true);
        running = true;
        printf("Watchdog running (%lu ms; servo thread + Core 1 + main loop)\n",
               (unsigned long)timeoutMs);
        return;
    }
    watchdog_update();
}

void hal_watchdog_feed_raw()
{
    if (running && !rebooting) {
        watchdog_update();
    }
}

void hal_reboot(uint32_t delay_ms)
{
    rebooting = true;
    watchdog_reboot(0, 0, delay_ms);
    if (delay_ms == 0) {
        while (true) { tight_loop_contents(); }
    }
}

void hal_watchdog_report_boot()
{
    // watchdog_enable() marks scratch[4]; watchdog_reboot() (deliberate) doesn't.
    if (watchdog_enable_caused_reboot()) {
        printf("*** Last reset was a WATCHDOG TIMEOUT (firmware hang) ***\n");
    }
}
