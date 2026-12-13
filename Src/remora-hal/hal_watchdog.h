#pragma once
#include <cstdint>
#include "../remora-core/halHooks.h"   // hal_watchdog_start / hal_watchdog_service

/*
 * Hardware watchdog with heartbeats.
 *
 * Core 0's main loop (Remora::run) calls hal_watchdog_service() on every pass.
 * It feeds the RP2350 watchdog only when every heartbeat source has beaten
 * since the last feed:
 *   - WDG_SRC_SERVO: the servo thread's timer tick (after all modules update)
 *   - WDG_SRC_CORE1: Core 1's comms loop
 * So a hang in Core 0's main loop, in the servo thread (or a module inside it),
 * or on Core 1 stops the feeding, and the chip resets after the timeout.  A
 * reset releases every GPIO (inputs, default pulls), which drops the
 * drive-enable interlock and the Output Enable lines.
 *
 * hal_reboot() is used for every deliberate reboot (Reset Pin, TFTP upload,
 * HAL_NVIC_SystemReset): it stops the feeding so the reboot delay isn't
 * extended by hal_watchdog_service().
 */

enum WatchdogSource : unsigned {
    WDG_SRC_SERVO = 0,
    WDG_SRC_CORE1 = 1,
    WDG_SRC_COUNT
};

// Timeout.  Must exceed the longest flash sector erase (~400 ms worst case;
// the erase code feeds before each sector).
constexpr uint32_t HAL_WATCHDOG_TIMEOUT_MS = 500;

// hal_watchdog_start() (remora-core hook, called once the threads run) arms
// the watchdog; it is enabled on the first hal_watchdog_service() pass after
// every source has beaten once.

// Record a heartbeat from one source (single writer per source).
void hal_watchdog_heartbeat(unsigned source);

// hal_watchdog_service() (remora-core hook, Core 0 main loop): feed if every
// source has beaten since the last feed.

// Feed unconditionally (before long flash erases, which stop both cores).
void hal_watchdog_feed_raw();

// Deliberate reboot after delay_ms (0 = now); stops further feeding.
void hal_reboot(uint32_t delay_ms);

// Print whether the last reset was a watchdog timeout.  Call at boot.
void hal_watchdog_report_boot();
