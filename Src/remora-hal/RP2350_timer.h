#pragma once
#include "hardware/timer.h"
#include "pico/time.h"
#include "remora-core/thread/pruTimer.h"

// RP2350 implementation of pruTimer.
//
// Each thread gets its own hardware alarm and therefore its own IRQ line and
// NVIC priority, so the base thread can pre-empt the servo thread:
//   Base thread   — TIMER0 alarm 0, IRQ priority 0x00 (highest)
//   Servo thread  — TIMER0 alarm 1, IRQ priority 0x40
//   Serial thread — TIMER1 alarm 0, IRQ priority 0x80
// (Previously base and servo shared the default alarm pool, i.e. one IRQ, so
// the whole servo thread ran inside the base thread's interrupt and the
// configured priorities were set on IRQ lines that were never used.)
//
// The timer resolution is 1 µs.  For rates that are not a whole number of
// microseconds (e.g. 80 kHz = 12.5 µs) the period alternates between the two
// neighbouring whole-µs values so the average rate is exact — stepgen DDS
// scaling assumes the configured thread frequency.  Each callback is
// scheduled from the previous target time, so there is no drift.

class RP2350_timer : public pruTimer {
private:
    alarm_pool_t*     pool;
    uint              alarmNum;     // 0–3 within the chosen timer block
    bool              useTimer1;    // false = TIMER0, true = TIMER1
    int               irqPriority;  // 0 (highest) – 255 (lowest)
    alarm_id_t        alarmId;

    uint32_t          periodWholeUs;  // 1e6 / frequency
    uint32_t          periodRemainder;// 1e6 % frequency
    uint32_t          fractionAcc;
    volatile bool     stopRequested;
    int               heartbeatSource = -1;  // hal_watchdog source, -1 = none

    static int64_t alarmCallback(alarm_id_t id, void* user_data);

public:
    // alarmNum:    which alarm channel to use (0–3)
    // useTimer1:   false for TIMER0, true for TIMER1
    // frequency:   interrupt rate in Hz
    // ownerPtr:    pruThread that owns this timer (set by pruThread itself)
    // irqPriority: 0 = highest, 255 = lowest
    RP2350_timer(uint alarmNum, bool useTimer1,
                 uint32_t frequency, pruThread* ownerPtr,
                 int irqPriority = 0);

    void configTimer() override;
    void startTimer()  override;
    void stopTimer()   override;
    void timerTick()   override;

    // Beat this hal_watchdog source after every tick (servo thread).
    void setWatchdogSource(int source) { heartbeatSource = source; }
};
