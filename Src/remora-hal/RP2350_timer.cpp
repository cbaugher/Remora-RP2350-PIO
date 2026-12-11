#include "RP2350_timer.h"
#include "remora-core/thread/timerInterrupt.h"  // needed for complete type in unique_ptr<TimerInterrupt> destructor
#include "remora-core/thread/pruThread.h"
#include "hardware/irq.h"
#include "hal_watchdog.h"
#include <cstdio>

RP2350_timer::RP2350_timer(uint alarmNum, bool useTimer1,
                            uint32_t frequency, pruThread* ownerPtr,
                            int irqPriority)
    : pool(nullptr), alarmNum(alarmNum), useTimer1(useTimer1),
      irqPriority(irqPriority), alarmId(0),
      periodWholeUs(0), periodRemainder(0), fractionAcc(0),
      stopRequested(false)
{
    this->frequency     = frequency;
    this->timerOwnerPtr = ownerPtr;
    this->timerRunning  = false;
}

void RP2350_timer::configTimer() {
    if (frequency == 0 || frequency > 500000) {
        printf("RP2350_timer: invalid frequency %lu Hz\n", (unsigned long)frequency);
        return;
    }
    periodWholeUs   = 1000000u / frequency;
    periodRemainder = 1000000u % frequency;
    fractionAcc     = 0;

    // A pool on a dedicated hardware alarm, created on the calling core
    // (Core 0), so this thread has its own IRQ line and priority.
    alarm_pool_timer_t* timer = alarm_pool_timer_for_timer_num(useTimer1 ? 1u : 0u);
    pool = alarm_pool_create_on_timer(timer, alarmNum, 4);
    if (!pool) {
        printf("RP2350_timer: could not create alarm pool on TIMER%u alarm %u\n",
               useTimer1 ? 1u : 0u, alarmNum);
        return;
    }

    uint irqNum = timer_hardware_alarm_get_irq_num(useTimer1 ? timer1_hw : timer0_hw, alarmNum);
    irq_set_priority(irqNum, (uint8_t)irqPriority);
    printf("RP2350_timer: TIMER%u alarm %u, %lu Hz (%lu%s us), IRQ %u priority 0x%02x\n",
           useTimer1 ? 1u : 0u, alarmNum, (unsigned long)frequency,
           (unsigned long)periodWholeUs, periodRemainder ? "+frac" : "",
           irqNum, irqPriority);
}

int64_t RP2350_timer::alarmCallback(alarm_id_t, void* user_data) {
    auto* self = static_cast<RP2350_timer*>(user_data);
    if (self->stopRequested) {
        return 0;   // do not reschedule
    }

    self->timerTick();

    // Next period: whole µs plus one extra µs often enough to make the
    // average exactly 1/frequency.
    uint32_t next = self->periodWholeUs;
    self->fractionAcc += self->periodRemainder;
    if (self->fractionAcc >= self->frequency) {
        self->fractionAcc -= self->frequency;
        next++;
    }
    // Negative: reschedule relative to the previous target time (no drift).
    return -(int64_t)next;
}

void RP2350_timer::startTimer() {
    if (!pool || periodWholeUs == 0) {
        printf("RP2350_timer: not configured, cannot start\n");
        return;
    }
    stopRequested = false;
    alarmId = alarm_pool_add_alarm_in_us(pool, periodWholeUs, alarmCallback, this, true);
    if (alarmId <= 0) {
        printf("RP2350_timer: failed to start alarm\n");
        return;
    }
    timerRunning = true;
    printf("RP2350_timer: started at %lu Hz\n", (unsigned long)frequency);
}

void RP2350_timer::stopTimer() {
    stopRequested = true;
    if (pool && alarmId > 0) {
        alarm_pool_cancel_alarm(pool, alarmId);
    }
    timerRunning = false;
}

void RP2350_timer::timerTick() {
    if (timerOwnerPtr) {
        timerOwnerPtr->update();
    }
    // After update(): a module stuck inside the thread stops the beats.
    if (heartbeatSource >= 0) {
        hal_watchdog_heartbeat((unsigned)heartbeatSource);
    }
}
