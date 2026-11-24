#pragma once
// Step timeline planner for stepgen.pio — no hardware dependencies, so it is
// unit-tested on the host (tests/step_timeline_test.cpp).
//
// The state machine runs one command after another with every cycle
// accounted for (see stepgen.pio), so commands are laid end to end on a
// continuous timeline measured in SM cycles since start():
//
//   - start() queues a one-servo-period delay (pre-roll).  From then on each
//     servo tick plans the window one period ahead, so the FIFO always holds
//     the next window when the current one finishes.
//   - plan(freq) emits exactly one command per window: the steps due in that
//     window at the commanded rate, spaced by the rate (not squeezed into a
//     burst), the first one placed exactly from the running step phase.
//     Steps are evenly spaced across window boundaries; the only error is
//     the rounding of the spacing to whole cycles (< 0.5 cycle per step,
//     reset every window).
//   - Window boundaries are k * clk / servoFreq (exact integer arithmetic),
//     which is also what the servo timer averages to.  The timer and clk_sys
//     come from the same crystal, so the timeline does not drift.
//   - executed(now) counts the steps whose STEP rise is at or before 'now'
//     (cycles since start) — the steps that have actually left the board.

#include <cstdint>
#include <cmath>

class StepTimeline {
public:
    struct Command {
        uint32_t a;     // DIR | N << 1 | L << 12
        uint32_t c;     // lead wait, old DIR (DIR hold)
        uint32_t f;     // wait to the first step, new DIR (DIR setup)
    };

    static constexpr uint32_t MAX_N = (1u << 11) - 1;   // steps per window
    static constexpr uint32_t MAX_L = (1u << 20) - 1;   // ≈7 ms at 150 MHz

    void configure(uint32_t clkHz_, uint32_t servoFreq_, uint32_t highWait, uint32_t setupCycles)
    {
        clkHz = clkHz_;
        servoFreq = servoFreq_;
        H = highWait;
        minL = H;                                  // STEP low (L+3) >= high (H+2)
        minSpacing = minL + H + 5;
        setupF = setupCycles > 5 ? setupCycles - 5 : 0;   // DIR -> STEP = F + 5
        holdC  = setupCycles > 9 ? setupCycles - 9 : 0;   // DIR hold = C + 9
        // Longest spacing a multi-step command can hold (L is 20 bits).
        maxSpacing = MAX_L + H + 5;
        reset(0);
    }

    // Forget the timeline; count continues from 'executedSteps'.
    void reset(int64_t executedSteps)
    {
        cursor = 0;
        window = 0;
        running = false;
        hasPhase = false;
        lastWasStep = false;
        tNext = 0.0;
        executedBase = executedSteps;
        head = tail = 0;
    }

    bool isRunning() const { return running; }

    // Max step rate (steps/s) the pulse timing allows.
    uint32_t maxRate() const { return minSpacing ? clkHz / minSpacing : 0; }

    // Pre-roll: one servo period of delay with DIR unchanged.
    Command start()
    {
        reset(executedBase);
        running = true;
        window = 1;
        return delayUntil(windowStart(1));
    }

    // Plan window 'window' for 'freq' steps/s (sign = direction).
    // Returns false if the command ring is full (should not happen).
    bool plan(int32_t freq, Command& out)
    {
        int64_t ws = windowStart(window);
        int64_t we = windowStart(window + 1);
        window++;

        if (freq == 0) {
            hasPhase = false;
            out = delayUntil(we);
            return true;
        }

        uint32_t dir = freq > 0 ? 1u : 0u;
        double interval = (double)clkHz / std::fabs((double)freq);
        if (interval < (double)minSpacing) interval = (double)minSpacing;
        // Very slow servo threads only: keep N within its 11-bit field.
        double windowLen = (double)(we - ws);
        if (windowLen / interval > (double)MAX_N) interval = windowLen / (double)MAX_N;

        if (!hasPhase || dir != phaseDir) {
            // From rest or after a reversal: first step one interval into the window.
            tNext = (double)ws + interval;
            hasPhase = true;
            phaseDir = dir;
        }

        if (tNext >= (double)we) {
            out = delayUntil(we);       // next step is in a later window
            return true;
        }
        uint32_t n = (uint32_t)std::ceil(((double)we - tNext) / interval);
        if (n == 0) n = 1;
        if (n > MAX_N) n = MAX_N;

        if (((tail + 1) % RING) == head) {
            return false;
        }

        uint32_t spacing = (uint32_t)std::llround(interval);
        if (spacing < minSpacing) spacing = minSpacing;
        if (n > 1 && spacing > maxSpacing) spacing = maxSpacing;
        uint32_t L = (n > 1) ? spacing - H - 5 : 0;    // unused for a single step

        // First STEP at the ideal time: lead (old DIR) + first wait (new DIR).
        bool dirChange = (dir != dirPin);
        int64_t slack = (int64_t)std::llround(tNext) - cursor - 13;   // = C + F
        int64_t c = 0;
        if (dirChange) {
            c = holdC;
            if (slack - c < (int64_t)setupF) slack = c + setupF;   // late only at a reversal near zero speed
        }
        // STEP low after the previous command's last step must be >= high:
        // first rise >= cursor + H + 1 (previous fall is at cursor - 1).
        int64_t minSlack = (int64_t)H + 1 - 13;
        if (lastWasStep && slack < minSlack) slack = minSlack;  // rounding at max rate only
        if (slack < c) slack = c;
        int64_t f = slack - c;

        int64_t r1 = cursor + c + f + 13;
        ring[tail] = { r1, n > 1 ? spacing : 1u, n, dir ? 1 : -1 };
        tail = (tail + 1) % RING;

        out = { dir | (n << 1) | (L << 12), (uint32_t)c, (uint32_t)f };
        cursor = r1 + (int64_t)(n - 1) * spacing + H + 3;
        dirPin = dir;
        lastWasStep = true;
        // If the first step was held back for DIR setup, continue the cadence
        // from where it actually landed instead of squeezing an interval
        // later to catch up.  (Lateness from the low-time rule is a few
        // cycles of rounding and is caught up within the rules.)
        if (dirChange && (double)r1 > tNext + 0.5) tNext = (double)r1;
        tNext += (double)n * interval;
        return true;
    }

    // Steps executed (signed) by SM cycle 'now' (cycles since start()).
    int64_t executed(int64_t now)
    {
        int64_t total = executedBase;
        uint32_t i = head;
        while (i != tail) {
            const Burst& b = ring[i];
            int64_t done = 0;
            if (now >= b.r1) {
                done = (now - b.r1) / (int64_t)b.spacing + 1;
                if (done > (int64_t)b.n) done = b.n;
            }
            if (done == (int64_t)b.n && i == head) {
                executedBase += b.sign * (int64_t)b.n;     // retire finished bursts
                head = (head + 1) % RING;
                total = executedBase;
            } else {
                total += b.sign * done;
            }
            i = (i + 1) % RING;
        }
        return total;
    }

    // Everything queued (used when the SM ran dry: all of it was output).
    int64_t queuedTotal() const
    {
        int64_t total = executedBase;
        for (uint32_t i = head; i != tail; i = (i + 1) % RING) {
            total += ring[i].sign * (int64_t)ring[i].n;
        }
        return total;
    }

    int64_t cursorCycles() const { return cursor; }

private:
    struct Burst {
        int64_t  r1;        // first STEP rise, SM cycles since start
        uint32_t spacing;
        uint32_t n;
        int32_t  sign;
    };
    static constexpr uint32_t RING = 8;

    Command delayUntil(int64_t target)
    {
        int64_t f = target - cursor - 12;
        if (f < 0) f = 0;               // already there: shortest delay
        cursor += f + 12;
        lastWasStep = false;
        return { dirPin, 0u, (uint32_t)f };
    }

    int64_t windowStart(int64_t k) const
    {
        return (k * (int64_t)clkHz) / (int64_t)servoFreq;
    }

    uint32_t clkHz = 150000000, servoFreq = 1000;
    uint32_t H = 0, minL = 0, minSpacing = 0, maxSpacing = 0, setupF = 0, holdC = 0;
    int64_t  cursor = 0, window = 0, executedBase = 0;
    bool     running = false, hasPhase = false, lastWasStep = false;
    uint32_t phaseDir = 0, dirPin = 0;
    double   tNext = 0.0;
    Burst    ring[RING];
    uint32_t head = 0, tail = 0;
};
