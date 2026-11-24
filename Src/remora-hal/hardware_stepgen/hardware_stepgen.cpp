#include "hardware_stepgen.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include <cstdio>
#include <cstdlib>

#include "stepgen.pio.h"

namespace {

struct StepgenPioBlock {
    PIO  pio;
    int  offset;        // -1 = program not loaded in this block
};

#ifdef ETH_CTRL
StepgenPioBlock s_blocks[] = { { pio0, -1 }, { pio2, -1 }, { pio1, -1 } };
#else
// PIO0 runs the SPI slave on SPI builds.
StepgenPioBlock s_blocks[] = { { pio2, -1 }, { pio1, -1 } };
#endif

// GPIO window of a block (0 or 16).  RP2350A has only GPIO0-29 → always 0.
uint blockBase(PIO pio) {
#if NUM_BANK0_GPIOS > 32
    return pio_get_gpio_base(pio);
#else
    (void)pio;
    return 0;
#endif
}

bool blockIsEmpty(PIO pio) {
    for (uint i = 0; i < NUM_PIO_STATE_MACHINES; i++) {
        if (pio_sm_is_claimed(pio, i)) return false;
    }
    return true;
}

uint32_t nsToCycles(uint32_t ns) {
    return (uint32_t)(((uint64_t)clock_get_hz(clk_sys) * ns + 999999999u) / 1000000000u);
}

} // namespace

Hardware_Stepgen::Hardware_Stepgen(int stepGpio_, int dirGpio_, uint32_t stepLengthNs,
                                   uint32_t dirSetupNs, uint32_t servoFreq,
                                   bool invertStep, bool invertDir)
    : pio(nullptr), sm(-1), offset(0),
      stepGpio(stepGpio_), dirGpio(dirGpio_), initialised(false),
      highWait(0), cyclesPerUs(0), startUs(0), overruns(0)
{
    if (stepGpio < 0 || dirGpio < 0 || servoFreq == 0) {
        printf("Hardware_Stepgen: invalid pins or servo frequency\n");
        return;
    }

    uint32_t clk = clock_get_hz(clk_sys);
    if (clk % 1000000u != 0) {
        printf("Hardware_Stepgen: clk_sys %lu Hz is not a whole number of MHz\n", (unsigned long)clk);
        return;
    }
    cyclesPerUs = clk / 1000000u;

    // STEP high = H + 2 cycles  →  H = cycles(step length) - 2
    uint32_t highCycles = nsToCycles(stepLengthNs);
    if (highCycles < 4) highCycles = 4;
    highWait = highCycles - 2;

    timeline.configure(clk, servoFreq, highWait, nsToCycles(dirSetupNs));

    if (!claim()) {
        printf("Hardware_Stepgen: no free PIO state machine for STEP GP%d / DIR GP%d\n",
               stepGpio, dirGpio);
        return;
    }

    pio_gpio_init(pio, stepGpio);
    pio_gpio_init(pio, dirGpio);
    gpio_set_outover(stepGpio, invertStep ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
    gpio_set_outover(dirGpio,  invertDir  ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
    pio_sm_set_consecutive_pindirs(pio, sm, stepGpio, 1, true);
    pio_sm_set_consecutive_pindirs(pio, sm, dirGpio, 1, true);

    pio_sm_config c = stepgen_program_get_default_config(offset);
    sm_config_set_sideset_pins(&c, stepGpio);
    sm_config_set_out_pins(&c, dirGpio, 1);
    sm_config_set_out_shift(&c, true, false, 32);   // shift right: bit 0 first, no autopull
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);  // 8-word TX FIFO
    sm_config_set_clkdiv(&c, 1.0f);

    pio_sm_init(pio, sm, offset + stepgen_offset_start, &c);   // leaves the SM disabled
    pio_sm_set_pins_with_mask64(pio, sm, 0, (1ull << stepGpio) | (1ull << dirGpio));
    loadIsr();

    initialised = true;
    printf("Hardware_Stepgen: PIO%u SM%d STEP GP%d DIR GP%d, step %lu cycles, max %lu steps/s\n",
           pio_get_index(pio), sm, stepGpio, dirGpio,
           (unsigned long)(highWait + 2), (unsigned long)timeline.maxRate());
}

bool Hardware_Stepgen::claim() {
    int lo = stepGpio < dirGpio ? stepGpio : dirGpio;
    int hi = stepGpio < dirGpio ? dirGpio : stepGpio;

    for (auto& block : s_blocks) {
        // Read the block's real window: another module may have set it.
        uint base = blockBase(block.pio);
        bool fits = lo >= (int)base && hi <= (int)base + 31;

        if (!fits) {
#if NUM_BANK0_GPIOS > 32
            // Only an untouched block can move to the 16-47 window.
            if (block.offset < 0 && blockIsEmpty(block.pio) && lo >= 16 && hi <= 47 &&
                pio_set_gpio_base(block.pio, 16) == PICO_OK) {
                fits = true;
            }
#endif
            if (!fits) continue;
        }

        if (block.offset < 0 && !pio_can_add_program(block.pio, &stepgen_program)) {
            continue;
        }
        int s = pio_claim_unused_sm(block.pio, false);
        if (s < 0) continue;

        if (block.offset < 0) {
            block.offset = pio_add_program(block.pio, &stepgen_program);
            if (block.offset < 0) {
                pio_sm_unclaim(block.pio, (uint)s);
                continue;
            }
        }

        pio = block.pio;
        sm = s;
        offset = (uint)block.offset;
        if (pio != pio0) {
            printf("Hardware_Stepgen: using PIO%u — that block can no longer hold the QEI "
                   "program (list QEI modules before a 5th+ PIO Stepgen)\n", pio_get_index(pio));
        }
        return true;
    }
    return false;
}

void Hardware_Stepgen::loadIsr() {
    // ISR = H.  Executed while the SM is stopped; the program never writes ISR.
    pio_sm_put_blocking(pio, (uint)sm, highWait);
    pio_sm_exec(pio, (uint)sm, pio_encode_pull(false, true));
    pio_sm_exec(pio, (uint)sm, pio_encode_mov(pio_isr, pio_osr));
}

int64_t Hardware_Stepgen::nowCycles() const {
    return (int64_t)(time_us_64() - startUs) * cyclesPerUs;
}

bool Hardware_Stepgen::push(const StepTimeline::Command& cmd) {
    // Joined TX FIFO holds 8 words.  A running command has taken all its
    // words, so at most the next window's command (3) plus this one (3) are queued.
    if (8u - pio_sm_get_tx_fifo_level(pio, (uint)sm) < 3u) {
        return false;
    }
    pio_sm_put(pio, (uint)sm, cmd.a);
    pio_sm_put(pio, (uint)sm, cmd.c);
    pio_sm_put(pio, (uint)sm, cmd.f);
    return true;
}

void Hardware_Stepgen::run(int32_t freq) {
    if (!initialised) return;

    if (timeline.isRunning()) {
        // TXSTALL: the SM found the FIFO empty, i.e. the servo thread fell a
        // whole period behind.  Everything queued has been output; restart.
        uint32_t stallBit = 1u << (PIO_FDEBUG_TXSTALL_LSB + (uint)sm);
        if (pio->fdebug & stallBit) {
            overruns++;
            haltAndPark();
            timeline.reset(timeline.queuedTotal());
        }
    }

    if (!timeline.isRunning()) {
        // Pre-roll with the SM halted so all three words are in place, then
        // start it: timeline cycle 0 = now.
        StepTimeline::Command pre = timeline.start();
        push(pre);
        uint32_t irq = save_and_disable_interrupts();
        startUs = time_us_64();
        pio_sm_set_enabled(pio, (uint)sm, true);
        restore_interrupts(irq);
        pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + (uint)sm);
    }

    StepTimeline::Command cmd;
    if (!timeline.plan(freq, cmd) || !push(cmd)) {
        // Cannot happen with one command per period; if it does, the SM runs
        // dry and the stall check above restarts cleanly next period.
        overruns++;
    }
}

int64_t Hardware_Stepgen::executedSteps() {
    if (!initialised || !timeline.isRunning()) {
        return timeline.queuedTotal();      // halted: base count only
    }
    return timeline.executed(nowCycles());
}

void Hardware_Stepgen::haltAndPark() {
    pio_sm_set_enabled(pio, (uint)sm, false);
    pio_sm_clear_fifos(pio, (uint)sm);
    pio_sm_restart(pio, (uint)sm);
    pio_sm_set_pins_with_mask64(pio, (uint)sm, 0, (1ull << stepGpio));  // STEP low
    pio_sm_exec(pio, (uint)sm, pio_encode_jmp(offset + stepgen_offset_start));
    loadIsr();
}

void Hardware_Stepgen::stop() {
    if (!initialised || !timeline.isRunning()) return;

    // Halt first, then count up to the halt instant: steps queued but not
    // yet output are dropped from the feedback.
    uint32_t irq = save_and_disable_interrupts();
    pio_sm_set_enabled(pio, (uint)sm, false);
    int64_t haltCycles = nowCycles();
    restore_interrupts(irq);

    int64_t done = timeline.executed(haltCycles);
    haltAndPark();
    timeline.reset(done);
}
