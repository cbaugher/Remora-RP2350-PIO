#include "hardware_stepgen.h"
#include "hardware/clocks.h"
#include "hardware/gpio.h"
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
    // No program loaded and no state machine claimed: GPIO base can change.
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
      highWait(0), minLowWait(0), dirSetupWait(0), dirHoldWait(0),
      burstCycles(0), lastDir(-1)
{
    if (stepGpio < 0 || dirGpio < 0 || servoFreq == 0) {
        printf("Hardware_Stepgen: invalid pins or servo frequency\n");
        return;
    }

    // STEP high = H + 2 cycles  →  H = cycles(step length) - 2
    uint32_t highCycles = nsToCycles(stepLengthNs);
    if (highCycles < 4) highCycles = 4;
    highWait = highCycles - 2;

    // STEP low ≥ STEP high:  L + 3 ≥ H + 2
    minLowWait = highWait;

    // DIR setup: DIR → STEP = L + 6 cycles
    uint32_t setupCycles = nsToCycles(dirSetupNs);
    dirSetupWait = setupCycles > 6 ? setupCycles - 6 : 0;
    if (dirSetupWait < minLowWait) dirSetupWait = minLowWait;

    // DIR hold before a reversal: delay command ≈ L + 3 cycles after the
    // last falling edge (same time as the setup).
    dirHoldWait = setupCycles > 3 ? setupCycles - 3 : 0;

    // Spread each burst over 99.5% of the servo period so a burst always
    // finishes before the next one starts (servo timing jitter).
    burstCycles = (uint32_t)(((uint64_t)clock_get_hz(clk_sys) * 995u) / (1000u * servoFreq));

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
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);  // 8-word TX FIFO = 4 commands
    sm_config_set_clkdiv(&c, 1.0f);

    pio_sm_init(pio, sm, offset + stepgen_offset_start, &c);
    pio_sm_set_pins_with_mask64(pio, sm, 0, (1ull << stepGpio));   // STEP low
    loadIsr();
    pio_sm_set_enabled(pio, sm, true);

    initialised = true;
    printf("Hardware_Stepgen: PIO%u SM%d STEP GP%d DIR GP%d, step %lu cycles, "
           "dir setup %lu cycles, max %lu steps/servo period\n",
           pio_get_index(pio), sm, stepGpio, dirGpio,
           (unsigned long)(highWait + 2), (unsigned long)(dirSetupWait + 6),
           (unsigned long)maxStepsPerPeriod());
}

bool Hardware_Stepgen::claim() {
    int lo = stepGpio < dirGpio ? stepGpio : dirGpio;
    int hi = stepGpio < dirGpio ? dirGpio : stepGpio;

    for (auto& block : s_blocks) {
        uint base = blockBase(block.pio);
        bool fits = lo >= (int)base && hi <= (int)base + 31;

        if (!fits) {
#if NUM_BANK0_GPIOS > 32
            // Move an untouched block to the 16-47 window if that fits.
            if (block.offset < 0 && blockIsEmpty(block.pio) && lo >= 16 && hi <= 47) {
                pio_set_gpio_base(block.pio, 16);
                fits = true;
            }
#endif
            if (!fits) continue;
        }

        int s = pio_claim_unused_sm(block.pio, false);
        if (s < 0) continue;

        if (block.offset < 0) {
            if (!pio_can_add_program(block.pio, &stepgen_program)) {
                pio_sm_unclaim(block.pio, (uint)s);
                continue;
            }
            block.offset = (int)pio_add_program(block.pio, &stepgen_program);
        }

        pio = block.pio;
        sm = s;
        offset = (uint)block.offset;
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

uint32_t Hardware_Stepgen::maxStepsPerPeriod() const {
    uint32_t minPeriod = minLowWait + highWait + 5;
    return minPeriod ? burstCycles / minPeriod : 0;
}

bool Hardware_Stepgen::queue(int32_t steps) {
    if (!initialised) return false;
    if (steps == 0) return true;

    uint32_t n = (uint32_t)(steps < 0 ? -(int64_t)steps : steps);
    int dir = steps > 0 ? 1 : 0;
    bool reversal = (lastDir >= 0 && dir != lastDir);
    bool firstMove = (lastDir < 0);

    uint words = reversal ? 4u : 2u;
    // Joined TX FIFO holds 8 words.
    if (8u - pio_sm_get_tx_fifo_level(pio, (uint)sm) < words) {
        return false;
    }

    if (reversal) {
        // Hold the old DIR for the dir-setup time after the last step.
        pio_sm_put(pio, (uint)sm, (uint32_t)lastDir);    // N = 0, old DIR
        pio_sm_put(pio, (uint)sm, dirHoldWait);
    }

    // Spread n steps over the burst: period P = burstCycles / n,
    // L = P - H - 5 (see stepgen.pio).
    uint32_t period = burstCycles / n;
    uint32_t low = period > highWait + 5 ? period - highWait - 5 : 0;
    if (low < minLowWait) low = minLowWait;
    if ((reversal || firstMove) && low < dirSetupWait) low = dirSetupWait;

    pio_sm_put(pio, (uint)sm, (n << 1) | (uint32_t)dir);
    pio_sm_put(pio, (uint)sm, low);
    lastDir = dir;
    return true;
}

void Hardware_Stepgen::stop() {
    if (!initialised) return;
    pio_sm_set_enabled(pio, (uint)sm, false);
    pio_sm_clear_fifos(pio, (uint)sm);
    pio_sm_restart(pio, (uint)sm);
    pio_sm_set_pins_with_mask64(pio, (uint)sm, 0, (1ull << stepGpio));  // STEP low
    pio_sm_exec(pio, (uint)sm, pio_encode_jmp(offset + stepgen_offset_start));
    loadIsr();
    pio_sm_set_enabled(pio, (uint)sm, true);
    lastDir = -1;
}
