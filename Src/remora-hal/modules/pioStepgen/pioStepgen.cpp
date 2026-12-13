#include "pioStepgen.h"
#include "../../../remora-core/modules/moduleConfig.h"

using namespace ModuleConfig;

std::shared_ptr<Module> PioStepgen::create(const JsonObject& config, Remora* instance)
{
    printf("%s\n", strOr(config["Comment"], "PIO Stepgen"));

    int joint = config["Joint Number"] | -1;
    if (!slotOk("PIO Stepgen", "Joint Number", joint, Config::joints)) {
        return nullptr;
    }
    const char* step   = strOr(config["Step Pin"], "");
    const char* dir    = strOr(config["Direction Pin"], "");
    const char* enable = strOr(config["Enable Pin"], "");
    float stepUs  = config["Step Length us"] | 2.5f;
    float setupUs = config["Dir Setup us"] | 5.0f;
    bool invStep  = isTrue(config["Step Invert"]);
    bool invDir   = isTrue(config["Dir Invert"]);
    uint32_t servoFreq = config["ThreadFreq"] | 0;

    if (strncmp(step, "GP", 2) || strncmp(dir, "GP", 2)) {
        printf("Error: PIO Stepgen needs \"Step Pin\" and \"Direction Pin\" (e.g. \"GP46\"). Module not created.\n");
        return nullptr;
    }
    if (!(stepUs >= 0.1f && stepUs <= 1000.0f) || !(setupUs >= 0.0f && setupUs <= 1000.0f)) {
        printf("Error: PIO Stepgen \"Step Length us\" must be 0.1-1000 and \"Dir Setup us\" 0-1000. Module not created.\n");
        return nullptr;
    }
    if (servoFreq == 0) {
        printf("Error: PIO Stepgen must run in the Servo thread. Module not created.\n");
        return nullptr;
    }

    printf("Creating PIO Stepgen: joint %d, STEP %s, DIR %s, step %.2f us, dir setup %.2f us\n",
           joint, step, dir, (double)stepUs, (double)setupUs);

    auto sg = std::make_shared<PioStepgen>(joint, step, dir, enable,
                                           (uint32_t)(stepUs * 1000.0f + 0.5f),
                                           (uint32_t)(setupUs * 1000.0f + 0.5f),
                                           servoFreq, invStep, invDir,
                                           instance->getRxData()->jointFreqCmd[joint],
                                           instance->getTxData()->jointFeedback[joint],
                                           instance->getRxData()->jointEnable,
                                           instance->getOutputsSafe());
    if (!sg->ok()) {
        printf("Error: no PIO state machine for joint %d — use a software \"Stepgen\" in the Base thread.\n", joint);
        return nullptr;
    }
    return sg;
}

PioStepgen::PioStepgen(int joint, const char* step, const char* dir, const char* enable,
                       uint32_t stepLengthNs, uint32_t dirSetupNs, uint32_t _servoFreq,
                       bool invertStep, bool invertDir,
                       volatile int32_t& freqCmd, volatile int32_t& feedback,
                       volatile uint8_t& jointEnable, volatile bool* safe) :
    hw(std::make_unique<Hardware_Stepgen>(atoi(step + 2), atoi(dir + 2), stepLengthNs,
                                          dirSetupNs, _servoFreq, invertStep, invertDir)),
    enablePin(enable, OUTPUT),
    ptrFrequencyCommand(&freqCmd),
    ptrFeedback(&feedback),
    ptrJointEnable(&jointEnable),
    ptrSafe(safe),
    mask((uint8_t)(1u << joint)),
    wasEnabled(false)
{
    (void)_servoFreq;
    enablePin.set(true);    // driver disabled (active-low enable, as the software Stepgen)
}

void PioStepgen::update()
{
    bool enabled = !(ptrSafe && *ptrSafe) && ((*ptrJointEnable & mask) != 0);

    if (!enabled)
    {
        if (wasEnabled) {
            hw->stop();         // halt now; unsent steps are not counted
        }
        wasEnabled = false;
        enablePin.set(true);
    }
    else
    {
        wasEnabled = true;
        enablePin.set(false);
        // Commands above the max rate are limited by the timeline; the
        // feedback then shows the shortfall to LinuxCNC.
        hw->run(*ptrFrequencyCommand);
    }

    // Steps actually output (wraps at 32 bits; the host tracks the 32-bit count).
    *ptrFeedback = (int32_t)(uint32_t)(uint64_t)hw->executedSteps();
}
