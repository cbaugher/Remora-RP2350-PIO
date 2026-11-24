// Drives StepTimeline through motion profiles and prints its command stream
// plus its own predictions, for tests/sim_stepgen_pio.py to execute on the
// assembled PIO program and compare.
//
// Output lines:
//   CMD a c b        one command (words in push order)
//   Q now count      planner's executed() at SM cycle 'now'
//   PROFILE name f0 f1 ...   the per-period frequency commands (info)
#include <cstdio>
#include <vector>
#include "step_timeline.h"

static const uint32_t CLK = 150000000, SERVO = 1000;
static const uint32_t H = 375 - 2;          // 2.5 us step
static const uint32_t SETUP = 750;          // 5 us dir setup / hold

static void run(const char* name, const std::vector<int32_t>& freqs)
{
    StepTimeline t;
    t.configure(CLK, SERVO, H, SETUP);
    printf("PROFILE %s\n", name);
    StepTimeline::Command c = t.start();
    printf("CMD %u %u %u\n", c.a, c.c, c.f);
    int64_t T = CLK / SERVO;
    int k = 0;
    for (int32_t f : freqs) {
        if (!t.plan(f, c)) { printf("ERROR ring full\n"); return; }
        printf("CMD %u %u %u\n", c.a, c.c, c.f);
        // Query executed() at the time this tick would run (k*T) and mid-period
        for (int64_t q : { (int64_t)k * T, (int64_t)k * T + T / 3, (int64_t)k * T + 2 * T / 3 }) {
            printf("Q %lld %lld\n", (long long)q, (long long)t.executed(q));
        }
        k++;
    }
    printf("END %lld\n", (long long)t.cursorCycles());
}

int main()
{
    std::vector<int32_t> v;
    // Constant rates
    for (int32_t f : { 300, 1500, 3500, 10500, 50500, 150000, 198000 }) {
        v.assign(40, f);
        char n[32]; snprintf(n, sizeof n, "const_%d", f);
        run(n, v);
    }
    // Ramp up and down, through a reversal
    v.clear();
    for (int i = 0; i <= 60; i++) v.push_back(i * 1000);
    for (int i = 60; i >= -20; i--) v.push_back(i * 1000);
    for (int i = -20; i <= 0; i++) v.push_back(i * 1000);
    for (int i = 0; i < 5; i++) v.push_back(0);
    run("ramp_reverse", v);
    // Slow reversal near zero
    v.clear();
    for (int i = 0; i < 10; i++) v.push_back(2000);
    for (int i = 0; i < 10; i++) v.push_back(-2000);
    run("slow_reverse", v);
    // Over the maximum rate
    v.assign(20, 400000);
    run("over_max", v);
    return 0;
}
