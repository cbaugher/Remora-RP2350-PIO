#!/usr/bin/env python3
"""
Cycle-level check of the assembled stepgen.pio against the timing that
Hardware_Stepgen assumes (STEP high = H+2, low = L+3, period = L+H+5,
DIR->STEP = L+6, dir hold before a reversal).

Usage: tests/sim_stepgen_pio.py <build dir>/stepgen.pio.h
Implements only the instructions the program uses: PULL (block), OUT
(pins/x), JMP (always, !x, x--, y--), MOV (y <- osr/isr), side-set 1 opt.
"""
import re
import sys

src = open(sys.argv[1]).read()
prog = [int(x, 16) for x in re.findall(r"0x([0-9a-f]{4}), //\s+\d+:", src)]
wrap_target = int(re.search(r"#define stepgen_wrap_target (\d+)", src).group(1))
wrap = int(re.search(r"#define stepgen_wrap (\d+)", src).group(1))

CLK = 150_000_000


def run(cmds, H, max_cycles=2_000_000):
    """Run the program with the TX FIFO preloaded with cmds; ISR = H.
    Returns a list of (cycle, step, dir) after each instruction."""
    fifo = list(cmds)
    pc, x, y, osr, isr = 0, 0, 0, 0, H
    osr_count = 32
    step = dirp = 0
    trace = []
    cyc = 0
    while cyc < max_cycles:
        ins = prog[pc]
        op = ins >> 13
        delay_side = (ins >> 8) & 0x1F
        # side-set 1 opt: bit 4 = enable, bit 3 = value, bits 2:0 delay
        if delay_side & 0x10:
            step = (delay_side >> 3) & 1
        nxt = pc + 1
        if op == 0b100:                       # PULL
            if not fifo:
                break                          # stalled: done
            osr, osr_count = fifo.pop(0), 0
        elif op == 0b011:                     # OUT
            dest, n = (ins >> 5) & 7, ins & 0x1F or 32
            val = osr & ((1 << n) - 1)
            osr >>= n
            osr_count += n
            if dest == 0:
                dirp = val & 1
            elif dest == 1:
                x = val
            else:
                raise ValueError("OUT dest %d" % dest)
        elif op == 0b000:                     # JMP
            cond, addr = (ins >> 5) & 7, ins & 0x1F
            take = False
            if cond == 0:
                take = True
            elif cond == 1:
                take = x == 0
            elif cond == 2:
                take = x != 0
                x = (x - 1) & 0xFFFFFFFF
            elif cond == 4:
                take = y != 0
                y = (y - 1) & 0xFFFFFFFF
            else:
                raise ValueError("JMP cond %d" % cond)
            if take:
                nxt = addr
        elif op == 0b101:                     # MOV
            dest, srcsel = (ins >> 5) & 7, ins & 7
            val = {7: osr, 6: isr}[srcsel]
            if dest == 2:
                y = val
            else:
                raise ValueError("MOV dest %d" % dest)
        else:
            raise ValueError("op %d" % op)
        if pc == wrap and nxt == pc + 1:
            nxt = wrap_target
        trace.append((cyc, step, dirp))
        pc = nxt
        cyc += 1
    return trace


def step_edges(trace):
    """(rises, falls): cycles where STEP went high / low."""
    rises, falls, prev = [], [], 0
    for c, s, d in trace:
        if s != prev:
            (rises if s else falls).append(c)
            prev = s
    return rises, falls


def dir_edges(trace):
    out, prev = [], 0
    for c, s, d in trace:
        if d != prev:
            out.append((c, d))
            prev = d
    return out


def us(c):
    return c * 1e6 / CLK


def check(name, cond):
    print(("ok   " if cond else "FAIL ") + name)
    return cond


# Same arithmetic as Hardware_Stepgen for 2.5 µs step, 5 µs dir setup, 1 kHz servo
def cyc(nsv):
    return -(-CLK * nsv // 1_000_000_000)


high_cycles = cyc(2500)
H = high_cycles - 2
min_low = H
setup = cyc(5000)
dir_setup_wait = max(setup - 6, min_low)
dir_hold_wait = setup - 3
burst = CLK * 995 // (1000 * 1000)

ok = True
# 1) Burst of 50 forward steps, then a reversal burst of 3 steps
n1 = 50
L1 = max(burst // n1 - H - 5, min_low, dir_setup_wait)   # first move: setup applies
cmds = [(n1 << 1) | 1, L1,
        0 | 1, dir_hold_wait,                            # hold old DIR (forward)
        (3 << 1) | 0, max(burst // 3 - H - 5, min_low, dir_setup_wait)]
tr = run(cmds, H)
rises, falls = step_edges(tr)
dirs = dir_edges(tr)
highs = [f - r for r, f in zip(rises, falls)]
ok &= check("53 steps emitted", len(rises) == 53 and len(falls) == 53)
ok &= check("STEP high = H+2 cycles = %.3f us (want >= 2.5)" % us(highs[0]),
            all(h == H + 2 for h in highs) and us(highs[0]) >= 2.5)
periods = [b - a for a, b in zip(rises[:49], rises[1:50])]
ok &= check("period = L+H+5 = %.2f us in burst 1" % us(periods[0]),
            all(p == L1 + H + 5 for p in periods))
ok &= check("burst 1 length %.3f ms <= 1 ms" % (us(falls[49] - rises[0]) / 1000),
            falls[49] < CLK // 1000)
dir_fwd = [c for c, d in dirs if d == 1][0]
ok &= check("first DIR->STEP = %.2f us (want >= 5)" % us(rises[0] - dir_fwd),
            rises[0] - dir_fwd >= setup)
dir_rev = [c for c, d in dirs if d == 0 and c > dir_fwd][0]
ok &= check("DIR hold after last forward step = %.2f us (want >= 5)" % us(dir_rev - falls[49]),
            dir_rev - falls[49] >= setup)
ok &= check("reversal DIR->STEP = %.2f us (want >= 5)" % us(rises[50] - dir_rev),
            rises[50] - dir_rev >= setup)

# 2) Max rate: n = burst / (2H+5) steps, low >= high
nmax = burst // (min_low + H + 5)
Lm = max(burst // nmax - H - 5, min_low)
tr = run([(nmax << 1) | 1, Lm], H)
rises, falls = step_edges(tr)
lows = [r - f for f, r in zip(falls, rises[1:])]
ok &= check("max rate %d steps per 1 ms servo period = %d kHz" % (nmax, nmax), len(rises) == nmax)
ok &= check("min STEP low = %.3f us (>= high %.3f us)" % (us(min(lows)), us(H + 2)), min(lows) >= H + 2)
ok &= check("max-rate burst fits the period: %.3f ms" % (us(falls[-1]) / 1000), falls[-1] < CLK // 1000)

sys.exit(0 if ok else 1)
