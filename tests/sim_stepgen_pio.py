#!/usr/bin/env python3
"""
Executes the StepTimeline command stream on the assembled stepgen.pio,
cycle by cycle, and checks the step output and the planner's feedback.

Usage:
  g++ -std=c++17 -I Src/remora-hal/hardware_stepgen -o /tmp/stt tests/step_timeline_test.cpp
  /tmp/stt | python3 tests/sim_stepgen_pio.py <build dir>/stepgen.pio.h

Checks, per profile:
  - STEP high = 2.5 us; STEP low >= high
  - DIR hold after the last STEP fall and DIR setup before the next rise >= 5 us
  - constant rates: every step interval within 100 ns of clk/f (after the
    first period), step count matches f x time
  - the planner's executed(now) equals the steps the PIO had output by 'now'
  - the state machine never waits for a command (continuous timeline)
"""
import re
import sys

CLK = 150_000_000
T = CLK // 1000
H = 375 - 2
SETUP = 750

src = open(sys.argv[1]).read()
prog = [int(x, 16) for x in re.findall(r"0x([0-9a-f]{4}), //\s+\d+:", src)]
wrap_target = int(re.search(r"#define stepgen_wrap_target (\d+)", src).group(1))
wrap = int(re.search(r"#define stepgen_wrap (\d+)", src).group(1))


def run(words):
    """Run with the TX FIFO holding 'words'.  Returns (rises, falls, dirs, end)
    with rises as (cycle, dir) and the cycle the SM first waited for data."""
    fifo = list(words)
    pc, x, y, osr, isr = 0, 0, 0, 0, H
    step = dirp = 0
    rises, falls, dirs = [], [], []
    cyc = 0
    M = 0xFFFFFFFF
    while True:
        ins = prog[pc]
        op = ins >> 13
        ds = (ins >> 8) & 0x1F
        if ds & 0x10:
            new = (ds >> 3) & 1
            if new != step:
                (rises if new else falls).append((cyc, dirp) if new else cyc)
                step = new
        nxt = pc + 1
        if op == 0b100:                                   # PULL block
            if not fifo:
                return rises, falls, dirs, cyc
            osr = fifo.pop(0)
        elif op == 0b011:                                 # OUT
            dest, n = (ins >> 5) & 7, (ins & 0x1F) or 32
            val = osr & ((1 << n) - 1)
            osr >>= n
            if dest == 0:
                if (val & 1) != dirp:
                    dirs.append(cyc)
                dirp = val & 1
            elif dest == 1:
                x = val
            else:
                raise ValueError("OUT dest %d" % dest)
        elif op == 0b000:                                 # JMP
            cond, addr = (ins >> 5) & 7, ins & 0x1F
            if cond == 0:
                take = True
            elif cond == 1:
                take = x == 0
            elif cond == 2:
                take = x != 0
                x = (x - 1) & M
            elif cond == 4:
                take = y != 0
                y = (y - 1) & M
            else:
                raise ValueError("JMP cond %d" % cond)
            if take:
                nxt = addr
        elif op == 0b101:                                 # MOV
            dest, s = (ins >> 5) & 7, ins & 7
            val = {1: x, 2: y, 6: isr, 7: osr}[s]
            if dest == 1:
                x = val
            elif dest == 2:
                y = val
            elif dest == 7:
                osr = val
            else:
                raise ValueError("MOV dest %d" % dest)
        else:
            raise ValueError("op %d" % op)
        if pc == wrap and nxt == pc + 1:
            nxt = wrap_target
        pc = nxt
        cyc += 1


def us(c):
    return c / 150.0


profiles = []
cur = None
for line in sys.stdin:
    p = line.split()
    if not p:
        continue
    if p[0] == "PROFILE":
        cur = {"name": p[1], "words": [], "q": []}
        profiles.append(cur)
    elif p[0] == "CMD":
        cur["words"] += [int(p[1]), int(p[2]), int(p[3])]
    elif p[0] == "Q":
        cur["q"].append((int(p[1]), int(p[2])))
    elif p[0] == "END":
        cur["end"] = int(p[1])
    elif p[0] == "ERROR":
        print("FAIL planner:", line.strip())
        sys.exit(1)

ok = True


def check(name, cond, detail=""):
    global ok
    if not cond:
        ok = False
    print(("ok   " if cond else "FAIL ") + name + ("  " + detail if detail else ""))


for pr in profiles:
    name = pr["name"]
    rises, falls, dirs, end = run(pr["words"])
    print("--", name, "%d steps" % len(rises))
    r = [c for c, d in rises]

    # Continuous timeline: the SM consumed the stream and finished where the
    # planner says (it never stalled in between — it only waits at the end).
    check("timeline ends at planner cursor", end == pr["end"], "sim %d, planner %d" % (end, pr["end"]))

    if r:
        highs = [f - a for a, f in zip(r, falls)]
        check("STEP high 2.5 us", min(highs) == H + 2 and max(highs) == H + 2,
              "%.3f-%.3f us" % (us(min(highs)), us(max(highs))))
        lows = [b - f for f, b in zip(falls, r[1:])]
        if lows:
            check("STEP low >= high", min(lows) >= H + 2, "min %.3f us" % us(min(lows)))

    for dc in dirs:
        before = [f for f in falls if f < dc]
        after = [a for a in r if a > dc]
        if before:
            check("DIR hold >= 5 us", dc - before[-1] >= SETUP, "%.2f us" % us(dc - before[-1]))
        if after:
            check("DIR setup >= 5 us", after[0] - dc >= SETUP, "%.2f us" % us(after[0] - dc))

    m = re.match(r"const_(\d+)", name)
    if m:
        f = int(m.group(1))
        ideal = CLK / f
        steady = [c for c in r if c >= 2 * T]           # after the first period
        iv = [b - a for a, b in zip(steady, steady[1:])]
        if iv:
            dev = max(abs(i - ideal) for i in iv)
            check("interval within 100 ns of ideal", dev <= 15,
                  "ideal %.2f us, min %.3f max %.3f, max dev %.0f ns" %
                  (us(ideal), us(min(iv)), us(max(iv)), dev / 0.15))
        expect = f * 40 / 1000
        check("step count ~ f x time", abs(len(r) - expect) <= 2, "%d vs %.0f" % (len(r), expect))

    if name == "over_max":
        iv = [b - a for a, b in zip(r, r[1:])]
        check("over max: spacing >= 2 x step length", min(iv) >= 2 * (H + 2), "min %.3f us" % us(min(iv)))

    bad = 0
    for q, cnt in pr["q"]:
        sim = sum(1 if d else -1 for c, d in rises if c <= q)
        if sim != cnt:
            bad += 1
            if bad <= 3:
                print("     at %d: planner %d, PIO %d" % (q, cnt, sim))
    check("feedback = steps output (%d samples)" % len(pr["q"]), bad == 0)

sys.exit(0 if ok else 1)
