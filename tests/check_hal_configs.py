#!/usr/bin/env python3
"""Static check of the board LinuxCNC configs (no LinuxCNC needed).

For each linuxcnc-configs/<board>/<name>.ini + HAL file:
  - every [SECTION]KEY used in the HAL exists in the INI
  - every pin used belongs to a loaded component and is a known pin
    (remora.* pins are checked against the host component sources)
  - every addf function belongs to a loaded component
  - every signal has at most one OUT pin, and no OUT pin together with IO pins
  - board config: remora.SP/encoder/input/output numbers used in the HAL
    exist in boards/<board>/config.txt

Usage: tests/check_hal_configs.py   (from the repo root or anywhere)
"""
import configparser
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Pin tables: regex -> direction (OUT, IN, IO).  Only what the configs use.
COMMON = [
    (r"joint\.\d\.motor-pos-cmd", "OUT"), (r"joint\.\d\.vel-cmd", "OUT"),
    (r"joint\.\d\.amp-enable-out", "OUT"), (r"joint\.\d\.motor-pos-fb", "IN"),
    (r"joint\.\d\.amp-fault-in", "IN"), (r"joint\.\d\.(neg|pos)-lim-sw-in", "IN"),
    (r"joint\.\d\.home-sw-in", "IN"), (r"joint\.\d\.index-enable", "IO"),
    (r"axis\.[xyzabc]\.jog-(counts)", "IN"), (r"axis\.[xyzabc]\.jog-enable", "IN"),
    (r"axis\.[xyzabc]\.jog-scale", "IN"),
    (r"motion\.motion-enabled", "OUT"), (r"motion\.digital-out-\d\d", "OUT"),
    (r"motion\.analog-out-\d\d", "OUT"), (r"motion\.(probe-input|enable)", "IN"),
    (r"spindle\.0\.(forward|reverse|on)", "OUT"), (r"spindle\.0\.speed-out-abs", "OUT"),
    (r"spindle\.0\.(revs|speed-in|at-speed)", "IN"), (r"spindle\.0\.index-enable", "IO"),
    (r"iocontrol\.0\.(user-enable-out|user-request-enable|coolant-flood|coolant-mist)", "OUT"),
    (r"iocontrol\.0\.emc-enable-in", "IN"),
    (r"halui\.program\.(pause|run|resume)", "IN"), (r"halui\.flood\.(on|off)", "IN"),
    (r"halui\.flood\.is-on", "OUT"),
]
COMP_PINS = {
    "pid": [(r"\.(command|command-deriv|feedback|enable|index-enable)", "IN"),
            (r"\.output", "OUT"),
            (r"\.(Pgain|Igain|Dgain|bias|FF0|FF1|FF2|deadband|maxoutput|maxerror)", "PARAM")],
    "scale": [(r"\.in", "IN"), (r"\.out", "OUT"), (r"\.(gain|offset)", "IN")],
    "not": [(r"\.in", "IN"), (r"\.out", "OUT")],
    "and2": [(r"\.in[01]", "IN"), (r"\.out", "OUT")],
    "toggle2nist": [(r"\.(in|is-on)", "IN"), (r"\.(on|off)", "OUT")],
    "mux4": [(r"\.(in[0-3]|sel[01])", "IN"), (r"\.out", "OUT")],
    "mux2": [(r"\.(in[01]|sel)", "IN"), (r"\.out", "OUT")],
}
COMP_FUNCS = {"pid": ".do-pid-calcs", "scale": "", "not": "", "and2": "", "toggle2nist": "", "mux4": "", "mux2": ""}


def remora_pins(src):
    """Pin/param name patterns and directions exported by a host component."""
    text = open(src).read()
    io = open(os.path.join(os.path.dirname(src), "remora_io.h")).read()
    pins = []
    for t in (text, io):
        for m in re.finditer(r"hal_(pin|param)_\w+_newf\(\s*(HAL_\w+)\s*,[^\"]*\"%s\.([^\"]+)\"", t, re.S):
            kind, d, name = m.groups()
            pat = re.sub(r"%0?(\d)?d", lambda x: r"\d{%s}" % x.group(1) if x.group(1) else r"\d+", name)
            pat = pat.replace(".", r"\.")
            direction = {"HAL_IN": "IN", "HAL_OUT": "OUT", "HAL_IO": "IO", "HAL_RW": "PARAM",
                         "HAL_RO": "OUT"}[d]
            if kind == "pin" and d == "HAL_OUT":
                direction = "OUT"
            pins.append((r"remora\." + pat, direction))
    # input.NN.not is created with the same format string in a loop
    return pins


def check(board, ini_path, hal_path, comp_src, config_path):
    errors = []
    ini = configparser.ConfigParser(strict=False, interpolation=None, inline_comment_prefixes=None)
    ini.optionxform = str
    ini.read(ini_path)

    pins = list(COMMON) + remora_pins(comp_src)
    funcs = {"remora.read", "remora.write", "remora.update-freq",
             "motion-command-handler", "motion-controller", "hal_gpio.write", "hal_gpio.read"}
    signals = {}
    loaded = set()
    sp_used, enc_used, in_used, out_used = set(), set(), set(), set()

    lines = open(hal_path).read().splitlines()
    for n, raw in enumerate(lines, 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        for sec, key in re.findall(r"\[(\w+)\](\w+)", line):
            if not ini.has_option(sec, key):
                errors.append(f"{hal_path}:{n}: [{sec}]{key} not in INI")
        words = line.split()
        cmd = words[0]
        if cmd == "loadrt":
            comp = words[1]
            if comp in loaded:
                errors.append(f"{hal_path}:{n}: {comp} loaded twice (use one loadrt with all names)")
            loaded.add(comp)
            m = re.search(r"names=(\S+)", line)
            if comp == "hal_gpio":
                mo = re.search(r"outputs=(\S+)", line)
                mi = re.search(r"inputs=(\S+)", line)
                outs = mo.group(1).split(",") if mo else []
                ins = mi.group(1).split(",") if mi else []
                for g in set(outs) & set(ins):
                    errors.append(f"{hal_path}:{n}: hal_gpio {g} is both input and output")
                for g in outs:
                    pins.append((re.escape(f"hal_gpio.{g}-out"), "IN"))
                for g in ins:
                    pins.append((re.escape(f"hal_gpio.{g}-in") + "(-not)?", "OUT"))
            if comp in COMP_PINS and m:
                for name in m.group(1).split(","):
                    for pat, d in COMP_PINS[comp]:
                        pins.append((re.escape(name) + pat, d))
                    funcs.add(name + COMP_FUNCS[comp])
            continue
        if cmd == "addf":
            if words[1] not in funcs:
                errors.append(f"{hal_path}:{n}: addf {words[1]}: function not loaded")
            continue
        names = []
        if cmd == "setp":
            names = [words[1]]
        elif cmd == "net":
            sig = words[1]
            names = [w for w in words[2:] if w not in ("<=", "=>", "<=>")]
        else:
            continue
        for p in names:
            d = None
            for pat, pd in pins:
                if re.fullmatch(pat, p):
                    d = pd
                    break
            if d is None:
                errors.append(f"{hal_path}:{n}: unknown pin {p}")
                continue
            m = re.fullmatch(r"remora\.SP\.(\d+)", p)
            if m: sp_used.add(int(m.group(1)))
            m = re.fullmatch(r"remora\.encoder\.(\d+)\..*", p)
            if m: enc_used.add(int(m.group(1)))
            m = re.fullmatch(r"remora\.input\.(\d+)(\.not)?", p)
            if m: in_used.add(int(m.group(1)))
            m = re.fullmatch(r"remora\.output\.(\d+)", p)
            if m: out_used.add(int(m.group(1)))
            if cmd == "net":
                signals.setdefault(sig, []).append((p, d, n))

    for sig, members in signals.items():
        outs = [p for p, d, _ in members if d == "OUT"]
        ios = [p for p, d, _ in members if d == "IO"]
        if len(outs) > 1:
            errors.append(f"{hal_path}: signal {sig} has several writers: {outs}")
        if outs and ios:
            errors.append(f"{hal_path}: signal {sig} mixes OUT {outs} and IO {ios}")

    cfg = json.load(open(config_path))
    have_sp, have_enc, have_in, have_out = set(), set(), set(), set()
    for mod in cfg["Modules"]:
        if mod["Type"] == "PWM":
            have_sp.add(mod["SP[i]"])
        if mod["Type"] in ("QEI", "Encoder", "Soft Encoder"):
            have_enc.add(mod["Encoder[i]"])
        if mod["Type"] == "Digital Pin":
            (have_in if mod["Mode"] == "Input" else have_out).add(mod["Data Bit"])
    for what, used, have in (("SP", sp_used, have_sp), ("encoder", enc_used, have_enc),
                             ("input", in_used, have_in), ("output", out_used, have_out)):
        for i in sorted(used - have):
            errors.append(f"{hal_path}: remora {what} {i} has no module in {config_path}")
    return errors


def main():
    spi = os.path.join(ROOT, "linuxcnc-remora-spi", "remora-spi.c")
    eth = os.path.join(ROOT, "remora-eth", "remora-eth-3.0.c")
    boards_dir = os.path.join(ROOT, "boards")
    # (config folder, INI/HAL name, host component, board config)
    configs = [("RP23-SV-P", "rp23-sv-p", spi, os.path.join(boards_dir, "RP23-SV-P", "config.txt")),
               ("RP23-ST-P", "rp23-st-p", spi, os.path.join(boards_dir, "RP23-ST-P", "config.txt")),
               ("RP23-PP2-E", "rp23-pp2-e", eth, os.path.join(boards_dir, "RP23-PP2-E", "config.txt")),
               # machine configs carry their own board config
               ("avid-gantry-pp2e", "avid-gantry", eth, None)]
    errors = []
    for board, name, src, cfg in configs:
        d = os.path.join(ROOT, "linuxcnc-configs", board)
        e = check(board, os.path.join(d, name + ".ini"), os.path.join(d, name + ".hal"), src,
                  cfg or os.path.join(d, "pp2e-config.txt"))
        print(f"{board}: {'OK' if not e else str(len(e)) + ' problem(s)'}")
        errors += e
    for e in errors:
        print("  " + e)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
