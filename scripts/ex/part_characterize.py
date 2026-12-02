"""
Characterize a chip and write a part library record for it

Plug a chip the part library doesn't know across the middle of the board,
fill in the block below from its datasheet, and run this. It reads the
chip's protection diodes (unpowered), then powers it and steps the inputs
you listed through every combination while it reads the outputs, and
writes what it saw to /partdb/<ID>.yaml in the same format the built in
library is written in.

That file is what goes in the firmware. Send it in (docs.jumperless.org,
Parts, "Adding a Part to the Database") and it gets checked and added.

Nothing else should be wired to the chip's rows. The chip gets powered
through the current sense, at 5V and then at 3.3V.

V5 only.
"""

# ---- from the datasheet ----------------------------------------------------

ID = "7486"                 # what it's called, up to 15 letters/numbers/_/-
DESC = "Quad 2-input XOR gate"
PART_CLASS = "LOGIC"        # LOGIC ANALOG DISCRETE TRANSISTOR DISPLAY MODULE
SUBCLASS = "s7400"          # LOGIC: s7400 s4000 other   ANALOG: opamp clock audio power other
PACKAGE = "dip14"
ALIASES = ["74HC86", "74LS86"]   # other names for the same pinout, or []

# every pin, pin 1 first. The supply pins have to be called VCC (or VDD, V+)
# and GND (or VSS, V-) so it knows where to feed it
PINS = ["1A", "1B", "1Y", "2A", "2B", "2Y", "GND",
        "3Y", "3A", "3B", "4Y", "4A", "4B", "VCC"]

INPUTS = [1, 2, 4, 5, 9, 10]    # pin numbers to drive, 7 at most (one GPIO each)
OUTPUTS = [3, 6, 8]             # pin numbers to read

# None tries every combination of INPUTS. For a part with a clock or a
# latch, list the steps yourself, in order, as {pin: level} (a pin you
# leave out of a step keeps its last level, the first step sets them all):
# STEPS = [{13: 0, 10: 0, 11: 0, 12: 0, 14: 0}, {12: 1}, {12: 0, 10: 1}]
STEPS = None

# ---- where it is -----------------------------------------------------------

PIN1_ROW = 35               # the row pin 1 is in (top half = chip turned around)

AUTHOR = ""                 # your name, it goes in the file's source line

# ---------------------------------------------------------------------------

GND_NAMES = ("GND", "VSS", "V-", "AGND", "VSSA")
VCC_NAMES = ("VCC", "VDD", "V+", "VIN", "5V", "3V3", "VS", "VDDA")


def chip_geometry(pin1_row, n_pins):
    """(base_row, width, rotated) for a DIP whose pin 1 is in pin1_row."""
    width = n_pins // 2
    if pin1_row >= 31:
        return pin1_row, width, False
    return pin1_row + 30 - (width - 1), width, True


def pin_row(base_row, n_pins, rotated, pin):
    """The row a pin is in (the firmware's own geometry, partsChipPinRow)."""
    half = n_pins // 2
    pos = ((pin - 1 + half) % n_pins) + 1 if rotated else pin
    if pos <= half:
        return base_row + (pos - 1)
    return (base_row - 30) + (n_pins - pos)


def rail_pins(pins):
    """(gnd_pin, vcc_pin), 1-based, from the pin names. None if not named."""
    gnd = vcc = None
    for i, name in enumerate(pins):
        up = name.upper()
        if up in GND_NAMES and gnd is None:
            gnd = i + 1
        if up in VCC_NAMES and vcc is None:
            vcc = i + 1
    return gnd, vcc


def gray_steps(n_inputs):
    """Every input combination, one input changing per step."""
    return [i ^ (i >> 1) for i in range(1 << n_inputs)]


def explicit_steps(in_pins, steps):
    """[{pin: level}, ...] -> step ints (bit i = the level on in_pins[i])."""
    cur = {}
    out = []
    for k, st in enumerate(steps):
        for pin in st:
            if pin not in in_pins:
                raise ValueError("step %d drives pin %d, which isn't in INPUTS" % (k, pin))
        cur.update(st)
        if k == 0 and len(cur) != len(in_pins):
            raise ValueError("the first step has to set every pin in INPUTS")
        out.append(sum((cur[p] & 1) << i for i, p in enumerate(in_pins)))
    return out


def fp_in_pin_order(fp, rotated):
    """part_fingerprint reads round the chip from base_row. Turned around,
    pin 1 is half way along that string."""
    if not rotated:
        return fp
    half = len(fp) // 2
    return fp[half:] + fp[:half]


def vec_lines(in_pins, out_pins, steps, outputs, undefined):
    """The vec: lines for a run. An input is written when it changes, an
    output when it read a clean level."""
    lines = []
    for s, bits in enumerate(steps):
        ins = []
        for i, pin in enumerate(in_pins):
            lvl = (bits >> i) & 1
            if s == 0 or lvl != ((steps[s - 1] >> i) & 1):
                ins.append("%d=%d" % (pin, lvl))
        outs = []
        for o, pin in enumerate(out_pins):
            if (undefined[s] >> o) & 1:
                continue
            outs.append("%d=%d" % (pin, (outputs[s] >> o) & 1))
        lines.append((" ".join(ins) + " -> " + " ".join(outs)).strip())
    return lines


def record_text(cfg, fingerprint, vec, vec_supply, notes):
    """The whole file, as text. cfg is a dict of the settings above."""
    out = []
    author = cfg.get("author") or "a Jumperless user"
    out.append("# source: measured on a Jumperless V5 by %s with part_characterize.py;" % author)
    out.append("#         pin names from the datasheet")
    for n in notes:
        out.append("# " + n)
    out.append("")
    out.append("class: " + cfg["part_class"])
    out.append("subclass: " + cfg["subclass"])
    out.append("")
    out.append("- id: " + cfg["id"])
    out.append("  desc: " + cfg["desc"])
    out.append("  package: " + cfg["package"])
    if cfg.get("aliases"):
        out.append("  aliases: [" + ", ".join(cfg["aliases"]) + "]")
    # the library expects a DIP's supply on the corners (GND on the last pin
    # of the first side, VCC on the last pin). A chip that has it somewhere
    # else (the 7490) has to say so, or the record is refused
    n = len(cfg["pins"])
    gnd_pin, vcc_pin = rail_pins(cfg["pins"])
    if gnd_pin and vcc_pin and (gnd_pin, vcc_pin) != (n // 2, n):
        out.append("  power: %s@%d %s@%d" % (cfg["pins"][vcc_pin - 1], vcc_pin,
                                            cfg["pins"][gnd_pin - 1], gnd_pin))
    out.append("  pins: [" + ", ".join(cfg["pins"]) + "]")
    if fingerprint:
        out.append("  fingerprint: " + fingerprint)
    if vec:
        out.append("  vec_supply: " + vec_supply)
        for line in vec:
            out.append("  vec: " + line)
    return "\n".join(out) + "\n"


def token(line, key):
    """value of key=... in one of the firmware's space separated lines"""
    for t in line.split():
        if t.startswith(key + "="):
            return t[len(key) + 1:]
    return ""


def characterize(cfg):
    """Measure the chip described by cfg and return the record text."""
    pins = cfg["pins"]
    n = len(pins)
    if not cfg["package"].startswith("dip") or int(cfg["package"][3:]) != n:
        raise ValueError("PINS has %d names, PACKAGE says %s" % (n, cfg["package"]))
    gnd_pin, vcc_pin = rail_pins(pins)
    if gnd_pin is None or vcc_pin is None:
        raise ValueError("PINS needs a GND and a VCC so it knows where to power it")
    base, width, rotated = chip_geometry(cfg["pin1_row"], n)
    gnd_row = pin_row(base, n, rotated, gnd_pin)
    vcc_row = pin_row(base, n, rotated, vcc_pin)
    notes = []
    print("%s: pin 1 on row %d, GND on row %d, VCC on row %d%s"
          % (cfg["id"], cfg["pin1_row"], gnd_row, vcc_row,
             " (turned around)" if rotated else ""))

    known = partdb_find(cfg["id"])
    if known is not None:
        print("the library already has %s (%s), writing the file anyway"
              % (known["id"], known["desc"]))

    print("reading the protection diodes...")
    fp_line = part_fingerprint(base, width, gnd_row, vcc_row)
    fingerprint = ""
    if token(fp_line, "status") == "0":
        fingerprint = fp_in_pin_order(token(fp_line, "fp"), rotated)
        if "x" in fingerprint:
            # a pin it couldn't probe is "don't care" in a record
            fingerprint = fingerprint.replace("x", "?")
        print("  fingerprint " + fingerprint)
    else:
        print("  no fingerprint (" + fp_line + ")")
        notes.append("no fingerprint: " + fp_line)

    in_pins = cfg.get("inputs") or []
    out_pins = cfg.get("outputs") or []
    vec = []
    vec_supply = "either"
    if out_pins:
        if cfg.get("steps"):
            steps = explicit_steps(in_pins, cfg["steps"])
        else:
            steps = gray_steps(len(in_pins))
        if len(steps) > 64:
            raise ValueError("%d steps, the most one run takes is 64" % len(steps))
        runs = {}
        for supply in (5, 3.3):
            print("powering it at %sV, %d steps..." % (supply, len(steps)))
            r = part_run_vectors(base, width, gnd_row, vcc_row, in_pins,
                                 out_pins, steps, supply, rotated)
            if r["status"] != 0:
                print("  didn't run (status %d, the reason is on the main serial port)"
                      % r["status"])
                continue
            if any(r["undefined"]):
                print("  some outputs sat between a high and a low")
            runs[supply] = r
            notes.append("icc %.1f mA at %sV" % (r["icc_mA"], supply))

        def clean(r):
            return r is not None and not any(r["undefined"])

        r5, r3 = runs.get(5), runs.get(3.3)
        pick = None
        if clean(r5) and clean(r3) and r5["outputs"] == r3["outputs"]:
            vec_supply, pick = "either", r5
        elif clean(r5) and clean(r3):
            # they disagree: a chip with clamps to its supply (B or V in the
            # fingerprint) is CMOS and can't hear 3.3V inputs at 5V
            cmos = "B" in fingerprint or "V" in fingerprint
            vec_supply, pick = ("3v3", r3) if cmos else ("5v", r5)
            notes.append("the 5V and 3.3V runs disagreed, kept the %s one" % vec_supply)
        elif clean(r3):
            vec_supply, pick = "3v3", r3
        elif clean(r5):
            vec_supply, pick = "5v", r5
        elif r5 is not None or r3 is not None:
            vec_supply, pick = ("5v", r5) if r5 is not None else ("3v3", r3)
            notes.append("outputs that read between levels are left out of their step")
        if pick is None:
            print("no vectors: neither run finished")
            notes.append("no vectors: neither supply run finished")
        else:
            vec = vec_lines(in_pins, out_pins, steps, pick["outputs"], pick["undefined"])
            if len(set(pick["outputs"])) == 1:
                print("  the outputs never changed, check INPUTS and OUTPUTS")
                notes.append("the outputs never changed across the steps")
    return record_text(cfg, fingerprint, vec, vec_supply, notes)


def main():
    cfg = {
        "id": ID, "desc": DESC, "part_class": PART_CLASS, "subclass": SUBCLASS,
        "package": PACKAGE, "aliases": ALIASES, "pins": PINS, "inputs": INPUTS,
        "outputs": OUTPUTS, "steps": STEPS, "pin1_row": PIN1_ROW, "author": AUTHOR,
    }
    text = characterize(cfg)
    path = "/partdb/" + ID + ".yaml"
    try:
        import os
        os.mkdir("/partdb")
    except (OSError, AttributeError):
        pass   # it's already there
    with open(path, "w") as f:
        f.write(text)
    print()
    print(text)
    print("saved to " + path)


if __name__ == "__main__":
    main()
