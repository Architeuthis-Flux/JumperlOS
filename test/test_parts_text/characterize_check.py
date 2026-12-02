#!/usr/bin/env python3
"""Host check for scripts/ex/part_characterize.py - the script that writes a
part library record from measurements. No board needed: the two firmware
calls it makes are stood in for by a simulated chip built from the library's
own record, so the question it answers is the acceptance one:

    characterize a chip the library already knows, and the file that comes
    out must pass scripts/generate_partdb.py --check's parser unmodified and
    say what the library's own record says.

    python3 test/test_parts_text/characterize_check.py
"""
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(REPO / "scripts"))
import generate_partdb as g  # noqa: E402

g.warn = lambda msg: None
SRC = (REPO / "scripts/ex/part_characterize.py").read_text()


def library(pid):
    for fname in g.SOURCE_FILES:
        for rec in g.parse_file(g.DATA_DIR / fname):
            if rec["id"] == pid:
                return g.process_record(rec)
    raise KeyError(pid)


def nand7400(levels):
    """pin -> level for a 7400's three gates under test."""
    out = {}
    for a, b, y in ((1, 2, 3), (4, 5, 6), (9, 10, 8)):
        out[y] = 0 if (levels[a] and levels[b]) else 1
    return out


def run(pin1_row, measured_fp, cmos):
    """Run the script's characterize() against a simulated 7400."""
    ns = {"__name__": "part_characterize"}
    exec(compile(SRC, "part_characterize.py", "exec"), ns)
    calls = {}

    def partdb_find(name):
        return None

    def part_fingerprint(base, width, gnd, vdd):
        calls["fp"] = (base, width, gnd, vdd)
        return "status=0 gnd=%d vdd=%d n=14 probed=12 fp=%s match= pins=" % (
            gnd, vdd, measured_fp)

    def part_run_vectors(base, width, gnd, vdd, in_pins, out_pins, steps,
                         supply, rotated):
        calls["vec"] = (base, width, gnd, vdd, rotated)
        outs = []
        for bits in steps:
            lv = {p: (bits >> i) & 1 for i, p in enumerate(in_pins)}
            if cmos and supply == 5:
                # a 5 V CMOS part doesn't hear 3.3 V highs: every input is low
                lv = {p: 0 for p in in_pins}
            y = nand7400(lv)
            outs.append(sum(y[p] << o for o, p in enumerate(out_pins)))
        return {"status": 0, "supply": float(supply), "icc_mA": 8.4,
                "outputs": outs, "undefined": [0] * len(steps)}

    ns.update(partdb_find=partdb_find, part_fingerprint=part_fingerprint,
              part_run_vectors=part_run_vectors, print=lambda *a: None)
    lib = library("7400")
    cfg = {"id": "7400X", "desc": lib["desc"], "part_class": "LOGIC",
           "subclass": "s7400", "package": "dip14", "aliases": ["74HC00X"],
           "pins": [p[0] for p in lib["pins"]], "inputs": [1, 2, 4, 5, 9, 10],
           "outputs": [3, 6, 8], "steps": None, "pin1_row": pin1_row,
           "author": "the host check"}
    return ns, calls, lib, ns["characterize"](cfg)


def steps_of(v):
    return [({p: (v["in_bits"][s] >> i) & 1 for i, p in enumerate(v["in_pins"])},
             {p: (v["out_bits"][s] >> i) & 1 for i, p in enumerate(v["out_pins"])
              if (v["out_care"][s] >> i) & 1})
            for s in range(len(v["in_bits"]))]


def check(text, lib, want_fp, want_supply):
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "7400X.yaml"
        path.write_text(text)
        recs = [g.process_record(r) for r in g.parse_file(path)]   # the --check parser
        g.check_files([str(path)])                                 # and the whole gate
    (r,) = recs
    assert r["pins"] == lib["pins"], "pins"
    assert r["fingerprint"] == want_fp, r["fingerprint"]
    assert r["vectors"]["supply"] == g.VEC_SUPPLY[want_supply]
    mine = steps_of(r["vectors"])
    assert len(mine) == 64 and all(o == nand7400(i) for i, o in mine)
    # the capture is exhaustive, so every step the library's own record
    # checks is in it with the same answer
    for ins, outs in steps_of(lib["vectors"]):
        assert any(i == ins and all(o[p] == v for p, v in outs.items())
                   for i, o in mine), (ins, outs)
    # and the measured fingerprint is one the library's record accepts
    for a, b in zip(lib["fingerprint"], want_fp):
        assert a == b or a == "?" or (a == "C" and b in "GVBT"), (a, b)


def main():
    import contextlib, io
    quiet = contextlib.redirect_stdout(io.StringIO())
    # the usual way up: pin 1 on row 35 -> rows 35-41 / 5-11, GND 41, VCC 5
    ns, calls, lib, text = run(35, "GGGGGG-GGGGGG-", cmos=False)
    assert calls["fp"] == (35, 7, 41, 5) and calls["vec"] == (35, 7, 41, 5, False)
    with quiet:
        check(text, lib, "GGGGGG-GGGGGG-", "either")
    # turned around: pin 1 top right on row 11 -> same rows, GND 5, VCC 41,
    # and the fingerprint read from row 35 has to be turned back to pin order
    ns, calls, lib, text = run(11, "BBBBBB-BBBBBG-", cmos=True)
    assert calls["fp"] == (35, 7, 5, 41) and calls["vec"] == (35, 7, 5, 41, True)
    with quiet:
        check(text, lib, "BBBBBG-BBBBBB-", "3v3")
    assert "disagreed" in text
    # a chip with its supply in the middle of the package (the 7490: VCC on
    # pin 5, GND on pin 10) needs a power: line or the generator refuses it
    rec = ns["record_text"]
    lib90 = library("7490")
    cfg90 = {"id": "7490X", "desc": lib90["desc"], "part_class": "LOGIC",
             "subclass": "s7400", "package": "dip14", "aliases": [],
             "pins": [p[0] for p in lib90["pins"]], "author": "the host check"}
    text90 = rec(cfg90, lib90["fingerprint"].replace("C", "G"), [], "either", [])
    assert "  power: VCC@5 GND@10\n" in text90, text90
    with tempfile.TemporaryDirectory() as d, quiet:
        path = Path(d) / "7490X.yaml"
        path.write_text(text90)
        g.check_files([str(path)])
    assert "power:" not in text   # and a corner-power chip gets none
    # the geometry is the firmware's (partsChipPinRow): dip8 at 35 is
    # 35,36,37,38 / 8,7,6,5 (States.h), and turned around pin 1 is the top
    # right hole, row 8
    pr = ns["pin_row"]
    assert [pr(35, 8, False, k) for k in range(1, 9)] == [35, 36, 37, 38, 8, 7, 6, 5]
    assert ns["chip_geometry"](8, 8) == (35, 4, True) and pr(35, 8, True, 1) == 8
    assert ns["explicit_steps"]([13, 12], [{13: 0, 12: 0}, {12: 1}]) == [0b00, 0b10]
    print("part_characterize: a simulated 7400 comes out as a record the "
          "generator accepts, both ways up")


if __name__ == "__main__":
    main()
