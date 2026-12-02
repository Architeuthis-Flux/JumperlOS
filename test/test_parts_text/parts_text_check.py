#!/usr/bin/env python3
"""Host check for the parts text bridge - the path partdb_find(), part_test()
and parts_scan() take from C structs to MicroPython dicts. No board needed.

    python3 test/test_parts_text/parts_text_check.py

What it proves:
  1. Every library record, through the REAL partdbFormatRecord
     (src/partdb/PartDb.cpp) and the REAL parser (the TEXT BRIDGE block of
     modules/jumperless/modjumperless.c), comes out as a dict that says what
     its data/partdb/*.yaml source says: id, name, class, package, pins,
     aliases, fingerprint, I2C addresses, and vec lines that mean the same
     steps (the round-trip law the generator's header promises).
  2. Every record fits the V5's buffer whole.
  3. A scan report parses into one dict: summary fields, a `found` list, the
     closing record's status/placed folded in, integers as int and measured
     values as float even when they are whole.
"""
import json
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(REPO / "scripts"))
import generate_partdb as g  # noqa: E402

g.warn = lambda msg: None   # the sources' own standing warnings are not this check's business

V5_CAP = 4096 - 16   # jl_partdb_find holds 16 bytes back for its truncation note
OG_CAP = 640 - 16


def build(tmp):
    src = (REPO / "modules/jumperless/modjumperless.c").read_text()
    a = src.index("// ---- TEXT BRIDGE BEGIN ----")
    b = src.index("// ---- TEXT BRIDGE END ----")
    (tmp / "text_bridge.inc").write_text(src[a:b])
    subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", "-I", str(tmp), "-o",
                    str(tmp / "parse"), str(HERE / "parse_main.c")], check=True)
    subprocess.run(["c++", "-std=c++17", "-Wno-trigraphs", "-I", str(HERE),
                    "-o", str(tmp / "dump"), str(HERE / "dump_records.cpp")],
                   check=True)


def unfloat(o):
    """{"float": x} (how parse_main marks a float) -> a Python float."""
    if isinstance(o, dict):
        if set(o) == {"float"}:
            return float(o["float"])
        return {k: unfloat(v) for k, v in o.items()}
    if isinstance(o, list):
        return [unfloat(v) for v in o]
    return o


def parse(tmp, text, mode):
    out = subprocess.run([str(tmp / "parse"), mode], input=text.encode(),
                         capture_output=True, check=True).stdout
    return unfloat(json.loads(out))


def steps_of(v):
    """A vector pool -> [(input levels by pin, checked outputs by pin)]."""
    out = []
    for s in range(len(v["in_bits"])):
        ins = {p: (v["in_bits"][s] >> i) & 1 for i, p in enumerate(v["in_pins"])}
        outs = {p: (v["out_bits"][s] >> i) & 1
                for i, p in enumerate(v["out_pins"])
                if (v["out_care"][s] >> i) & 1}
        out.append((ins, outs))
    return out


def check_library(tmp):
    want = {}
    for fname in g.SOURCE_FILES:
        for rec in g.parse_file(g.DATA_DIR / fname):
            r = g.process_record(rec)
            want[r["id"]] = r

    run = subprocess.run([str(tmp / "dump"), str(V5_CAP), "1"],
                         capture_output=True, check=True)
    assert run.stderr == b"", "does not fit the V5 buffer: " + run.stderr.decode()
    got = parse(tmp, run.stdout.decode(), "records")
    assert len(got) == len(want), (len(got), len(want))
    longest = max(len(t) for t in run.stdout.decode().split("\n\n"))

    for d in got:
        w = want[d["id"]]
        ctx = d["id"]
        assert isinstance(d["id"], str), ctx   # "7400" must not become 7400
        assert d["name"] == w["display"], ctx
        assert d["desc"] == w["desc"], ctx
        assert d["class"] == w["cls_name"] and d["subclass"] == w["sub_name"], ctx
        foot = g.FOOT_NAMES[w["foot"]]
        assert d["package"] == (foot if foot == "axial2"
                                else f"{foot}{w['pin_count']}"), ctx
        assert d["pins"] == [p[0] for p in w["pins"]], ctx
        assert d["roles"] == [g.ROLES[p[2]] for p in w["pins"]], ctx
        assert sorted(d.get("aliases", [])) == sorted(
            a for a in w["aliases"] if g.fold(a) != g.fold(w["id"])), ctx
        assert d.get("fingerprint") == w["fingerprint"], ctx
        assert d.get("value") == w["value"], ctx
        assert d.get("driver") == w["driver"], ctx
        if w["vectors"] is None:
            assert "vec" not in d and "vectors" not in d, ctx
        else:
            pool = g.parse_vectors([(line, ctx) for line in d["vec"]],
                                   w["pin_count"], w["pins"], ctx)
            assert steps_of(pool) == steps_of(w["vectors"]), ctx
            assert d["vectors"] == len(w["vectors"]["in_bits"]), ctx
            supply = {v: k for k, v in g.VEC_SUPPLY.items()}[w["vectors"]["supply"]]
            assert d["vec_supply"] == supply, ctx
            lo, hi = w["vectors"]["icc10"]
            if (lo, hi) != (0, 0):
                assert d["icc"] == f"{lo // 10}.{lo % 10}-{hi // 10}.{hi % 10}", ctx
            else:
                assert "icc" not in d, ctx
        if w["ident"] is not None:
            assert all(isinstance(a, int) for a in d["i2c"]), ctx
            assert len(d["i2c"]) >= 1, ctx
        else:
            assert "i2c" not in d, ctx

    og = subprocess.run([str(tmp / "dump"), str(OG_CAP), "0"],
                        capture_output=True, check=True)
    cut = [line.split()[1] for line in og.stderr.decode().splitlines()]
    return len(got), longest, cut


SCAN = """lines+=rows 12-42: RESISTOR 4.7k
lines+=rows 17-19: BJT_PNP 0.59V, hFE 212
kind=scan
seconds#=28
hits#=9
flags#[]=0,1,2,3,4,5

kind=part
type=RESISTOR
confidence~=0.90
value~=4700
value2~=1
degraded#=0
status#=0
lifted#=0
rows#[]=12,42
roles[]=LEAD,LEAD
screen~[]=4.700,1.000,4.702,1.000

kind=chip
base_row#=33
width#=8
package=dip16
gnd_row#=-1
vdd_row#=40

kind=scan_end
status#=0
placed#=2
"""


def check_scan(tmp):
    d = parse(tmp, SCAN, "scan")
    assert d["kind"] == "scan" and d["status"] == 0 and d["placed"] == 2, d
    assert d["lines"] == ["rows 12-42: RESISTOR 4.7k",
                          "rows 17-19: BJT_PNP 0.59V, hFE 212"], d["lines"]
    assert d["flags"] == [0, 1, 2, 3, 4, 5] and d["seconds"] == 28
    part, chip = d["found"]
    assert part["type"] == "RESISTOR" and part["rows"] == [12, 42]
    assert part["roles"] == ["LEAD", "LEAD"]
    # a whole-number reading is still a float; a count is still an int
    assert isinstance(part["value"], float) and part["value"] == 4700.0
    assert isinstance(part["status"], int) and isinstance(d["hits"], int)
    assert all(isinstance(x, float) for x in part["screen"])
    assert chip == {"kind": "chip", "base_row": 33, "width": 8,
                    "package": "dip16", "gnd_row": -1, "vdd_row": 40}, chip
    # a scan that stopped early: no findings, the status still arrives
    e = parse(tmp, "kind=scan\n\nkind=scan_end\nstatus#=-4\nplaced#=0\n", "scan")
    assert e == {"kind": "scan", "status": -4, "placed": 0, "found": []}, e
    # an empty list, and a truncated tail, are not errors
    t = parse(tmp, "a[]=\nb#[]=\nhalf", "records")
    assert t == [{"a": [], "b": []}], t


def main():
    with tempfile.TemporaryDirectory() as d:
        tmp = Path(d)
        build(tmp)
        n, longest, cut = check_library(tmp)
        check_scan(tmp)
    print(f"parts text bridge: {n} library records round-trip "
          f"(longest {longest} bytes of {V5_CAP}); scan report parses")
    print(f"OG ({OG_CAP} bytes, no vectors): {len(cut)} records do not fit "
          f"whole{': ' + ', '.join(cut) if cut else ''}")


if __name__ == "__main__":
    main()
