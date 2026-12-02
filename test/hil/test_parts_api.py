#!/usr/bin/env python3
"""Parts API HIL regression - the MicroPython calls for the part library and
the parts tester (partdb_*, part_measure, part_resistance, part_capacitance,
part_iv, part_test, part_identify_chip, part_run_vectors, parts_scan,
remove_part_pin, parts_clear's siblings).

Fixture-free: every case runs on any V5 whatever is plugged into it. The
chip-dependent truth (a real 7447 named, a real truth table captured) is
test_ic_identify.py's business and the bench checklist's.

What it asserts:
  - the library answers: ids, a record's fields with their types, aliases
    resolve, an I2C address finds its parts
  - a library part places, lists, loses one leg, and is removed, and the
    board's bridges are exactly what they were before
  - the measuring calls return dicts with the documented keys and types on
    empty rows, and refuse bad arguments with a status instead of hanging
  - parts_scan() returns (it must never wait on a prompt), reports its
    summary, and leaves the bridges and the parts list untouched

parts_clear() is NOT called: it would remove the bench's own parts.
"""
import sys, os, re, json

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jl

# rows the placement case uses: a 555 with pin 1 on 53 (53-56 / 23-26)
PLACE_ROW = 53
PLACE_ROWS = set(range(53, 57)) | set(range(23, 27))
# rows the measuring cases use (the same "empty" rows test_part_id.py uses)
EMPTY_A, EMPTY_B, EMPTY_C = 24, 25, 26


def dev(expr, timeout=60, pre=""):
    """Evaluate expr on the board and return it as a Python object."""
    out = jl.jl_exec("import jumperless as J, json\n" + pre +
                     f"print('JSON', json.dumps({expr}))", timeout=timeout)
    m = re.search(r'JSON (.*)', out)
    if not m:
        return {"_raw": out}
    return json.loads(m.group(1))


def bridges():
    return dev("sorted([list(J.get_bridge(i))[:2] for i in range(J.get_num_bridges())])")


def main():
    names = dev("dir(J)")
    if "partdb_find" not in names:
        jl.skip("this firmware has no parts API (partdb_find is not registered)")

    # ---- the library ------------------------------------------------------
    ids = dev("J.partdb_list()")
    jl.check(isinstance(ids, list) and len(ids) > 100 and "7400" in ids,
             f"partdb_list(): the whole library ({len(ids)} ids)")
    logic = dev("J.partdb_list('logic')")
    jl.check("7400" in logic and "555" not in logic and len(logic) < len(ids),
             "partdb_list('logic'): a class narrows it, any case")
    out = jl.jl_exec("import jumperless as J\n"
                     "try:\n    J.partdb_list('nonsense')\n    print('NOERR')\n"
                     "except ValueError as e:\n    print('VALUEERROR')\n")
    jl.check("VALUEERROR" in out, "partdb_list('nonsense') raises ValueError")

    p = dev("J.partdb_find('74ls00')")
    jl.check(isinstance(p, dict) and p.get("id") == "7400",
             f"partdb_find('74ls00'): an alias finds the 7400 (got {p.get('id') if isinstance(p, dict) else p})")
    jl.check(isinstance(p.get("id"), str), "its id is a str, not the number 7400")
    jl.check(p.get("package") == "dip14" and len(p.get("pins", [])) == 14
             and len(p.get("roles", [])) == 14, "package and 14 pins / 14 roles")
    jl.check(p["pins"][6] == "GND" and p["roles"][6] == "GND"
             and p["pins"][13] == "VCC" and p["roles"][13] == "VCC",
             "pin 7 is GND and pin 14 is VCC")
    jl.check(p.get("class") == "LOGIC" and p.get("subclass") == "s7400",
             "class LOGIC / subclass s7400")
    jl.check(isinstance(p.get("vec"), list) and p.get("vectors") == len(p["vec"])
             and all("->" in v for v in p["vec"]),
             f"vec lines in the source grammar ({p.get('vectors')} steps)")
    jl.check(isinstance(p.get("fingerprint"), str) and len(p["fingerprint"]) == 14,
             "a 14 character fingerprint")
    jl.check(dev("J.partdb_find('no_such_part_xyz')") is None,
             "partdb_find(): None for a name that is not there")
    i2c = dev("J.partdb_i2c(0x3C)")
    jl.check(isinstance(i2c, list) and "ssd1306_i2c" in i2c,
             f"partdb_i2c(0x3C) names the SSD1306 (got {i2c})")
    jl.check(dev("J.partdb_i2c(0x03)") == [], "partdb_i2c(): [] for an address nothing uses")

    # ---- place, list, remove a leg, remove --------------------------------
    parts0 = dev("J.list_parts()")
    busy = any(pin.get("node") in PLACE_ROWS
               for part in parts0 for pin in part["pins"].values())
    if busy:
        print(f"  (a part already lives on rows {sorted(PLACE_ROWS)} - placement case not run)")
    else:
        b0 = bridges()
        name = dev(f"J.partdb_place('NE555', {PLACE_ROW})")
        jl.check(name == "555", f"partdb_place('NE555', {PLACE_ROW}) returns the placed name (got {name!r})")
        mine = [x for x in dev("J.list_parts()") if x["name"] == name]
        jl.check(len(mine) == 1 and mine[0]["row"] == PLACE_ROW
                 and mine[0]["footprint"] == "dip8" and len(mine[0]["pins"]) == 8,
                 "it is in list_parts() as a dip8 with 8 pins")
        jl.check(dev(f"J.remove_part_pin('{name}', 'OUT')") == 0,
                 "remove_part_pin(name, 'OUT') returns 0")
        mine = [x for x in dev("J.list_parts()") if x["name"] == name]
        jl.check(len(mine) == 1 and "OUT" not in mine[0]["pins"]
                 and len(mine[0]["pins"]) == 7, "the part has 7 pins left, no OUT")
        jl.check(dev(f"J.remove_part_pin('{name}', 'NOPE')") == -1,
                 "remove_part_pin() of a pin that is not there returns -1")
        jl.check(dev(f"J.remove_part('{name}')") == 0, "remove_part(name) returns 0")
        jl.check(bridges() == b0, "the bridges are what they were before the placement")
        jl.check(dev("J.partdb_place('no_such_part_xyz', 40)") is None,
                 "partdb_place(): None for a part that is not in the library")
        jl.check(dev(f"J.partdb_place('NE555', [{PLACE_ROW}, {PLACE_ROW + 1}])") is None,
                 "partdb_place(): None for a row list that does not fit the package")
        jl.check([x["name"] for x in dev("J.list_parts()")] == [x["name"] for x in parts0],
                 "the parts list is what it was")

    # ---- the measuring calls, on empty rows -------------------------------
    b0 = bridges()
    m = dev(f"J.part_measure({EMPTY_A}, {EMPTY_B})", timeout=90)
    jl.check(m.get("status") == 0 and m.get("type") == "EMPTY",
             f"part_measure() on an empty pair: EMPTY (got {m.get('type')}, status {m.get('status')})")
    jl.check(isinstance(m.get("value"), float) and isinstance(m.get("confidence"), float)
             and isinstance(m.get("status"), int) and m.get("rows") == [EMPTY_A, EMPTY_B]
             and len(m.get("roles", [])) == 2 and len(m.get("screen", [])) == 4,
             "its values are floats, its status an int, rows/roles/screen are lists")
    line = dev(f"J.part_identify({EMPTY_A}, {EMPTY_B})", timeout=90)
    jl.check(f"type={m.get('type')} " in line, "part_identify() names the same type")
    m3 = dev(f"J.part_measure({EMPTY_A}, {EMPTY_B}, {EMPTY_C})", timeout=90)
    jl.check(m3.get("type") == "EMPTY" and len(m3.get("map", [])) == 9,
             "part_measure() on an empty trio: EMPTY with a 9 entry map")
    r = dev(f"J.part_resistance({EMPTY_A}, {EMPTY_B})", timeout=90)
    jl.check(r.get("status") == 0 and r.get("measured") == 0
             and isinstance(r.get("ohms"), float),
             f"part_resistance() on nothing: status 0, measured 0 (got {r})")
    c = dev(f"J.part_capacitance({EMPTY_A}, {EMPTY_B})", timeout=90)
    jl.check(c.get("status") == 0 and c.get("present") == 0
             and isinstance(c.get("farads"), float),
             f"part_capacitance() on nothing: status 0, present 0 (got {c})")
    iv = dev(f"J.part_iv({EMPTY_A}, {EMPTY_B}, 1.0)", timeout=90)
    jl.check(iv.get("status") == 0 and iv.get("reached") == 0
             and isinstance(iv.get("volts"), float) and iv.get("mA", 9) < 0.2,
             f"part_iv() on nothing: status 0, not reached, no current (got {iv})")
    jl.check(dev(f"J.part_iv({EMPTY_A}, {EMPTY_B}, 50)").get("status") == -1,
             "part_iv(): more than 10 mA is a bad argument, status -1")
    jl.check(dev(f"J.part_measure({EMPTY_A}, {EMPTY_A})", timeout=30).get("status") == -1,
             "part_measure(): the same row twice is a bad argument, status -1")
    jl.check(bridges() == b0, "the bridges are what they were before the measurements")

    # ---- chips: refusals only (no chip is assumed) ------------------------
    v = dev("J.part_run_vectors(5, 7, 41, 5, [1], [3], [0, 1])")
    jl.check(v.get("status") == -1, "part_run_vectors(): a top-half base row is a bad argument")
    v = dev("J.part_run_vectors(35, 7, 41, 5, [7], [3], [0, 1])")
    jl.check(v.get("status") == -1, "part_run_vectors(): driving the ground pin is a bad argument")
    v = dev("J.part_run_vectors(35, 7, 41, 5, [1], [1], [0, 1])")
    jl.check(v.get("status") == -1, "part_run_vectors(): a pin both driven and read is a bad argument")
    ch = dev("J.part_identify_chip(5, 7)")
    jl.check(ch.get("status") == -1, "part_identify_chip(): a top-half base row is refused")
    jl.check(dev("J.part_test('no_such_part_xyz')") is None,
             "part_test(): None for a name that is not placed")
    jl.check(bridges() == b0, "the refusals left the bridges alone")

    # ---- the scan: it must come back --------------------------------------
    parts0 = dev("J.list_parts()")
    s = dev("J.parts_scan()", timeout=240)
    jl.check(isinstance(s, dict) and s.get("kind") == "scan" and "status" in s,
             f"parts_scan() returned a summary (status {s.get('status') if isinstance(s, dict) else s})")
    if isinstance(s, dict) and s.get("status") == 0:
        jl.check(len(s.get("flags", [])) == 60 and isinstance(s.get("found"), list)
                 and s.get("placed") == 0 and isinstance(s.get("seconds"), int),
                 f"60 row flags, a found list ({len(s.get('found', []))}), nothing placed")
        jl.check(all("kind" in f for f in s["found"]), "every finding has a kind")
        for f in s["found"]:
            print(f"    found: {f.get('kind')} {f.get('type', '')} "
                  f"{f.get('rows', f.get('base_row', ''))}")
    jl.check(bridges() == b0, "the scan put every bridge back")
    jl.check([x["name"] for x in dev("J.list_parts()")] == [x["name"] for x in parts0],
             "the scan placed nothing")

    jl.finish("parts_api")


if __name__ == '__main__':
    main()
