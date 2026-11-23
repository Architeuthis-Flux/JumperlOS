#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Port-7 routing reads: `:gen`, `:paths`, and `:crossbar` waiting out a sense tap.

`:gen` is `gen{<routingGeneration>,<core 2 idle 0|1>}`. `:paths` is `b`'s three
blocks (Bridge Array, Paths, Chip Status) with no colours and no side effects
on port 1. `:crossbar` waits for core 2 so a net-scan tap is not in the dump.

The bench is snapshotted first and restored in a finally.
"""
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jl
from jl import jl_exec, port1_command, check, finish
from port7 import port7_command
import routing_check as rc

GEN = re.compile(r"gen\{(\d+),([01])\}")


def gen():
    m = GEN.search(port7_command(":gen\n", 0.4))
    return (int(m.group(1)), int(m.group(2))) if m else (None, None)


def scan_setting(cfg):
    """net_currents in [measurement] of a config text: True (on), False (off),
    or None when it cannot be read. "1"/"0" and "true"/"false" are all sane
    values (test_config.py); a value that is neither is not read as off."""
    m = re.search(r"\[measurement\](.*?)(?=\n\[|\Z)", cfg or "", re.S)
    m2 = re.search(r"(?m)^\s*net_currents[ \t]*=[ \t]*([^\s;#]+)", m.group(1)) if m else None
    return {"1": True, "true": True, "0": False, "false": False}.get(m2.group(1).lower()) if m2 else None


snapshot = jl.board_state_capture()
check(snapshot is not None, "bench snapshot taken before the checks")
try:
    # 1. :gen twice on a still board
    g1, i1 = gen()
    g2, i2 = gen()
    check(g1 is not None and g2 is not None and i1 == 1 and i2 == 1,
          f":gen answers gen{{n,1}} twice (got {g1},{i1} and {g2},{i2})")
    check(g1 == g2, f":gen holds still on a still board ({g1} then {g2})")

    # 2. :paths shape
    p = port7_command(":paths\n", 2.5)
    pos = [p.find(k) for k in ("Bridge Array", "Paths", "Chip Status")]
    check(all(x >= 0 for x in pos) and pos == sorted(pos),
          ":paths holds Bridge Array, Paths, Chip Status in that order")
    check(len(rc.parse_chip_status(p)) == 12, ":paths has twelve chip rows")
    check("\x1b" not in p, ":paths has no escape bytes")
    check("Duplicates:" not in p and "Couldn't find" not in p,
          ":paths has no 'Duplicates:' and no \"Couldn't find\"")

    # 3. it is b's report
    b = port1_command("b", 3.0)
    p = port7_command(":paths\n", 2.5)
    check(rc.parse_bridge_array(p) == rc.parse_bridge_array(b),
          ":paths bridge array equals b's")
    check(rc.parse_paths(p) == rc.parse_paths(b), ":paths path table equals b's")

    # 4. a connect changes the generation, then the board goes idle
    before, _ = gen()
    jl_exec("connect(1, 2)")
    after, _ = gen()
    check(before is not None and after is not None and after != before,
          f":gen changes after connect(1, 2) ({before} -> {after})")
    idle = False
    t0 = time.time()
    while time.time() - t0 < 1.0 and not idle:
        idle = gen()[1] == 1
    check(idle, ":gen reads idle within a second of the connect")
    p = port7_command(":paths\n", 2.5)
    check(any({a, c} == {1, 2} for a, c, _ in rc.parse_bridge_array(p)),
          ":paths lists the bridge 1 to 2")

    # 5. 100 rounds: what was planned is what was sent, whenever the board was still
    scan = scan_setting(jl.device_text("/config.txt"))
    check(scan is not None, "net_currents in [measurement] of /config.txt could be read (1, 0, true or false)")
    if scan is False:
        print("  SKIP check 5: net scan is off in /config.txt (nothing taps)")
    elif scan:
        counted = 0
        bad = []
        for n in range(100):
            ga, ia = gen()
            pt = port7_command(":paths\n", 1.5)
            xb = port7_command(":crossbar\n", 0.5)
            gb, ib = gen()
            if ga is None or ga != gb or ia != 1 or ib != 1:
                continue
            counted += 1
            v = rc.Verdict()
            rc.check_sent_matches_planned(
                rc.crosspoints_from_paths(rc.parse_paths(pt)),
                rc.crosspoints_from_xbar(rc.parse_xbar(xb)), v)
            if not v.ok():
                bad.append((n, v.problems[:3]))
        check(counted >= 90, f"at least 90 of 100 rounds were still ({counted})")
        check(not bad, f"sent == planned in every counted round ({bad[:3]})")

    # 6. port 1 hears nothing from the three calls. First a baseline: port 1 read for as long as the 20 rounds
    # take (3 calls of 0.3 s each), with no port 7 traffic, so a print the firmware makes by itself is told apart
    import serial
    with serial.Serial(jl.port1_path(), 115200, timeout=0.05) as ser:
        ser.reset_input_buffer()
        quiet, t0 = 0, time.time()
        while time.time() - t0 < 20 * 3 * 0.3:
            quiet += len(ser.read(4096))
        n = 0
        for _ in range(20):
            for c in (":gen\n", ":paths\n", ":crossbar\n"):
                port7_command(c, 0.3)
            n += len(ser.read(4096))
        n += len(ser.read(4096))
    check(quiet == 0, f"port 1 received no byte in {20 * 3 * 0.3:.0f} s with no port 7 traffic ({quiet}); "
                      "bytes here are the firmware's own, not the calls'")
    check(n == 0, f"port 1 received no byte over 20 rounds of the three calls ({n})")

    # 7. b and n asked on port 7 print nothing on port 1 and mark nothing
    paths_before = rc.parse_paths(port7_command(":paths\n", 2.5))
    with serial.Serial(jl.port1_path(), 115200, timeout=0.05) as ser:
        ser.reset_input_buffer()
        n = 0
        for _ in range(10):
            for c in ("b", ":b\n", "n"):
                port7_command(c, 0.3)
                n += len(ser.read(4096))
        n += len(ser.read(4096))
    paths_after = rc.parse_paths(port7_command(":paths\n", 2.5))
    check(n == 0, f"port 1 received no byte over 10 rounds of b, :b and n on port 7 ({n})")
    check(paths_after == paths_before, ":paths is the same before and after those rounds (nothing was marked)")

    # 8. a sense tap in flight never shows in Chip Status: :paths waits it out, so net 59 is in none of 100 replies
    if scan is False:
        print("  SKIP check 8: net scan is off in /config.txt (nothing taps)")
    elif scan:
        seen = 0
        for _ in range(100):
            cs = rc.parse_chip_status(port7_command(":paths\n", 1.5))
            if any(59 in (xs + ys) for xs, ys in cs.values()):
                seen += 1
        check(seen == 0, f"net 59 in none of 100 :paths replies' Chip Status ({seen} showed it)")
finally:
    if snapshot is not None:
        restored, err = jl.guarded(jl.board_state_restore, snapshot)
        check(bool(restored), f"bench restored ({err!r})" if not restored else "bench restored")

finish("test_port7_reads")
