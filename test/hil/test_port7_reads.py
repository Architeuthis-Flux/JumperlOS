#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Port-7 routing reads: `:gen`, `:paths`, `:crossbar` waiting out a sense tap, and `:watch`.

`:gen` is `gen{<routingGeneration>,<core 2 idle 0|1>}`. `:paths` is `b`'s three
blocks (Bridge Array, Paths, Chip Status) with no colours and no side effects
on port 1. `:crossbar` waits for core 2 so a net-scan tap is not in the dump.
`:watch:routing:on` makes the board write `changed{routing,<n>}` when the
routing has moved and the board is idle; checks 9 to 14 hold one connection,
because a close drops DTR and DTR's fall ends a watch.

The bench is snapshotted first and restored in a finally.
"""
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import jl
from jl import jl_exec, port1_command, check, finish
from port7 import port7_command, port7_path
import routing_check as rc
import serial

GEN = re.compile(r"gen\{(\d+),([01])\}")
CHANGED = re.compile(r"changed\{routing,(\d+)\}")
WATCH = re.compile(r'\{"watch":"routing","state":"(on|off)","gen":(\d+)\}')


def gen():
    m = GEN.search(port7_command(":gen\n", 0.4))
    return (int(m.group(1)), int(m.group(2))) if m else (None, None)


def session():
    """One held connection to port 7. port7_command opens and closes the port at every call,
    and a close ends a watch."""
    return serial.Serial(port7_path(), 115200, timeout=0.2)


def ask(ser, cmd, seconds):
    """Send cmd (nothing when "") on a held session and return what came within seconds.
    The input is not cleared first: a line that arrived unasked is kept and seen."""
    if cmd:
        ser.write(cmd.encode())
        ser.flush()
    t0 = time.time()
    buf = b""
    while time.time() - t0 < seconds:
        buf += ser.read(4096)
    return buf.decode(errors="replace")


def scan_setting(cfg, section="measurement", key="net_currents"):
    """A key of a config text (net_currents in [measurement] unless said): True (on),
    False (off), or None when it cannot be read. "1"/"0" and "true"/"false" are all sane
    values (test_config.py); a value that is neither is not read as off."""
    m = re.search(r"\[" + section + r"\](.*?)(?=\n\[|\Z)", cfg or "", re.S)
    m2 = re.search(r"(?m)^\s*" + key + r"[ \t]*=[ \t]*([^\s;#]+)", m.group(1)) if m else None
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

    # 9 to 14: the watch, on one held session. Check 4 left the bridge 1 to 2 in place, and the bench
    # may hold the others, so all are taken out first, before the watch is on: each connect in checks
    # 11 and 12 must make a new bridge (a connect that changes nothing may rebuild nothing)
    jl_exec("disconnect(1, 2)\ndisconnect(3, 4)\ndisconnect(5, 6)\ndisconnect(7, 8)\ndisconnect(9, 10)")
    time.sleep(1.0)
    s = session()
    try:
        s.reset_input_buffer()

        # 9. the list, an unknown topic, a usage error
        r = ask(s, ":watch\n", 0.5)
        check('{"watches":{"routing":"off"}}' in r, f":watch answers the routing watch off ({r!r})")
        r = ask(s, ":watch:taps:on\n", 0.5)
        check('"error":"unknown_topic"' in r and '"topics":["routing"]' in r,
              f":watch:taps:on answers unknown_topic with the topics ({r!r})")
        r = ask(s, ":watch:routing:maybe\n", 0.5)
        check('"error":"watch_usage"' in r, f":watch:routing:maybe answers watch_usage ({r!r})")

        # 10. on: acknowledged at the generation :gen gives, and a still board says nothing
        g = GEN.search(ask(s, ":gen\n", 0.4))
        r = ask(s, ":watch:routing:on\n", 0.5)
        w = WATCH.search(r)
        check(g is not None and w is not None and w.group(1) == "on" and w.group(2) == g.group(1),
              f":watch:routing:on answers state on at :gen's generation ({r!r}, gen {g and g.group(1)})")
        N = int(w.group(2)) if w else None
        r = ask(s, "", 20.0)
        check("changed{" not in r, f"no changed{{}} line in 20 s on a still board ({r!r})")

        # 11. one line for a connect, at the new generation; then three connects in one exec. The spec
        # promises one line for each idle moment after the routing moved, not one for each connect, and
        # whether the three make one rebuild or up to three with idle moments between is not
        # established: so one to three lines, the last at the generation :gen then gives
        jl_exec("connect(1, 2)")
        r = ask(s, "", 2.0)
        ms = CHANGED.findall(r)
        check(len(ms) == 1 and int(ms[0]) != N, f"one changed{{routing,M}} within 2 s of connect(1, 2), M not {N} ({r!r})")
        M = ms[0] if ms else None
        r = ask(s, ":gen\n", 0.4)
        check(f"gen{{{M},1}}" in r, f":gen right after answers gen{{{M},1}} ({r!r})")
        jl_exec("connect(3, 4)\nconnect(5, 6)\nconnect(7, 8)")
        r = ask(s, "", 2.0)
        ms = CHANGED.findall(r)
        g = ask(s, ":gen\n", 0.4)
        check(1 <= len(ms) <= 3 and f"gen{{{ms[-1]},1}}" in g,
              f"three connects in one exec bring one to three changed{{}} lines, the last at :gen's generation "
              f"({r!r}, then {g!r})")

        # 12. a capture and a connect: one line follows cap_end. The capture holds core 0 and the REPL
        # that runs connect(9, 10) is serviced on core 0, so the connect very likely lands after
        # cap_end: "no changed{} before cap_end" can hardly fail here and does not show that a capture
        # holds a line back. What the check shows is that cap_end comes and exactly one line follows
        # it. Nothing is written to port 7 meanwhile, since any byte in stops a capture
        s.write(b":every:100ms:10:gen\n")
        s.flush()
        time.sleep(0.5)
        jl_exec("connect(9, 10)")
        r = ask(s, "", 3.0)
        e = r.find("cap_end")
        check(e >= 0, f":every:100ms:10:gen ends with cap_end ({r!r})")
        check(e >= 0 and "changed{" not in r[:e], f"no changed{{}} line before cap_end ({r!r})")
        check(e >= 0 and len(CHANGED.findall(r[e:])) == 1, f"one changed{{}} line after cap_end ({r!r})")

        # 13. off: acknowledged and silent; :stop leaves a watch on
        r = ask(s, ":watch:routing:off\n", 0.5)
        w = WATCH.search(r)
        check(w is not None and w.group(1) == "off", f":watch:routing:off answers state off ({r!r})")
        jl_exec("connect(11, 12)")
        r = ask(s, "", 2.0)
        check("changed{" not in r, f"no changed{{}} line after a connect with the watch off ({r!r})")
        ask(s, ":watch:routing:on\n", 0.5)
        ask(s, ":stop\n", 0.5)
        r = ask(s, ":watch\n", 0.5)
        check('{"watches":{"routing":"on"}}' in r, f":stop leaves the watch on ({r!r})")

        # 14. a close ends the watch (DTR fell), unless DTR is ignored
        if scan_setting(jl.device_text("/config.txt"), "usb_cdc", "ignore_dtr"):
            print("  SKIP check 14: usb_cdc.ignore_dtr is set in /config.txt")
        else:
            s.close()
            time.sleep(0.5)   # a pass of the port's service sees DTR low
            s = session()
            r = ask(s, ":watch\n", 0.5)
            check('{"watches":{"routing":"off"}}' in r, f"a new session finds the watch off after a close ({r!r})")
    finally:
        if s.is_open:
            ask(s, ":watch:routing:off\n", 0.3)   # a close does not end it when DTR is ignored
        s.close()

    # 15. a click menu open on the terminal: :gen is answered within 100 ms, and :every is a capture
    # or busy. A menu opened with K is the columns view, whose loop does not run the main loop's
    # entry (Menus.cpp, menuKeyboardExitPending), so busy is what a reading of the code predicts; a
    # capture would mean the menu's loop ran that entry. No board has shown which yet. Port 1
    # is held, as test_click_menu.py does: port1_command adds a newline after K and primes a fresh
    # connection with one, and a newline is the menu's click. q closes the menu in the finally.
    p1 = serial.Serial(jl.port1_path(), 115200, timeout=0.05)
    s = None
    try:
        p1.write(b"\n")   # the first byte of a connection is eaten by its init
        p1.flush()
        time.sleep(1.0)
        p1.reset_input_buffer()
        p1.write(b"K\r")
        p1.flush()
        t0, opened = time.time(), b""
        while time.time() - t0 < 1.5 and b"q close" not in opened:
            opened += p1.read(4096)
        check(b"q close" in opened, f"K opens the click menu on port 1 ({opened[-120:]!r})")
        s = session()
        s.timeout = 0.005
        s.reset_input_buffer()
        s.write(b":gen\n")
        s.flush()
        t0, r = time.time(), b""
        while time.time() - t0 < 0.5 and not GEN.search(r.decode(errors="replace")):
            r += s.read(4096)
        took = time.time() - t0
        check(GEN.search(r.decode(errors="replace")) is not None and took <= 0.1,
              f":gen in the click menu is answered within 100 ms ({took * 1000:.0f} ms, {r!r})")
        r = ask(s, ":every:100ms:3:gen\n", 1.0)
        captured = "cap{" in r and "cap_end" in r
        busy = '"error":"busy"' in r and '"reason":"modal"' in r
        check(captured or busy, f":every:100ms:3:gen in the click menu is a capture or busy ({r!r})")
        print(f"  info: :every in the click menu answered {'a capture' if captured else 'busy' if busy else 'neither'}")
    finally:
        if s is not None:
            s.close()
        p1.write(b"q")   # leave no menu open and no stray key on the line
        p1.flush()
        time.sleep(0.4)
        p1.write(b"\x15")
        p1.flush()
        p1.close()
finally:
    if snapshot is not None:
        restored, err = jl.guarded(jl.board_state_restore, snapshot)
        check(bool(restored), f"bench restored ({err!r})" if not restored else "bench restored")

finish("test_port7_reads")
