"""
Memory report - what MicroPython's RAM and the flash filesystem look like now.

Prints a compact table: GC heap used/free, the firmware's own account of the
heap (mem_report(): how far it can still grow, what else holds RAM, and the
[micropython] config keys), how many globals are defined, filesystem
used/free, and the biggest files under /python_scripts.

Needs wired: nothing.
Changes on the board: nothing (reads only). It runs one gc.collect() first so
the numbers mean "live data", not "garbage not swept yet".
Stop: it runs once and exits. Ctrl+Q stops it early.
"""

import gc
import os
import time
import micropython

SCAN_DIR = "/python_scripts"
TOP_N = 8          # how many of the biggest files to list
MAX_DEPTH = 4      # how deep to walk below SCAN_DIR
COLLECT_FIRST = True


def kb(n):
    return "%7.1f KB" % (n / 1024)


def walk(path, depth, top):
    # top is a short list of (size, path), largest first, never longer than TOP_N
    try:
        names = os.listdir(path)
    except OSError:
        return
    for name in names:
        full = path.rstrip("/") + "/" + name
        try:
            st = os.stat(full)
        except OSError:
            continue
        if st[0] & 0x4000:
            if depth < MAX_DEPTH:
                walk(full, depth + 1, top)
            continue
        size = st[6]
        if len(top) < TOP_N or size > top[-1][0]:
            top.append((size, full))
            top.sort(reverse=True)
            if len(top) > TOP_N:
                top.pop()
        time.sleep_ms(0)  # let Ctrl+Q through on big trees


def main():
    if COLLECT_FIRST:
        gc.collect()
    used = gc.mem_alloc()
    free = gc.mem_free()
    total = used + free

    print("=" * 44)
    print(" MicroPython memory")
    print("=" * 44)
    print(" heap used   %s  (%d%%)" % (kb(used), used * 100 // total))
    print(" heap free   %s" % kb(free))
    print(" heap total  %s" % kb(total))
    print(" globals     %7d names" % len(globals()))
    print()
    try:
        mem_report()             # the firmware's view: growth room, C heap, config
    except NameError:            # older firmware
        micropython.mem_info()

    print()
    print("=" * 44)
    print(" Filesystem /")
    print("=" * 44)
    try:
        s = os.statvfs("/")
        fs_total = s[1] * s[2]
        fs_free = s[0] * s[3]
        print(" used        %s" % kb(fs_total - fs_free))
        print(" free        %s" % kb(fs_free))
        print(" total       %s" % kb(fs_total))
    except OSError as e:
        print(" statvfs failed:", e)

    print()
    print(" Biggest files under %s:" % SCAN_DIR)
    top = []
    walk(SCAN_DIR, 0, top)
    if not top:
        print("   (none found)")
    for size, path in top:
        print(" %s  %s" % (kb(size), path))
    print("=" * 44)


if __name__ == "__main__":
    main()
