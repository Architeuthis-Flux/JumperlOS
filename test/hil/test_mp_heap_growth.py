#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""The MicroPython heap grows on demand and gives the RAM back.

On a V5 without PSRAM the GC heap starts as one small area and adds areas from
the C heap when a script needs them (MICROPY_GC_SPLIT_HEAP_AUTO, mpconfigport.h;
the limit is gc_get_max_new_split() in Python_Proper.cpp). An area that a
collection finds empty is freed again. This fills the heap to its limit and
empties it, several times over, and checks:

  - the heap really grows past its first area;
  - it reaches the SAME limit every time - an area that was never given back
    (or a C heap left in pieces) shows up as a limit that falls cycle by cycle;
  - the grown areas are released without a soft reset.

Port 5 only; nothing on the breadboard is touched. With PSRAM installed, and on
the OG, the heap is fixed and there is nothing to test: the suite says SKIP.
"""

import re

from jl import jl_exec, check, finish, skip

CYCLES = 5

out = jl_exec("""
import gc, micropython
gc.collect()
print("stage base 0"); micropython.mem_info()
for cycle in range(%d):
    held = []; chunks = 0
    try:
        while True:
            held.append(bytearray(4000)); chunks += 1
    except MemoryError:
        pass
    print("stage grown", chunks); micropython.mem_info()
    held = None
    gc.collect()
    print("stage freed 0"); micropython.mem_info()
""" % CYCLES, timeout=120)

# mem_info() prints "GC: total: N, used: N, free: N, max new split: N"; the last
# field exists only when the heap can grow at all.
stages = []
pending = None
for line in out.splitlines():
    m = re.match(r"stage (\w+) (\d+)", line.strip())
    if m:
        pending = (m.group(1), int(m.group(2)))
        continue
    g = re.search(r"GC: total: (\d+), used: (\d+), free: (\d+)(?:, max new split: (\d+))?", line)
    if g and pending:
        stages.append((pending[0], pending[1], int(g.group(1)),
                       None if g.group(4) is None else int(g.group(4))))
        pending = None

base = [s for s in stages if s[0] == "base"]
grown = [s for s in stages if s[0] == "grown"]
freed = [s for s in stages if s[0] == "freed"]

if not base:
    check(False, "device printed the heap stages (got %r)" % out[-200:])
    finish("test_mp_heap_growth")

base_total, base_room = base[0][2], base[0][3]
if not base_room:
    skip("the MicroPython heap does not grow on this board (PSRAM installed, or an OG): "
         "total %d, max new split %r" % (base_total, base_room))

print(f"  first area {base_total} B, room to grow {base_room} B")
check(len(grown) == CYCLES and len(freed) == CYCLES,
      f"all {CYCLES} fill/empty cycles ran ({len(grown)} filled, {len(freed)} emptied)")

limits = [s[2] for s in grown]
counts = [s[1] for s in grown]
check(all(t > base_total for t in limits),
      f"the heap grew past its first area every cycle (limits {limits})")
check(max(counts) - min(counts) <= 1,
      f"the same limit was reached every cycle ({counts} x 4 KB) - nothing leaked, "
      f"the C heap did not fragment")
check(all(s[3] == 0 for s in grown),
      "at the limit there is no room left to grow (the C heap floor held)")

# A conservative collector can find one stale pointer on the stack and keep a
# single chunk - and so one area - alive for a cycle. Most cycles must come all
# the way back; the limit check above is what catches a real leak.
back = sum(1 for s in freed if s[2] == base_total)
check(back * 2 >= CYCLES,
      f"emptied areas went back to the C heap without a reset "
      f"({back}/{CYCLES} cycles returned to the first area alone)")
# The last word comes from a FRESH exec: whatever stale pointer the cycles left
# on the C stack is gone by then, so everything grown must be back.
after = jl_exec("""
import gc, micropython
gc.collect()
micropython.mem_info()
""", timeout=30)
g = re.search(r"GC: total: (\d+), used: (\d+), free: (\d+), max new split: (\d+)", after)
check(g is not None and int(g.group(1)) == base_total,
      f"after the cycles the heap is its first area alone again ({g.group(1) if g else '?'} B, was {base_total})")
check(g is not None and int(g.group(4)) >= base_room - 4096,
      f"and all the room to grow is back ({g.group(4) if g else '?'} of {base_room} B)")

finish("test_mp_heap_growth")
