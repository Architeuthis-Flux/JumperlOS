"""
Net report - a readable table of every net that is connected right now.

For each net: number, name, colour, the nodes in it, and the voltage and
current the background net scan has already measured (if it is on).

Needs wired: nothing. It reports whatever you have connected.
Changes on the board: nothing (reads only). It does not turn the net scan
on; if the voltage column shows "-", turn it on with the 'i' command or
[display] net_currents in the config, then run this again.
Stop: it runs once and exits. Set REPEAT_MS to refresh it in a loop; Ctrl+Q
stops that.
"""

import time

REPEAT_MS = 0         # 0 = print once; e.g. 2000 = reprint every 2 s
SHOW_EMPTY = False    # also list nets that have no nodes
NODE_WIDTH = 40       # wrap the node list past this many characters


def fmt_scan(n):
    info = get_net_current(n)
    if not info:
        return "     -", "      -"
    v = info.get("voltage")
    i = info.get("current_mA")
    vs = "%6.2f" % v if v is not None else "     -"
    is_ = "%7.2f" % i if i is not None else "      -"
    return vs, is_


def report():
    count = get_num_nets()
    print("%-3s %-12s %-8s %6s %7s  %s" % ("net", "name", "colour", "V", "mA", "nodes"))
    print("-" * 78)
    shown = 0
    for n in range(count):
        info = get_net_info(n)
        if info is None:
            continue
        nodes = info.get("nodes") or ""
        if not nodes and not SHOW_EMPTY:
            continue
        vs, is_ = fmt_scan(n)
        name = str(info.get("name") or "")[:12]
        colour = str(info.get("color_name") or "")[:8]
        first = True
        # print the node list in chunks so long nets stay readable
        while first or nodes:
            chunk = nodes[:NODE_WIDTH]
            cut = chunk.rfind(",")
            if len(nodes) > NODE_WIDTH and cut > 0:
                chunk = nodes[:cut + 1]
            nodes = nodes[len(chunk):].lstrip()
            if first:
                print("%-3d %-12s %-8s %s %s  %s" % (n, name, colour, vs, is_, chunk))
                first = False
            else:
                print("%41s %s" % ("", chunk))
        shown += 1
        time.sleep_ms(0)
    print("-" * 78)
    print("%d nets shown, %d bridges" % (shown, get_num_bridges()))


def main():
    while True:
        report()
        if REPEAT_MS <= 0:
            break
        time.sleep_ms(REPEAT_MS)
        print()


if __name__ == "__main__":
    main()
