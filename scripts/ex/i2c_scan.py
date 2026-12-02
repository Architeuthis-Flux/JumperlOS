"""
I2C scanner - find what answers on an I2C bus sitting on two breadboard rows.

Routes GPIO_1 (SDA) and GPIO_2 (SCL) to the rows you name, scans addresses
0x08-0x77 with a software I2C master, and prints each address found with the
part-library guesses for it.

Needs wired: an I2C device with SDA on SDA_ROW, SCL on SCL_ROW, powered and
sharing ground with the Jumperless. The bus needs pull-up resistors; most
breakout boards have them. Without pull-ups nothing will answer.
Changes on the board: adds connections GPIO_1 -> SDA_ROW and GPIO_2 -> SCL_ROW
(only those that were not already there), and uses GPIO_1/GPIO_2 as
open-drain I2C lines while it runs. On exit it sets both pins back to inputs,
releases them, and removes exactly the bridges it added.
Stop: it scans once and exits (or SCANS times, or forever with SCANS = 0).
Ctrl+Q stops it at any point and still cleans up.
"""

import time
from machine import Pin, SoftI2C

SDA_ROW = 20
SCL_ROW = 21
FREQ = 100000       # Hz; drop to 10000 for long wires or weak pull-ups
SCANS = 1           # 0 = rescan forever
RESCAN_MS = 1000
SDA_PIN = 20        # RP2350 pin behind GPIO_1
SCL_PIN = 21        # RP2350 pin behind GPIO_2


def guess(addr):
    try:
        ids = partdb_i2c(addr)
    except (ValueError, TypeError):
        ids = []
    return ", ".join(ids[:4]) if ids else "?"


def scan_once(bus):
    found = bus.scan()
    if not found:
        print("No devices. Check power, ground and pull-ups.")
        oled_print("I2C: none")
        return
    print("%d device(s):" % len(found))
    for addr in found:
        print("  0x%02X (%3d)  %s" % (addr, addr, guess(addr)))
    oled_print("I2C " + " ".join("%02X" % a for a in found[:4]))


def main():
    added = []
    pins_taken = False
    try:
        for gp, row in ((GPIO_1, SDA_ROW), (GPIO_2, SCL_ROW)):
            if not is_connected(gp, row):
                connect(gp, row)
                added.append((gp, row))
        time.sleep_ms(50)
        pins_taken = True
        bus = SoftI2C(scl=Pin(SCL_PIN), sda=Pin(SDA_PIN), freq=FREQ)
        print("Scanning I2C: SDA row %d, SCL row %d, %d Hz" % (SDA_ROW, SCL_ROW, FREQ))
        n = 0
        while True:
            scan_once(bus)
            n += 1
            if SCANS and n >= SCANS:
                break
            time.sleep_ms(RESCAN_MS)
    finally:
        if pins_taken:
            Pin(SDA_PIN, Pin.IN)
            Pin(SCL_PIN, Pin.IN)
            gpio_release_pin(SDA_PIN)
            gpio_release_pin(SCL_PIN)
        for a, b in reversed(added):
            disconnect(a, b)
        print("Done. Removed %d bridge(s)." % len(added))


if __name__ == "__main__":
    main()
