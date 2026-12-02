"""
I-V curve tracer - sweep DAC1 across a part and print current vs voltage.

!!! THIS SCRIPT DRIVES VOLTAGE. It puts DAC1 (up to V_STOP volts) on ROW_A.
Unplug anything else from rows ROW_A..ROW_C before running it.

The current is read from a known resistor in series, not from the INA:
the INA reads about 0.76 mA per volt of bus voltage even with nothing
flowing (see the "Measuring a part" docs page), which swamps small parts.

Needs wired (three rows, one part, one resistor):
    ROW_A: part's positive lead (anode for a diode/LED)
    ROW_B: part's other lead AND one leg of R_SENSE
    ROW_C: the other leg of R_SENSE
The script routes DAC1 -> ROW_A, ROW_C -> GND, and ADC0/1/2 onto ROW_A/B/C.
DAC1 and ADC0-ADC2 should not be in use by anything else.
Changes on the board: drives DAC1 and adds the five bridges above (only the
ones not already there). On exit: DAC1 goes to 0 V, exactly those bridges
are removed, then DAC1 is put back to the setpoint it had before. The DAC
setpoint is never saved to the config.
Stop: the sweep ends by itself at V_STOP or I_MAX_MA. Ctrl+Q stops it early
and still runs the cleanup.
"""

import time

ROW_A = 20
ROW_B = 21
ROW_C = 22
R_SENSE = 1000.0    # ohms between ROW_B and ROW_C; measure it if you can
V_START = 0.0
V_STOP = 5.0        # DAC1 volts at the end of the sweep (max 8)
V_STEP = 0.1
SETTLE_MS = 30      # wait after each step before reading
I_MAX_MA = 10.0     # stop when the part draws this much (protects LEDs)
PLOT = True         # also draw the curve on the OLED if one is there


def read3():
    return adc_get(0), adc_get(1), adc_get(2)


def main():
    old_dac = dac_get(DAC1)
    added = []
    w = h = 0
    try:
        for a, b in ((DAC1, ROW_A), (ROW_C, GND), (ADC0, ROW_A),
                     (ADC1, ROW_B), (ADC2, ROW_C)):
            if not is_connected(a, b):
                connect(a, b)
                added.append((a, b))
        dac_set(DAC1, 0.0, False)
        time.sleep_ms(100)
        # zero-current offset between the two resistor-side ADCs
        _, b0, c0 = read3()
        offset = b0 - c0

        if PLOT:
            w, h = oled_get_framebuffer_size()[:2]
            if w:
                oled_clear(False)

        print("DRIVING DAC1 %.2f..%.2f V into row %d" % (V_START, V_STOP, ROW_A))
        print("%8s %8s %10s" % ("DAC V", "part V", "I mA"))
        steps = int((V_STOP - V_START) / V_STEP + 0.5) + 1
        for k in range(steps):
            vset = V_START + k * V_STEP
            dac_set(DAC1, vset, False)
            time.sleep_ms(SETTLE_MS)
            a, b, c = read3()
            v_part = a - b
            i_ma = (b - c - offset) / R_SENSE * 1000.0
            print("%8.2f %8.3f %10.4f" % (vset, v_part, i_ma))
            if w:
                x = int(v_part / V_STOP * (w - 1))
                y = (h - 1) - int(i_ma / I_MAX_MA * (h - 1))
                if 0 <= x < w and 0 <= y < h:
                    oled_set_pixel(x, y, 1)
                    oled_show()
            if i_ma >= I_MAX_MA:
                print("Reached I_MAX_MA, stopping the sweep.")
                break
    finally:
        dac_set(DAC1, 0.0, False)
        for a, b in reversed(added):
            disconnect(a, b)
        dac_set(DAC1, old_dac, False)
        print("DAC1 back to %.2f V, %d bridge(s) removed." % (old_dac, len(added)))


if __name__ == "__main__":
    main()
