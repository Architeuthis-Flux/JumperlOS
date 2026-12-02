"""
Voltage logger - log one ADC channel to a CSV file, then print min/max/mean.

Each line of the CSV is "elapsed_ms,volts". The file goes in
/python_scripts/logs/ (created if missing) and is overwritten each run.

Needs wired: the ADC channel you pick must already be connected to what you
want to measure, OR set CONNECT_ROW to a row number and the script connects
the ADC to that row for the run.
Changes on the board: writes the log file. With CONNECT_ROW = None (the
default) it adds no connections and drives nothing. With CONNECT_ROW set it
adds that one bridge (only if it was not already there) and removes exactly
that bridge when it stops.
Stop: it stops by itself after SAMPLES readings; with SAMPLES = 0 it runs
until you press Ctrl+Q. Either way the file is closed and the summary printed.
"""

import os
import time

ADC_CHANNEL = 0        # 0-3: +-8 V, 4: 0-5 V
CONNECT_ROW = None     # e.g. 20 to connect the ADC to row 20 for this run
SAMPLES = 200          # 0 = until Ctrl+Q
INTERVAL_MS = 50       # time between samples
LOG_DIR = "/python_scripts/logs"
LOG_NAME = "voltage_log.csv"
FLUSH_EVERY = 20       # flush to flash every N samples (power-loss safety)
PRINT_EVERY = 10       # echo every Nth sample to the terminal; 0 = never


def main():
    adc_nodes = (ADC0, ADC1, ADC2, ADC3, ADC4)
    added = None
    f = None
    n = 0
    vmin = vmax = total = 0.0
    path = LOG_DIR + "/" + LOG_NAME
    try:
        if CONNECT_ROW is not None:
            adc = adc_nodes[ADC_CHANNEL]
            if not is_connected(adc, CONNECT_ROW):
                connect(adc, CONNECT_ROW)
                added = (adc, CONNECT_ROW)
                time.sleep_ms(50)
        try:
            os.mkdir(LOG_DIR)
        except OSError:
            pass  # already there
        try:
            f = open(path, "w")
        except OSError as e:
            print("Can't open %s (%s). Is the drive mounted on a computer?" % (path, e))
            return
        f.write("elapsed_ms,volts\n")
        print("Logging ADC%d to %s every %d ms%s" % (
            ADC_CHANNEL, path, INTERVAL_MS,
            "" if SAMPLES else " - Ctrl+Q to stop"))
        t0 = time.ticks_ms()
        while SAMPLES == 0 or n < SAMPLES:
            v = adc_get(ADC_CHANNEL)
            t = time.ticks_diff(time.ticks_ms(), t0)
            f.write("%d,%.4f\n" % (t, v))
            if n == 0:
                vmin = vmax = v
            vmin = min(vmin, v)
            vmax = max(vmax, v)
            total += v
            n += 1
            if FLUSH_EVERY and n % FLUSH_EVERY == 0:
                f.flush()
            if PRINT_EVERY and n % PRINT_EVERY == 0:
                print("%8d ms  %8.4f V" % (t, v))
            time.sleep_ms(INTERVAL_MS)
    finally:
        if f is not None:
            f.close()
        if added is not None:
            disconnect(added[0], added[1])
        if n:
            print("%d samples  min %.4f V  max %.4f V  mean %.4f V" % (
                n, vmin, vmax, total / n))
            print("Saved", path)


if __name__ == "__main__":
    main()
