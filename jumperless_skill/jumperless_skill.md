# Jumperless Skill for Large Language Models

> **Superseded.** The canonical Jumperless automation (Agent Skill + MCP
> server) now lives at
> [Architeuthis-Flux/Large-Breadboard-Model](https://github.com/Architeuthis-Flux/Large-Breadboard-Model).
> That repo has the maintained `SKILL.md`, progressive-disclosure `reference/`,
> the `scripts/jumperless.py` host helper (which now labels every USB port role
> via `detect --roles`, replacing `port_identify.py`), and the `mcp/` submodule.
> See also the docs hub: <https://docs.jumperless.org/07.5-automation/>.
> This file is kept for firmware-repo discoverability only and is not expanded.

This document describes how to interact with the Jumperless hardware using
MicroPython commands.  It's written as a **skill specification** for any LLM that
needs to build, test and debug circuits on real hardware via the Jumperless
breadboard.  The goal is to make it easy for a model to generate the correct
Python code, reason about connections, and verify results by interrogating the
board's state.  

> The Jumperless is controlled through a serial REPL running MicroPython.  All
> functions from the `jumperless` module are globally available, so example
> code can call `connect(1, 5)` without importing anything.

---

## Core Concepts

- **Nodes**: Each breadboard hole is a node numbered 1–60; there are also constants for rails, DACs, ADCs, GPIO pins, etc. Nodes may be specified by integer, string name ("d13"), or constant (D13).

  **Breadboard Mapping for DIP Chips**: The Jumperless breadboard is laid out like a standard half-size breadboard. For DIP ICs (like the 555 timer), one side of the chip typically uses nodes 1–4, and the other side (across the center gap) uses nodes 31–34. For example, a 555 timer placed across the gap would have:
    - Pin 1: node 1
    - Pin 2: node 2
    - Pin 3: node 3
    - Pin 4: node 4
    - Pin 5: node 31
    - Pin 6: node 32
    - Pin 7: node 33
    - Pin 8: node 34
  Always use this mapping for DIP chips unless your hardware setup is different.

- **Connections**:  Virtual jumpers are created with `connect(node1, node2)` and
  removed with `disconnect(node1, node2)` (or `disconnect(node1, -1)` to clear
  all).  `is_connected()` returns a truthy `ConnectionState` value. 

- **Context**:  The board has two connection modes – *global* (persisting after
  the Python session ends) and *python* (reverted when the interpreter exits).
  `context_get()` and `context_toggle()` manage this.

- **Slots**:  You can save and load connection sets using `nodes_save()`,
  `switch_slot()`, etc.  Useful when an LLM tries multiple circuit variants.

- **Measurements**:  ADC readings (`adc_get`), DAC control (`dac_set`), INA
  current/power meters (`ina_*`), and GPIO control let the model take
  measurements and stimulate the circuit.

- **Debugging**:  Helper functions such as `print_nets()`, `print_paths()`,
  `get_state()` return structured data for diagnostics.  The model can query
  this state and reason about mismatches between expected and actual wiring.

- **Probe & Clickwheel**:  Not usually needed for automated testing but
  available for manual interaction if the LLM directs a user to touch pads or
  press buttons.

---

## Recommended Workflow for LLMs


1. **Ask clarifying questions**:  When given a high-level task (“build a voltage divider”, “measure the resistance between pins”), first determine which nodes, rails, and measurement functions are appropriate.

2. **Look up example circuits and pin mapping**:  Before generating wiring code, search for a schematic or pinout diagram for the chip you want to use (e.g., 555 timer, op-amp, microcontroller). Figure out which breadboard nodes correspond to each pin on the chip, using the DIP mapping or your hardware setup.

3. **Save current state for quick tests**:  Before making changes, call `get_state()` and save the returned JSON string. This lets you restore the board to its previous configuration after your test.

4. **Plan wiring**:  Use `connect()` commands to lay out the circuit, using the correct node mapping for your chip. Include comments in code describing the intended schematic and pin assignments.

4. **Apply settings**:  Set DAC outputs, pull-ups, GPIO directions, etc., as needed.

5. **Measure & verify**:  Call `adc_get`, `ina_get_current`, or other functions to read values.  Compare results against expected ranges and raise an error or adjust the circuit if they diverge.

6. **Diagnose connections**:  If measurements are wrong, use `is_connected` or inspect `get_state()`/`print_nets()` to ensure the virtual jumpers match the intended schematic.  The LLM should articulate any discrepancies and suggest fixes.

7. **Restore previous state after testing**:  If you only want to test something temporarily, call `set_state(saved_json)` to restore the board to its original configuration. This is faster than manually disconnecting or clearing nodes.

8. **Cleanup**:  Remove any temporary connections (`disconnect` or `nodes_clear()`) to leave the board ready for the next task, or save the configuration to a slot if it's a reusable setup.

**Example for quick test workflow:**
```python
# Save current state
saved_json = get_state()

# Make temporary changes
connect(TOP_RAIL, 8)
connect(8, 7)
# ... (other test commands)

# Restore previous state
set_state(saved_json)
```

---

## Example LLM Prompts and Responses

> **Prompt:** *"Create a 1 kΩ + 2 kΩ voltage divider from TOP_RAIL to GND and
> read the voltage at the midpoint with ADC0."*

**Generated Code:**
```python
# connect top rail to resistor network
connect(TOP_RAIL, 1)          # one end of 1k resistor
connect(1, 2)                 # series connection to 2k resistor
connect(2, GND)               # bottom of divider
connect(1, ADC0)                 # connect midpoint to ADC0 (node 3)
# measure midpoint at node 1 using ADC0
v = adc_get(0)
print("divider voltage:", v)
```

> **Prompt:** *"Verify that D13 is connected to the top rail and, if not,
> report the unexpected net information."*

**Generated Code:**
```python
if not is_connected(D13, TOP_RAIL):
    print("Error: D13 not tied to TOP_RAIL")
    print_nets()
```

> **Prompt:** *"Automate connecting a 555 timer astable circuit and measure its output using Jumperless via USB serial."*

**Generated Code:**
```python
# 555 timer astable circuit wiring (node mapping assumed)
connect(TOP_RAIL, 8)      # VCC to pin 8
connect(TOP_RAIL, 4)      # VCC to pin 4 (RESET)
connect(GND, 1)           # GND to pin 1
connect(8, 7)             # R1: VCC to DISCH
connect(7, 6)             # R2: DISCH to THRS
connect(6, 1)             # C1: THRS to GND
connect(2, 6)             # TRIG to THRS
connect(5, 1)             # C2: CTRL to GND (optional)
connect(3, ADC0)          # OUT to ADC0 for measurement

# Measure output voltage at OUT (pin 3)
v = adc_get(0)
print(f"555 output voltage: {v}")
```

**Port discovery helper:**
Before running any automation you may wish to let the LLM determine which
physical serial port corresponds to which Jumperless function.  A helper
script is provided in this repository to perform that enumeration:

```shell
python jumperless_skill/port_identify.py
```

The script prints a JSON mapping of every available port, flags the ones that
look like Jumperless devices, and (when the OS supports it) reads the USB
interface descriptor so you know which port is “main”, “python_repl”,
“passthrough”, etc.  The same mapping is written to `jumperless_ports.json`
for the remainder of the session; later code can simply open that file and use
its contents when selecting a port.

```python
# example helper that uses the generated JSON
import json
ports = json.load(open('jumperless_ports.json'))
print('Jumperless devices:', [p for p,v in ports.items() if v['is_jumperless']])
```

**Automation Tip:**
To automate this from a host computer, use a Python script with `pyserial` to send these commands to the Jumperless REPL over USB. Example:
```python
import serial

# Ask the user which serial port has the Jumperless REPL
port = input('Enter the path of the Jumperless serial port (e.g. /dev/cu.usbmodemXYZ): ')
with serial.Serial(port, 115200, timeout=1) as ser:
    commands = '''
connect(TOP_RAIL, 8)
connect(TOP_RAIL, 4)
connect(GND, 1)
connect(8, 7)
connect(7, 6)
connect(6, 1)
connect(2, 6)
connect(5, 1)
connect(3, ADC0)
v = adc_get(0)
print("555 output voltage:", v)
'''
    for line in commands.strip().splitlines():
        ser.write((line + '\r\n').encode())
        # read and display any response from the board
        resp = ser.readline().decode(errors='ignore').strip()
        if resp:
            print(resp)
```

---

## The machine port (port 7)

The board's fourth USB serial port is a machine backchannel (USBSer3, the
fourth CDC interface). On macOS its name ends `JLV5port7`
(`/dev/cu.usbmodemJLV5port7`; `test/hil/port7.py` finds it with the glob
`/dev/cu.usbmodem*JLV5port7`). On Linux and Windows it is the last of the
board's four ports. Open it at 115200. It makes, removes and reroutes no
connection and changes no stored setting. It is not a Python prompt, though
one verb, `:fs`, starts MicroPython if it is not running and runs a directory
walk in it. Three verbs switch a stream of lines to it on and off:
`:oled:stream`, `:watch`, and `:padgate` (`:padgate:on` and `:padgate:off` set the run-time copy of
`debug.probing`; some of its lines print on the main terminal, not on this
port; the stored setting is not changed and takes over again when the config
is next saved or applied, or at a reboot).

- **A single character is answered at once**, with no echo: `N` gives the net
  list as JSON. A command that is not a read gives a `{"error":"blocked",...}`
  line.
- **A `:` line is echoed, then answered.** The board echoes the `:`, each
  character and `\r\n` when the line ends, then writes the reply. Send whole
  lines ending in `\n`. A bare `:` prints the help.
- **`:help` and `:cmds` list every verb** from the firmware's own table
  (`usbSer3_verbs[]` in `src/tubes/Ser3Backchannel.cpp`), so they are the
  list to trust over this page.
- **Which firmware.** `:gen`, `:paths`, `:watch`, the wait for sense taps in
  `:crossbar` and the other changes below are on the branch
  `port7-routing-reads`, in no release yet; they need firmware newer than
  5.7.11.5. A build of that branch still says 5.7.11.5 to `:ver`, so test the
  verb itself: older firmware answers
  `{"error":"unknown_verb","verb":"watch:routing:on"}` (and the same with
  `gen` or `paths`).
- **Not run on a board.** The port's rules (what `:watch` asks, when a line is
  due, what probe mode and the menus answer) are checked by a host program,
  `test/test_ser3_rules`. The bench checks in `test/hil/test_port7_reads.py`
  are written and compiled and have not been run.

### Routing reads

Each `:` reply below follows the echo of its line. `<n>` is the routing
generation: it moves each time the board rebuilds its routing and starts
again at 1 on boot, so compare it for "not equal", never "greater".

| Send | Reply |
|---|---|
| `N` | the net list, a JSON object with a `nets` list |
| `:ver` | `Jumperless firmware version: <version>` |
| `:gen` | `gen{<n>,<i>}`: `<i>` is `1` when the board is idle (core 2 has sent the routing to the chips) and `0` while it is still sending |
| `:paths` | three text blocks, `Bridge Array`, `Paths` and `Chip Status`, the same as `b` prints, with lines ending `\n\r`. Chip Status is printed from a copy taken between sense taps |
| `:crossbar` (or `:xbar`) | `xbar{12x8:<384 hex digits>}`: for each of the 12 chips, eight 4-digit words, one per Y line; bit x of a word is set when that Y line is connected to X line x. Taken between sense taps |

`:gen`, `xbar{}` and the JSON lines end `\r\n`. A sense tap (with the net
scan on) claims lanes as net 59 for about 1 ms; `:paths` and `:crossbar` wait
for the second core and copy again up to four times, so a reading is not
taken in the middle of one. A net 59 that still shows after that is a claim
that outlived its tap.

`b` and `n` are answered on this port too, from the main loop, and on
firmware with these changes they print nothing on the main terminal and mark
nothing. `:paths` is the read to use: it has no settings lines, and its Chip
Status is from a copy taken between sense taps, which `b`'s is not.

### The watch

`:watch:routing:on` makes the board write a line by itself when its routing
has changed, so a reader does not have to ask `:gen` again and again. One
topic exists, `routing`.

| Send | Reply |
|---|---|
| `:watch` | `{"watches":{"routing":"off"}}` (or `"on"`) |
| `:watch:routing` | `{"watch":"routing","state":"off","gen":<n>}`: the state; nothing changes |
| `:watch:routing:on` | `{"watch":"routing","state":"on","gen":<n>}` |
| `:watch:routing:off` | `{"watch":"routing","state":"off","gen":<n>}` |
| `:watch:<other>`, with or without a state | `{"error":"unknown_topic","topic":"<other>","topics":["routing"]}`, with `<other>` sent back in lower case |
| `:watch:routing:<other word>` | the `watch_usage` line below |
| nothing (the watch is on) | `changed{routing,<n>}` |

The `watch_usage` line, byte for byte:

```text
{"error":"watch_usage","fmt":":watch:<topic>:on|off","topics":["routing"]}
```

- **When `changed{routing,<n>}` is sent.** At the end of a pass of the port's
  service, after every inquiry that was waiting has been answered, when all
  of these hold: the watch is on, the generation is not the one last told,
  the board is idle (what `:gen`'s second number says), and the port's buffer
  has room for the whole line. Then the line is written and `<n>` is marked as
  told. `:watch:routing:on` marks the current generation as told, also when
  the watch was on already.
- So the line is never inside a reply and never between an echo and its
  reply; several rebuilds before the board goes idle give one line with the
  latest number; a line the buffer cannot take is tried again at the next
  pass. During an `:every` capture the port's service is held, so the line
  comes after `cap_end`.
- **What ends a watch.** `:watch:routing:off`; a reboot (it is off at boot);
  and a fall of port 7's DTR line, which is the host closing the port when it
  had raised DTR. DTR is read from the USB line state, not through the
  `ignore_dtr` setting. A host that never raises DTR keeps its watch until `:off`,
  but hears its lines only with `usb_cdc.ignore_dtr` on: by default the
  board drops what it writes to a port whose DTR is down. `:stop` cancels a capture and leaves the watch on. Whether Chrome
  raises DTR on open and drops it on close is not established.

### A worked exchange

`>` is what the host sends, `<` what the board writes. The numbers are made
up.

```text
> :watch:routing:on
< :watch:routing:on
< {"watch":"routing","state":"on","gen":41}
    (a connection is made on the board: from the terminal, the probe, a slot or a script)
< changed{routing,42}
> :paths
< :paths
< Bridge Array
< ...
< Chip Status
< ...
> :crossbar
< :crossbar
< xbar{12x8:...}
> :gen
< :gen
< gen{42,1}
```

The reading holds when that last `:gen` says idle at the number of the
`changed{}` line. If it says another number, the routing moved again while it
was read: read again (another `changed{}` line comes once the board is idle).
A reader that wants to notice a lost line or a board gone silent can still ask
`:gen` now and then; the lab's page asks it every 3 s while the board is
still.

### Probe mode, the menus and `busy`

On a V5 with these changes, the port is answered in probe mode and the menus,
where the main loop does not run. There it answers `N`, `:nets`, `:ver`,
`:gen`, `:paths`, `:crossbar`, `:xbar`, `:watch...` and `:stop`, and
`changed{}` lines still come. There `:paths` and `:crossbar` do not wait for
the second core, because the scan does not tap in probe mode or a menu (a
guide's one-shot tap during a menu can, and is not guarded against). Everything else (`b`, `n`, `.`, `:repeat`,
`:every`, `:bench`, `:help` and `:cmds` among it) is refused with one line:

```text
{"error":"busy","reason":"modal","inq":"<what was sent>","ok":["N",":nets",":ver",":gen",":paths",":crossbar",":xbar",":watch",":stop"]}
```

`inq` is the character sent, or `:` and the line as sent. There a `:` line is
waited for 25 ms from its last byte (2 s elsewhere), and a bare `:` shows no
help. Send whole lines: a host that trickles bytes can hold the probe longer.
A `:paths` reply is about 4 kB written between two probe ticks, and a host
that keeps the port open and stops reading stalls the probe, as it stalls the
main loop.

Which menus: only a menu printed on the main terminal without the columns view
and with line buffering on runs the main loop's own service of this port, and
there a verb off the short list is answered while the menu's list is
showing, and may be refused as busy on its option, node and yes/no screens. Every other menu (the columns view that
`K` opens on port 1, a menu shown on the board alone, a terminal menu with
line buffering off) gets the short list, as probe mode does. In an app or a
running script the port says nothing until it ends. Released firmware
(5.7.11.5 and before) says nothing in probe mode and the menus either. None of
this has been seen on a board.

---

## Debugging Strategies

- Use `get_state()` to capture a JSON snapshot and compare against an expected
  state stored in a regression test.  This is especially helpful when multiple
  connections should exist.

- When measuring with `adc_get`, first ensure the node is physically reachable
  by connecting it to a known voltage source via the DAC or rails.  Floating
  nodes yield unpredictable readings.

- For timing‑sensitive GPIO toggling, claim pins with `gpio_claim_pin()`
  before driving them and `gpio_release_pin()` afterward.

- Check bus voltages and currents with `ina_get_*` to detect short circuits or
  unpowered sections.

---

## Best Practices

- **Always convert high‑level descriptions to precise node numbers or
  constants.** Ambiguity leads to incorrect wiring.
- **Prefer named constants** (`DAC0`, `GPIO_1`, `TOP_RAIL`, etc.) for clarity
  and autocompletion support.
- **Keep sessions idempotent.**  A good LLM response includes code that leaves
  the board in a known state or documents its assumptions explicitly.
 **Handle errors gracefully.**  If a measurement call returns `None` or a
 value outside an expected range, the code should print a helpful message and
 optionally adjust the circuit.

 **Always connect ADC nodes to a voltage source or relevant signal before reading.**
 Attempting to read from an unconnected (floating) ADC node will yield unpredictable or invalid results. For example, connect the ADC to a rail, DAC, or output node before calling `adc_get()`.

- **Use context mode appropriately.**  By default, run in python context (the
  device resets on exit) unless persistence is desired.

---

## Skill Integration Notes

- This markdown file is consumed by the Jumperless agent at runtime.  When an
  LLM is asked to perform a circuit-building task, it should reference this
  document for API details and examples.
- The agent may append more examples over time or generate online help via the
  existing `help()` function from the MicroPython environment.

---

With this skill in place, an LLM should be capable of expressing test
procedures in natural language and translating them into concrete commands that
exercise the Jumperless hardware, then interpreting results to diagnose and
iterate on the design.
