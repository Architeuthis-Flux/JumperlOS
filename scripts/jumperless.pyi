"""
Type stub for Jumperless MicroPython Module
============================================

This file provides type hints and autocomplete support for the jumperless module.
All functions and constants are available globally without needing to import.

Arguments are positional only (a keyword argument raises TypeError), which is
why the signatures end in '/'. The exceptions are usb_audio_setup(),
oled_print(), oled_add_text() and oled_add_shape(), which take keywords.
"""

from typing import Callable, Dict, List, Optional, Tuple, Union, overload

# === Custom Types ===

class GPIOState:
    """GPIO state: HIGH, LOW, or FLOATING"""
    def __bool__(self) -> bool: ...
    def __int__(self) -> int: ...
    def __float__(self) -> float: ...
    def __str__(self) -> str: ...

class GPIODirection:
    """GPIO direction: INPUT or OUTPUT"""
    def __bool__(self) -> bool: ...
    def __int__(self) -> int: ...
    def __float__(self) -> float: ...
    def __str__(self) -> str: ...

class GPIOPull:
    """GPIO pull state: prints PULLUP, PULLDOWN, NO_PULL or BUS_KEEPER (int() 1, -1, 0, 2)"""
    def __bool__(self) -> bool: ...
    def __int__(self) -> int: ...
    def __float__(self) -> float: ...
    def __str__(self) -> str: ...

class ConnectionState:
    """Connection state: CONNECTED or DISCONNECTED"""
    def __bool__(self) -> bool: ...
    def __int__(self) -> int: ...
    def __float__(self) -> float: ...
    def __str__(self) -> str: ...

class ProbeButton:
    """Probe button state: CONNECT, REMOVE, or NONE"""
    def __bool__(self) -> bool: ...
    def __int__(self) -> int: ...
    def __float__(self) -> float: ...
    def __str__(self) -> str: ...

class ProbePad:
    """Probe pad: numbered pads (1-60) or special pads"""
    def __bool__(self) -> bool: ...
    def __int__(self) -> int: ...
    def __float__(self) -> float: ...
    def __str__(self) -> str: ...
    def __eq__(self, other) -> bool: ...
    def __ne__(self, other) -> bool: ...
    def __add__(self, other: Union[int, str]) -> Union[int, str]: ...
    def __radd__(self, other: Union[int, str]) -> Union[int, str]: ...
    def __sub__(self, other: int) -> int: ...
    def __rsub__(self, other: int) -> int: ...
    def __mul__(self, other: int) -> int: ...
    def __rmul__(self, other: int) -> int: ...
    def __floordiv__(self, other: int) -> int: ...
    def __rfloordiv__(self, other: int) -> int: ...
    def __mod__(self, other: int) -> int: ...
    def __rmod__(self, other: int) -> int: ...
    def __lt__(self, other: int) -> bool: ...
    def __le__(self, other: int) -> bool: ...
    def __gt__(self, other: int) -> bool: ...
    def __ge__(self, other: int) -> bool: ...

class Node:
    """Node object for hardware connections"""
    def __bool__(self) -> bool: ...
    def __int__(self) -> int: ...
    def __float__(self) -> float: ...
    def __str__(self) -> str: ...
    def __eq__(self, other) -> bool: ...
    def __ne__(self, other) -> bool: ...

# Type aliases for function parameters
NodeRef = Union[int, str, Node]
DACChannel = Union[int, NodeRef]
ADCChannel = int
INASensor = int
GPIOPin = Union[int, Node]
PWMPin = Union[int, Node]

# === DAC Functions ===

def dac_set(channel: DACChannel, voltage: float, save: bool = True, /) -> None:
    """Set DAC output voltage (-8.0 to 8.0V)

    Args:
        channel: 0-3, or DAC0, DAC1, TOP_RAIL, BOTTOM_RAIL
        voltage: Output voltage in volts (-8.0 to 8.0)
        save: Save to config file (default: True)
    """

def dac_get(channel: DACChannel, /) -> float:
    """Get DAC output voltage

    Args:
        channel: 0-3, or DAC0, DAC1, TOP_RAIL, BOTTOM_RAIL

    Returns:
        Current voltage setting in volts
    """

set_dac = dac_set
get_dac = dac_get

# === ADC Functions ===

def adc_get(channel: ADCChannel, /) -> float:
    """Read ADC input voltage

    Args:
        channel: int 0-7 (0-3: +-8 V, 4: 0-5 V, 5: probe pad sense, 7: probe tip).
                 Pass the number, not the ADC0 node constant.

    Returns:
        Measured voltage in volts
    """

get_adc = adc_get

# === INA Current/Power Monitor Functions ===

def ina_get_current(sensor: INASensor, /) -> float:
    """Read current in amperes"""

def ina_get_voltage(sensor: INASensor, /) -> float:
    """Read bus voltage in volts (same as ina_get_bus_voltage)"""

def ina_get_bus_voltage(sensor: INASensor, /) -> float:
    """Read bus voltage"""

def ina_get_power(sensor: INASensor, /) -> float:
    """Read power in watts"""

get_ina_current = ina_get_current
get_ina_voltage = ina_get_voltage
get_ina_bus_voltage = ina_get_bus_voltage
get_ina_power = ina_get_power
get_current = ina_get_current
get_voltage = ina_get_voltage
get_bus_voltage = ina_get_bus_voltage
get_power = ina_get_power

# === GPIO Functions ===

def gpio_set(pin: GPIOPin, value: Union[bool, int, str, GPIOState], /) -> None:
    """Set GPIO pin state (HIGH/LOW)"""

def gpio_get(pin: GPIOPin, /) -> GPIOState:
    """Read GPIO pin state (returns HIGH/LOW/FLOATING)"""

def gpio_set_dir(pin: GPIOPin, direction: Union[bool, int, str, GPIODirection], /) -> None:
    """Set GPIO pin direction: True/OUTPUT/'OUTPUT' or False/INPUT/'INPUT'. Ints use 0 = OUTPUT, 1 = INPUT."""

def gpio_get_dir(pin: GPIOPin, /) -> GPIODirection:
    """Get GPIO pin direction (returns INPUT or OUTPUT)"""

def gpio_set_pull(pin: GPIOPin, pull: Union[int, bool, str, GPIOPull], /) -> None:
    """Set pull: 1 or 'PULLUP', -1 or 'PULLDOWN', 0 or 'NO_PULL', 2 or 'BUS_KEEPER'"""

def gpio_get_pull(pin: GPIOPin, /) -> GPIOPull:
    """Get GPIO pull state (prints PULLUP, PULLDOWN, NO_PULL or BUS_KEEPER)"""

# GPIO Aliases
set_gpio = gpio_set
get_gpio = gpio_get
set_gpio_dir = gpio_set_dir
get_gpio_dir = gpio_get_dir
set_gpio_pull = gpio_set_pull
get_gpio_pull = gpio_get_pull

def gpio_set_read_floating(pin: GPIOPin, enabled: bool, /) -> None:
    """Enable/disable floating detection in the background GPIO scan (LED/OLED readout). gpio_get() is not affected."""

def gpio_get_read_floating(pin: GPIOPin, /) -> bool:
    """Get whether the background GPIO scan does floating detection on this pin"""

set_gpio_read_floating = gpio_set_read_floating
get_gpio_read_floating = gpio_get_read_floating

def gpio_claim_pin(pin: GPIOPin, /) -> None:
    """Claim pin for timing-critical use. Pass GPIO_1..GPIO_8 or 20-27 (plain 1-10 are read as RP pin numbers here)."""

def gpio_release_pin(pin: GPIOPin, /) -> None:
    """Release a previously claimed pin (GPIO_1..GPIO_8 or 20-27, as for gpio_claim_pin())"""

def gpio_release_all_pins() -> None:
    """Release all claimed GPIO pins"""

# === PWM Functions ===

def pwm(pin: PWMPin, frequency: float = 1.0, duty_cycle: float = 0.5, /) -> None:
    """Setup PWM on GPIO pin (pins 1-8 only)

    Args:
        pin: GPIO pin 1-8, or GPIO_1..GPIO_8
        frequency: 0.01 Hz to 62.5 MHz (default 1.0 Hz)
        duty_cycle: 0.0 to 1.0 (default 0.5 = 50%)
    """

def pwm_set_duty_cycle(pin: PWMPin, duty_cycle: float, /) -> None:
    """Set PWM duty cycle (0.0 to 1.0)"""

def pwm_set_frequency(pin: PWMPin, frequency: float, /) -> None:
    """Set PWM frequency (0.01 Hz to 62.5 MHz); starts PWM if it is not running"""

def pwm_stop(pin: PWMPin, /) -> None:
    """Stop PWM on pin"""

# PWM Aliases
set_pwm = pwm
set_pwm_duty_cycle = pwm_set_duty_cycle
set_pwm_frequency = pwm_set_frequency
stop_pwm = pwm_stop

# === Waveform Generator Functions ===

def wavegen_set_output(output: DACChannel, /) -> None:
    """Set wavegen output: DAC0, DAC1, TOP_RAIL, BOTTOM_RAIL, or 0-3 (default DAC1)"""

def wavegen_set_freq(hz: float, /) -> None:
    """Set frequency in Hz (values <= 0 become 0.0001; default 100 Hz)"""

def wavegen_set_wave(shape: Union[int, str], /) -> None:
    """Set waveform shape: SINE, TRIANGLE, SAWTOOTH/RAMP, SQUARE (ARBITRARY raises NotImplementedError)"""

def wavegen_set_sweep(start_hz: float, end_hz: float, seconds: float, /) -> None:
    """Store sweep parameters (not implemented yet: no sweep runs)"""

def wavegen_set_amplitude(vpp: float, /) -> None:
    """Set amplitude in volts peak-to-peak (default 3.3 Vpp)"""

def wavegen_set_offset(v: float, /) -> None:
    """Set DC offset in volts (default 1.65 V)"""

def wavegen_start(run: bool = True, /) -> None:
    """Start waveform generation"""

def wavegen_stop() -> None:
    """Stop waveform generation"""

def wavegen_get_output() -> int:
    """Get current output channel: 0 DAC0, 1 DAC1, 2 TOP_RAIL, 3 BOTTOM_RAIL"""

def wavegen_get_freq() -> float:
    """Get current frequency in Hz"""

def wavegen_get_wave() -> int:
    """Get current waveform"""

def wavegen_get_amplitude() -> float:
    """Get current amplitude in volts peak-to-peak"""

def wavegen_get_offset() -> float:
    """Get current offset in volts"""

def wavegen_is_running() -> bool:
    """Check if wavegen is active"""

# Wavegen Aliases
set_wavegen_output = wavegen_set_output
set_wavegen_freq = wavegen_set_freq
set_wavegen_wave = wavegen_set_wave
set_wavegen_sweep = wavegen_set_sweep
set_wavegen_amplitude = wavegen_set_amplitude
set_wavegen_offset = wavegen_set_offset
start_wavegen = wavegen_start
stop_wavegen = wavegen_stop
get_wavegen_output = wavegen_get_output
get_wavegen_freq = wavegen_get_freq
get_wavegen_wave = wavegen_get_wave
get_wavegen_amplitude = wavegen_get_amplitude
get_wavegen_offset = wavegen_get_offset

# === USB Audio (UAC2 microphone streaming the ADCs to the host) ===

def usb_audio_setup(left: int = 0, right: int = 1, full_scale: Optional[float] = None,
                    dc_block: bool = True) -> bool:
    """Pick the ADC channels (distinct, from 0-4 and 6) and the input volts that map to
    PCM full scale (0.05-20.0; None keeps the current value), then enable the mic.
    Takes keywords. If the mic is not advertised yet, every CDC port drops for ~2 s."""

audio_setup = usb_audio_setup

def usb_audio_enable() -> bool:
    """Add the UAC2 microphone to the USB config and re-enumerate (~2 s CDC drop).
    True on success or if already enabled. False on the OG."""

def usb_audio_disable() -> bool:
    """Remove the microphone and re-enumerate (~2 s CDC drop) if it was enabled."""

usb_audio_teardown = usb_audio_disable

def usb_audio_is_enabled() -> bool:
    """True if the mic is currently advertised in the USB descriptor"""

def usb_audio_active() -> bool:
    """True while the host has the input device open and frames are flowing"""

def usb_audio_status() -> Dict:
    """Dict: enabled, streaming, host_open, left, right, full_scale, dc_block, sample_rate,
    pending_rate, frames_sent, fifo_overflow, adc_overrun, late_irq, resyncs,
    probe_pauses, claim_fail, init_fail"""

audio_status = usb_audio_status

def usb_audio_set_range(volts: float, /) -> bool:
    """Set full scale, 0.05-20.0 V (ValueError otherwise). Applies immediately, not saved."""

def usb_audio_set_rate(hz: int, /) -> bool:
    """Set the sample rate: 8000, 9600, 12000, 16000, 24000 or 48000 (default 16000).
    Deferred until the host closes the mic if it is open. Not saved."""

def usb_audio_save() -> bool:
    """Save the enabled flag, channels, rate, full_scale and dc_block to the [usb_audio] config"""

# === Node Connection Functions ===

def node(name_or_id: Union[str, int, Node], /) -> Node:
    """Create a node object from string name or integer ID"""

def connect(node1: NodeRef, node2: NodeRef, duplicates: int = -1, /) -> None:
    """Connect two nodes

    Args:
        node1, node2: Nodes to connect (int, string, or Node constant)
        duplicates: Duplicate connection behavior (default: -1)
            -1: Use the config default for this kind of connection ([routing] stack_*)
            0: Force exactly 0 duplicates (remove any existing duplicates)
            1+: Force exactly N duplicates (add/remove connections to reach count)

    Example:
        connect(1, 5)        # Use the config default
        connect(1, 5, 0)     # Ensure no duplicate paths exist
        connect(1, 5, 2)     # Force exactly 2 duplicate paths
    """

def disconnect(node1: NodeRef, node2: NodeRef, /) -> None:
    """Disconnect two nodes (set node2 to -1 to disconnect all from node1)"""

def fast_connect(node1: NodeRef, node2: NodeRef, duplicates: int = -1, /) -> None:
    """Connect two nodes with a minimal immediate reroute (no parallel/duplicate
    paths, no net-colour rebuild). Lower latency than connect(); the bridge gets a
    single path until the next normal refresh.

    Args:
        node1, node2: Nodes to connect (int, string, or Node constant)
        duplicates: Same behavior as connect() (default: -1)
    """

def fast_disconnect(node1: NodeRef, node2: NodeRef, /) -> None:
    """Disconnect two nodes with the same minimal immediate reroute as fast_connect()

    Args:
        node1, node2: Nodes to disconnect
    """

def nodes_clear() -> None:
    """Clear all connections"""

def is_connected(node1: NodeRef, node2: NodeRef, /) -> ConnectionState:
    """Check if nodes are connected (returns CONNECTED or DISCONNECTED; truthy only for a direct bridge)"""

def nodes_save(slot: int = -1, /) -> int:
    """Save connections to slot (default: current slot)

    Returns:
        Slot number that was saved to
    """

def nodes_discard() -> None:
    """Revert to the state at the start of this MicroPython session"""

def nodes_has_changes() -> bool:
    """Check if there are unsaved changes"""

# === Undo / Redo / History ===

def undo() -> bool:
    """Undo the last change in the active slot (always False on the OG)"""

def redo() -> bool:
    """Redo the last undone change (always False on the OG)"""

def history_position() -> int:
    """0 = at the head; -N after N undos (0 on the OG)"""

def history_size() -> int:
    """Transactions recorded for the active slot, excluding the redo tail (0 on the OG)"""

def history_label(offset: int = 0, /) -> str:
    """Label of a history step: 0 = the step the next undo would revert, -1 = one before,
    +1 = the step the next redo would apply. '' if none (or on the OG)."""

def history_jump(position: int, /) -> bool:
    """Undo/redo step by step to position (history_position() coordinates: 0 or negative)"""

def history_snapshot() -> bool:
    """Take a history snapshot. False when snapshot storage is not allocated (always on the OG)."""

def history_snapshot_count() -> int:
    """Number of history snapshots"""

# === Net Information Functions ===

def get_net_name(netNum: int, /) -> Optional[str]:
    """Get the name of a net"""

def set_net_name(netNum: int, name: Optional[str], /) -> None:
    """Set a custom net name (pass None or empty string to reset)"""

def get_net_color(netNum: int, /) -> int:
    """Get net color as 0xRRGGBB hex value"""

def get_net_color_name(netNum: int, /) -> str:
    """Get net color as human-readable string"""

@overload
def set_net_color(netNum: int, r: int, g: int, b: int, /) -> bool: ...
@overload
def set_net_color(netNum: int, color: Union[str, int, tuple, list], /) -> bool:
    """Set net color by name, hex string, 0xRRGGBB int, (r, g, b), or r, g, b

    Takes exactly 2 or 4 arguments; 3 arguments raise ValueError.

    Args:
        netNum: Net number
        color: Color name ("red", "blue"), hex string ("#FF0000"), 0xRRGGBB int,
               or an (r, g, b) tuple/list
        r, g, b: RGB values (0-255), in place of color

    Returns:
        True on success, False on failure
    """

def get_num_nets() -> int:
    """Get the number of nets, including net 0 and the reserved nets; valid net numbers are 0..get_num_nets()-1"""

def get_num_bridges() -> int:
    """Get number of bridges"""

def get_net_nodes(netNum: int, /) -> str:
    """Get comma-separated list of nodes in a net"""

def get_bridge(bridgeIdx: int, /) -> Optional[Tuple[int, int, int]]:
    """Get bridge info as tuple (node1, node2, duplicates), or None for an invalid index"""

def get_net_info(netNum: int, /) -> Optional[Dict[str, Union[str, int]]]:
    """Get full net info as dict with keys: name, number, color, color_name, nodes (None outside 0..59)"""

# Net Info Aliases
net_name = get_net_name
net_info = get_net_info

def get_all_nets() -> List[Dict[str, Union[str, int]]]:
    """Get list of all nets with full info"""

def set_net_color_hsv(netNum: int, h: float, s: float = -1, v: float = -1, /) -> bool:
    """Set net color using HSV color space (auto-detects 0.0-1.0 vs 0-255 range)

    Args:
        netNum: The net number
        h: Hue value (0.0-1.0 or 0-255, auto-detected based on value)
        s: Saturation (0.0-1.0 or 0-255, default: max saturation if not provided)
        v: Value/brightness (0.0-1.0 or 0-255, default: 32 for reasonable brightness)

    Returns:
        True on success, False on failure

    Example:
        set_net_color_hsv(6, 0.0)           # Red at default brightness
        set_net_color_hsv(1, 0.33)          # Green
        set_net_color_hsv(2, 0.66, 1.0, 1.0)  # Blue at max brightness
    """

# === Path Query Functions ===

def get_num_paths(include_duplicates: bool = True, /) -> int:
    """Get the number of routing paths

    Args:
        include_duplicates: If True, count all paths. If False, count only primary paths.

    Returns:
        Number of paths

    Example:
        total = get_num_paths()           # All paths including duplicates
        primary = get_num_paths(False)    # Only primary paths
    """

def get_path_info(path_idx: int, /) -> Optional[Dict]:
    """Get detailed routing path information

    Args:
        path_idx: Path index (0 to get_num_paths(False)-1)

    Returns:
        Dict with keys: node1, node2, net, chips, x, y, duplicate
        Returns None if index is invalid

    Example:
        path = get_path_info(0)
        if path:
            print(f"Path from {path['node1']} to {path['node2']}")
    """

def get_all_paths() -> List[Dict]:
    """Get all routing paths as a list of dicts

    Returns:
        List of path dicts, same format as get_path_info()

    Example:
        for path in get_all_paths():
            print(f"{path['node1']} -> {path['node2']}")
    """

def get_path_between(node1: Union[int, Node], node2: Union[int, Node], /) -> Optional[Dict]:
    """Query the routing path between two specific nodes

    Args:
        node1, node2: Nodes to query path between

    Returns:
        Path dict if found, None otherwise

    Example:
        path = get_path_between(1, 5)
        if path:
            print(f"Route uses chips: {path['chips']}")
    """

# === Net Current Scan (background voltage/current sensing) ===

def get_node_voltage(node: Union[int, str, Node], /) -> Optional[float]:
    """Get the voltage of a routed node measured by the background net
    voltage scan (enabled by [display] net_currents / the 'i' command)

    Args:
        node: Node number, name, or node object (e.g. 15, "D2", TOP_RAIL)

    Returns:
        Voltage in volts, or None when the scan has no fresh sample
        (scan disabled, node not routed, or the node is floating)

    Example:
        v = get_node_voltage(15)
        if v is not None:
            print(f"Row 15 sits at {v:.2f} V")
    """

node_voltage = get_node_voltage

def get_net_current(netNum: int, /) -> Optional[Dict]:
    """Get the current flowing in a net's dominant path

    Args:
        netNum: Net number (1 to get_num_nets()-1)

    Returns:
        Dict with keys: current_mA (magnitude), voltage (midpoint),
        from_node, to_node (conventional current flows from -> to).
        None when the scan has no data for this net.

    Example:
        info = get_net_current(4)
        if info:
            print(f"{info['current_mA']:.2f} mA from {info['from_node']} to {info['to_node']}")
    """

net_current = get_net_current

def get_path_current(path_idx: int, /) -> Optional[float]:
    """Get the signed current through one routing path

    Args:
        path_idx: Path index (same index space as get_path_info())

    Returns:
        Current in mA; positive means conventional current flows
        node1 -> node2 (matching get_path_info() fields).
        None when the scan has no data for this path.

    Example:
        i = get_path_current(0)
        if i is not None:
            print(f"Path 0 carries {abs(i):.2f} mA")
    """

path_current = get_path_current

# === Slot Management ===

def switch_slot(slot: int, /) -> int:
    """Switch to a different slot (0-7)

    Returns:
        Previous slot number
    """

def CURRENT_SLOT() -> int:
    """Current active slot number (0-7; 99 in the python context, -2 when a file
    context is active). A function: call it, CURRENT_SLOT()."""

# === Projects and Parts (guided placement) ===

def load_project(name_or_path: str, /) -> bool:
    """Load a project, or any slot YAML, into the live state

    THE TWO FORMS MEAN DIFFERENT THINGS.

    A NAME ("555") begins or re-opens a RUN of that project: it opens
    /projects/555/555_run.yaml, or creates it as a copy of the project's wiring
    when there is no run yet, and makes it the active context. There is ONE run
    file per project and it is reused - a later `new` overwrites it rather than
    piling up numbered files. Load only - the guide and the companion script
    are `z`'s job.
    This is deliberately NOT the shipped /projects/555/wiring.yaml: that file
    is a read-only TEMPLATE, and adopting it as an auto-saving context is what
    used to rewrite projects without their guide:/meta: sections.

    A PATH (anything containing '/') is loaded literally through the same
    adopting loader the Files browser uses: bridges, nets, power and any
    `parts:` section are applied and routed immediately, and that file becomes
    the active context. Use this for a run file, a slot file, or a
    hand-written YAML. A project template loads this way too, but stays
    read-only - saves to it are refused.

    Args:
        name_or_path: "555" -> begin/re-open a run of project 555.
                      Anything containing '/' is used as a literal path.

    Returns:
        True on success, False otherwise (the reason is printed)

    Example:
        load_project("555")                         # run file, active context
        load_project("/projects/555/555_run.yaml")  # that file, literally
        load_project("/slots/slot3.yaml")           # any slot YAML
    """

def place_part(name: str, row: int, pins_json: str, footprint: str = "",
               type: str = "", value: str = "", part_id: str = "", /) -> int:
    """Place a part and expand its pins into bridges

    Args:
        name: Part name, 1-15 characters, unique (remove_part first to replace)
        row: Breadboard row of pin 1. Plain SIP is legal on either half
             (1-60); a DIP's pin 1 (the dot/notch) MUST be on the bottom half
             (31-60) - real chips sit that way; axial2's pin 1 MUST be on the
             top half (1-30) so pin 2 (row+30) lands across the ravine.
        pins_json: Pins map, e.g.
            '{"A": {"pin": 1, "connect": "GND"}, "B": {"pin": 2, "connect": 7}}'
            pin:     1-based physical pin, placed by the footprint geometry
            offset:  same-side offset from row (wins over pin: when >= 0)
            connect: row 1-60 or a node name (GND, TOP_RAIL, DAC0, ...);
                     omit it to let the leg occupy the hole with no bridge
            class:   "signal" (default), "power", "gnd" or "nc"
        footprint: "dip8" / "sip2" / "axial2" - default "" infers a SIP strip
                   sized from the highest pin/offset listed. axial2 is always
                   exactly 2 pins: pin 1 = row, pin 2 = row+30 (the default
                   footprint for 2-leg parts like resistors/diodes, straddling
                   the ravine; radial parts like caps/LEDs use sip2 instead).
        type: Optional part type (resistor|capacitor|diode|led|bjt|fet|ic)
        value: Optional value string ("10k", "NE555")
        part_id: Optional library part id; placing the same part_id at the same
                 row and footprint again replaces the old one

    Returns:
        0 on success, -1 on failure (the reason is printed)

    Example:
        place_part("U9", 5, '{"A": {"pin": 1, "connect": "GND"}, '
                            '"B": {"pin": 2, "connect": 7}}')
        place_part("U1", 35, '{"GND": {"pin": 1, "connect": "GND"}}',
                   "dip8", "ic", "NE555")
        place_part("R1", 10, '{"A": {"pin": 1, "connect": "TOP_RAIL"}, '
                             '"B": {"pin": 2, "connect": 6}}', "axial2")
    """

def remove_part(name: str, /) -> int:
    """Remove a part: its expansion bridges, its {NAME}_{PIN} net names and its entry

    Returns:
        0 on success, -1 when there is no part with that name
    """

def list_parts() -> List[Dict]:
    """List the parts in the loaded state

    Returns:
        A list of dicts:
        {'name', 'type', 'value', 'row', 'footprint', 'placed', 'placement',
         'measured', 'pins': {PIN: {'node', 'connect', 'class'}}}
        'node' is the resolved breadboard node for the leg (-1 if off-board),
        'connect' is the node it bridges to (-1 for none).

        'measured' is ohms: what a guided build's continuity check actually
        read across this part, or 0.0 if it was never measured. It is the real
        component instead of the file's nominal 'value', which is what a
        companion script wants when it computes anything from the circuit -
        so read `p['measured'] or parse(p['value'])`, in that order. It lives
        in RAM only, so it is 0.0 after a reboot or in a resumed guide, and
        the 'value' fallback is not optional.

        'placement' is 'expanded', 'compact' or 'custom', and it is the mode
        every 'node' above was resolved through:
          expanded  legs sit at the footprint rows and a bridge runs to each
                    'connect' endpoint (the default)
          compact   a leg whose 'connect' is a real hole row (1-60 or a rail)
                    sits IN that hole, so 'node' == 'connect' and no bridge
                    exists for it - the breadboard-native shape
          custom    expanded geometry at a row the user moved the part to
        Without it a compact leg is indistinguishable from an expanded one
        that happens to have landed on the same row.

    Example:
        for p in list_parts():
            print(p['name'], p['footprint'], p['placement'],
                  'placed' if p['placed'] else 'pending')
    """

def remove_part_pin(name: str, pin: str, row: int = -1, /) -> int:
    """Take one leg off a placed part (its bridge, its net name). Removing the last
    leg removes the part. row picks between two pins with the same name. 0 / -1."""

def parts_clear() -> int:
    """Remove every placed part. Returns how many."""

# --- The part library (built into the firmware; works on both boards) ---

def partdb_list(cls: str | None = None, /) -> list[str]:
    """Ids of every part in the library. cls narrows it: "LOGIC", "ANALOG", "DISCRETE",
    "TRANSISTOR", "DISPLAY", "MODULE" (any case); any other string raises ValueError."""

def partdb_find(name: str, /) -> dict | None:
    """One library part by id or alias, case-insensitive, or None. Keys include id, name,
    desc, class, subclass, package, placeable, pins, roles (and aliases, value, driver,
    i2c, whoami, fingerprint, vectors, vec_supply, icc, vec when the part has them)."""

def partdb_i2c(addr: int, /) -> list[str]:
    """Ids of the library parts that answer at that I2C address (0-127), the one the
    firmware would ask first listed first."""

def partdb_place(id: str, rows: int | list[int], /) -> str | None:
    """Place a library part, as Parts > Place Part does. rows: pin 1's row; or [top, bottom]
    for a two-lead part (rows n and n+30); or one row per pin in partdb_find(id)["pins"]
    order. Returns the placed part's name (for remove_part/part_test), or None if refused."""

# --- The parts tester (V5 only: on the OG these measure nothing and report status -2) ---
# status: 0 ok, -1 bad arguments, -2 busy/OG, -3 too much wiring on those rows,
# -4 a row reads powered, -5 no free routable GPIO, -6 no clean ADC lane,
# -7 crossbar refused a connection. Refusal reasons print on the main serial port.
# Measuring calls briefly lift wiring on the rows they measure, then restore it.

def parts_scan(place: bool = False, wire: bool = False, /) -> dict:
    """Parts > Auto Scan: lifts all wiring (restored after), about 30 s on a full board.
    Keys: status, seconds, hits, flags (60 ints), lines, placed, found (list of dicts with
    a kind of "part"/"chip"/"i2c"/"display"/"module"). parts_scan(True) adds and identifies parts."""

def part_test(name: str, assign: bool = False, /) -> dict | None:
    """Parts > Test Part on one placed part; None if nothing by that name is placed.
    kind: "part", "seated", "chip", "display" or "unsupported". part_test(name, True): a generic
    IC whose vectors match a library part is replaced by it (key assigned)."""

def part_measure(row1: int, row2: int, row3: int = -1, /) -> dict:
    """Identify the part on those rows: type, confidence, value, value2, rows, roles,
    color (LEDs), degraded, status, lifted, plus screen (2 rows) or map (3 rows)."""

def part_identify(row1: int, row2: int, row3: int = -1, /) -> str:
    """The same measurement as part_measure() as one line of text ("type=RESISTOR conf=0.90 ...")"""

def part_resistance(row_a: int, row_b: int, /) -> dict:
    """Four-wire resistance: status, measured (0 above roughly 90k), ohms, linearity, lifted"""

def part_capacitance(row_a: int, row_b: int, /) -> dict:
    """Capacitance (roughly 5 nF and up): status, present, farads (0.0 = present but
    unmeasured), tau_ms, lifted"""

def part_iv(row_a: int, row_b: int, mA: float, v_max: float = 5.5, /) -> dict:
    """One I-V point: drive row_a until mA (0-10) flows or the drive reaches v_max (at most
    6.5). Keys: status, reached, volts, mA, lifted."""

def part_identify_chip(base_row: int, width: int, gnd_row: int = -1, vdd_row: int = -1, /) -> dict:
    """Find a DIP's supply pins, read its clamp fingerprint, then POWER it and run the truth
    tables of every library part that could fit (10-30 s). Keys: kind, status, rails, base_row,
    width, package, gnd_row, vdd_row, fingerprint, candidates, verdicts, rotated, pin1_rows,
    icc_mA, matches."""

def part_fingerprint(base_row: int, width: int, gnd_row: int, vdd_row: int, /) -> str:
    """Unpowered clamp fingerprint as one line ("status=0 ... fp=GGGGGGG-GGGBGGG- match=...").
    fp: G junction to ground, V to supply, B both, N open, T hard tie, - supply pin, x not probed."""

def part_vectors(base_row: int, width: int, gnd_row: int, vdd_row: int, /) -> str:
    """POWERS the chip and runs the library candidates' truth tables; one line of text
    ("status=0 tried=2 shown=2 pass=1 cands=7447(r):pass(12.3mA),...")."""

def part_run_vectors(base_row: int, width: int, gnd_row: int, vdd_row: int,
                     in_pins: list[int], out_pins: list[int], steps: list[int],
                     supply: float = 5, rotated: bool = False, /) -> dict:
    """POWERS the chip and drives your own inputs: bit i of each step drives in_pins[i].
    supply 5 (top rail, default) or 3.3 (DAC0). Keys: status, supply, icc_mA, outputs
    (bit o = out_pins[o] read high), undefined."""

def guide_progress() -> int:
    """Guided-placement progress of the loaded state

    Returns:
        The saved guide step, or -1 when no guide source is loaded
    """

# === Context Control ===

def context_toggle() -> None:
    """Toggle connection context between 'global' and 'python' modes"""

def context_get() -> str:
    """Get current context name ('global' or 'python')"""

# === Background Callback and State Snapshot ===

def bg_start(callback: Optional[Callable[[int], None]], interval_ms: int = 50, /) -> None:
    """Call callback(now_ms) in the background every interval_ms (at least 10 ms).
    bg_start(None) stops it; a callback that raises is deactivated."""

def bg_stop() -> None:
    """Stop the background callback"""

def bg_active() -> bool:
    """True while a background callback is registered"""

def get_state() -> str:
    """The board state as JSON (sections power, nets, gpio, overlays)"""

def set_state(json: str, clear_first: bool = True, from_wokwi: bool = False, /) -> int:
    """Apply a JSON state. Returns 0 on success, -1 on failure."""

# === Memory ===

def mem_report() -> None:
    """Print where the RAM is: the MicroPython heap now and how far it can still
    grow, the firmware's C heap and the part of it MicroPython may not take, what
    else holds RAM, and the [micropython] config keys in force."""

def mem_status() -> dict:
    """The same figures as mem_report(), as a dict (sizes in bytes).

    Keys: heap_total, heap_used, heap_free, heap_areas, heap_can_grow,
    heap_limit, c_heap_total, c_heap_free, c_heap_floor, editor_held_back,
    editor_buffer, overlay_buffers, api_scratch, psram (bool), and the config
    keys cfg_heap_kb, cfg_heap_grow, cfg_heap_max_kb, cfg_editor_reserve,
    cfg_run_boot_py, cfg_pause_net_scan.

    heap_free counts free blocks in the areas that exist now; heap_can_grow is
    what the heap may still add on top (gc.mem_free() reports the two summed)."""

# === OLED Display Functions ===

def oled_print(*values: object, sep: str = ' ', end: str = '', size: int = -1) -> None:
    """Display values on the OLED, joined like print()

    sep, end and size are keyword-only (oled_print(text, size) with exactly two
    positional arguments and an int second one is also accepted).
    size -1 = the default from oled_set_text_size() (2 unless changed);
    0 = small scrolling multi-line text; 1/2 clear the panel and print centered.
    Does nothing if no OLED is connected.
    """

def oled_clear(show: bool = True, /) -> None:
    """Clear OLED display; oled_clear(False) clears the buffer without pushing it to the panel"""

def oled_show() -> None:
    """Refresh OLED display"""

def oled_connect() -> None:
    """Connect I2C lines to OLED"""

def oled_disconnect() -> None:
    """Disconnect I2C lines from OLED"""

def oled_set_text_size(size: int, /) -> bool:
    """Set the default text size for oled_print()

    Args:
        size: Text size (0=small multiline scrolling, 1=normal, 2=large centered)

    Returns:
        True if successful, False if invalid size
    """

def oled_get_text_size() -> int:
    """Get the current default text size

    Returns:
        Current default text size (0-2)
    """

def oled_copy_print(enable: bool, /) -> None:
    """Enable/disable copying MicroPython print() output to OLED

    When enabled, all print() statements will also appear on the OLED
    in small scrolling text mode.

    Args:
        enable: True to enable copy mode, False to disable
    """

def oled_get_fonts() -> list[str]:
    """Get list of available font families

    Returns:
        List of font family names that can be used with oled_set_font()
    """

def oled_set_font(name: str, /) -> bool:
    """Set the current font family

    Args:
        name: Font name, long or short, matched ignoring case, spaces, '_' and '-'
              (e.g., "Eurostile", "Jokerman", "Comic Sans")

    Returns:
        True if font was set successfully, False if font not found
    """

def oled_get_current_font() -> str:
    """Get the name of the currently active font

    Returns:
        Current font family name. Empty string if no OLED is connected.
    """

def oled_load_bitmap(filepath: str, /) -> bool:
    """Load a bitmap file into the internal bitmap buffer

    Supports raw bitmap files and custom format with header.
    Common sizes: 128x32 (512 bytes), 128x64 (1024 bytes)

    Args:
        filepath: Path to bitmap file

    Returns:
        True if loaded successfully, False on error
    """

def oled_display_bitmap(x: int, y: int, width: int, height: int,
                        data: Optional[Union[bytes, bytearray, memoryview]] = None, /) -> bool:
    """Display a bitmap on the OLED (draws over the framebuffer, then shows it)

    If data is provided, displays that bitmap directly.
    If data is None or empty, displays the bitmap loaded by oled_load_bitmap()
    (width and height are then ignored).

    Args:
        x: X position on display
        y: Y position on display
        width: Bitmap width in pixels, 1-2048
        height: Bitmap height in pixels, 1-2048
        data: Any readable buffer in Adafruit drawBitmap layout: row-major,
              MSB-first, (width+7)//8 bytes per row (not the page format of
              oled_get_framebuffer()); at least ((width+7)//8)*height bytes

    Returns:
        True if displayed, False on a size error, nothing loaded, or no OLED
    """

def oled_show_bitmap_file(filepath: str, x: int, y: int, /) -> bool:
    """Load and display a bitmap file in one call

    Convenience function that combines oled_load_bitmap() and oled_display_bitmap().

    Args:
        filepath: Path to bitmap file
        x: X position on display
        y: Y position on display

    Returns:
        True if successful, False on error
    """

def oled_get_framebuffer() -> Optional[bytes]:
    """Get the current OLED framebuffer as bytes

    Returns a copy of the framebuffer that can be modified and
    written back with oled_set_framebuffer().

    Returns:
        Framebuffer data (SSD1306 page format), width*height//8 bytes,
        or None if no OLED is connected
    """

def oled_set_framebuffer(data: Union[bytes, bytearray, memoryview], /) -> bool:
    """Set the entire OLED framebuffer and push it to the panel immediately

    Args:
        data: Any readable buffer (bytes, bytearray, memoryview, array),
              exactly width*height//8 bytes for the configured display

    Returns:
        True if successful, False on wrong size or no OLED connected
    """

def oled_get_framebuffer_size() -> tuple[int, int, int]:
    """Get the framebuffer dimensions

    Returns:
        Tuple of (width, height, buffer_size_in_bytes); (0, 0, 0) if no OLED is connected
    """

def oled_set_pixel(x: int, y: int, color: int, /) -> bool:
    """Set a single pixel on the OLED

    Note: Call oled_show() to make the change visible.

    Args:
        x: X coordinate (0 to width-1)
        y: Y coordinate (0 to height-1)
        color: Pixel color (0=black/off, 1=white/on)

    Returns:
        True if successful, False if OLED not connected
    """

def oled_get_pixel(x: int, y: int, /) -> int:
    """Get the value of a single pixel

    Args:
        x: X coordinate (0 to width-1)
        y: Y coordinate (0 to height-1)

    Returns:
        Pixel color (0=black/off, 1=white/on, -1=error)
    """

# === OLED GUI (retained screens) ===

def oled_screen() -> int:
    """Create a new retained screen; returns a screen handle (>=1) or 0."""
def oled_screen_free(screen: int, /) -> None: ...
def oled_screen_clear(screen: int, /) -> None: ...
def oled_screen_show(screen: int, persist: bool = False, /) -> bool:
    """Make the screen the active display (starts live rendering).

    oled_screen_show(screen, True) registers it as the idle display (takes the boot logo's place,
    steps aside for other content, and survives the script). persist False
    (default) is a one-shot foreground show."""
def oled_screen_hide() -> None: ...
def oled_screen_reset() -> None:
    """Free every retained screen and blank the panel (call at script start to discard prior screens)."""
def oled_add_text(screen: int, text: str, x: int = 0, y: int = 0, font: Optional[str] = None,
                  size: int = 8, halign: int = -1, valign: int = -1, z: int = 0) -> int:
    """Add a text element. text may contain {token} templates. Takes keywords.

    font None = "Pragmatism". halign/valign: 0/1/2 = left|top/center|middle/right|bottom,
    3 = free; only applied when both are >= 0. Returns element handle or -1
    (bad screen, or the screen already has 16 elements)."""
def oled_add_shape(screen: int, kind: int = 1, x: int = 0, y: int = 0, w: int = 0, h: int = 0,
                   filled: int = 0, z: int = 0) -> int:
    """Add a shape. Takes keywords. kind 0=line (x,y)->(x+w,y+h), 1=outline, 2=filled rect;
    filled has no visible effect - use kind=2. Returns element handle or -1."""
def oled_set(elem: int, prop: str, value: Union[int, str], /) -> bool:
    """Set an element property: text/font (str) or x/y/w/h/z/size/visible/anchor/halign/valign/shape/filled/box (int). Returns False for an unknown prop or wrong value type."""
def oled_set_var(name: str, value: Union[int, float, str], /) -> None:
    """Push a live value into the variable registry, referenced as {name} in text templates."""
def oled_screen_save(screen: int, name: str, /) -> bool:
    """Save the screen to /screens/<name>.json."""
def oled_screen_load(name: str, /) -> int:
    """Load /screens/<name>.json into a new screen; returns its handle or 0."""

# NOTE: The object-oriented OLED layout API (Screen, Text, Shape, Line, Rect,
# load_screen) and its ALIGN_* / SHAPE_* constants are NOT part of the native
# `jumperless` module - it is pure-Python and lives in `oledgui.py`, built on
# top of the flat oled_screen()/oled_add_*() functions above. Import it
# explicitly:  from oledgui import Screen, Text, ALIGN_CENTER, ...
# (Declaring those classes here shadowed the real oledgui ones with a less
# precise signature, so `scr.add(Text(...))` was typed as `Text | Shape`.)

# === Probe Functions ===

def probe_read(blocking: bool = True, /) -> ProbePad:
    """Read probe pad (default: blocking until touched)"""

read_probe = probe_read

def probe_read_blocking() -> ProbePad:
    """Wait for probe touch (explicit blocking)"""

def probe_read_nonblocking() -> ProbePad:
    """Check probe immediately (returns NO_PAD if not touched)"""

probe_wait = probe_read_blocking
wait_probe = probe_read_blocking
probe_touch = probe_read_blocking
wait_touch = probe_read_blocking

def probe_tap(node: NodeRef, /) -> None:
    """Simulate tapping the probe on a node (int, str or Node); node <= 0 cancels"""

# === Probe Button Functions ===

def get_button(blocking: bool = True, consume: bool = False, /) -> ProbeButton:
    """Get probe button state (default: blocking until pressed)"""

probe_button = get_button

def probe_button_blocking(consume: bool = False, /) -> ProbeButton:
    """Wait for button press (explicit blocking); returns BUTTON_CONNECT or BUTTON_REMOVE"""

def probe_button_nonblocking(consume: bool = False, /) -> ProbeButton:
    """Check button immediately (BUTTON_NONE when nothing is pressed)"""

button_read = get_button
read_button = get_button

def check_button() -> ProbeButton:
    """Alias for probe_button_nonblocking()"""

def button_check() -> ProbeButton:
    """Alias for probe_button_nonblocking()"""

# === Probe Switch Functions ===

def get_switch_position() -> int:
    """Get current probe switch position

    Returns:
        0 (SWITCH_MEASURE): Probe in measure mode
        1 (SWITCH_SELECT): Probe in select mode
        -1 (SWITCH_UNKNOWN): Position unknown

    Example:
        if get_switch_position() == SWITCH_MEASURE:
            voltage = adc_get(7)
    """

def set_switch_position(position: int, /) -> None:
    """Manually set probe switch position

    Args:
        position: 0 (SWITCH_MEASURE), 1 (SWITCH_SELECT), or -1 (SWITCH_UNKNOWN)
    """

def check_switch_position() -> int:
    """Check probe switch position via current sensing and update state

    Uses hysteresis thresholds to prevent oscillation between modes.

    Returns:
        Updated switch position (0, 1, or -1)

    Example:
        position = check_switch_position()
        if position == SWITCH_SELECT:
            pad = probe_read(False)
    """

def probe_autoconnect(enable: bool = ..., /) -> bool:
    """With no argument, query; True/False sets it until reboot. Returns the new state."""

# === Clickwheel Functions ===

def clickwheel_up(clicks: int = 1, /) -> None:
    """Inject one UP event into the firmware UI (clicks is accepted but ignored)"""

def clickwheel_down(clicks: int = 1, /) -> None:
    """Inject one DOWN event into the firmware UI (clicks is accepted but ignored)"""

def clickwheel_press() -> None:
    """Press clickwheel button"""

def clickwheel_get_position() -> int:
    """Get raw clickwheel position counter

    Returns:
        Current position value (accumulates as you turn)

    Example:
        pos = clickwheel_get_position()
        print(f"Position: {pos}")
    """

def clickwheel_reset_position() -> None:
    """Reset clickwheel position counter to 0"""

def clickwheel_get_direction(consume: bool = True, /) -> int:
    """Get clickwheel direction event

    Args:
        consume: If True (default), clears direction after reading (one-shot).
                 If False, direction persists until consumed.

    Returns:
        0 (CLICKWHEEL_NONE), 1 (CLICKWHEEL_UP), or 2 (CLICKWHEEL_DOWN)

    Note: Direction persists until consumed, so you won't miss turn events

    Example:
        direction = clickwheel_get_direction()
        if direction == CLICKWHEEL_UP:
            value += 1
    """

def clickwheel_get_button() -> int:
    """Get clickwheel button state

    Returns:
        0 (CLICKWHEEL_IDLE), 1 (CLICKWHEEL_PRESSED), 2 (CLICKWHEEL_HELD),
        or 3 (CLICKWHEEL_RELEASED); may also return 5 (long hold) or 6
        (medium hold), which have no named constants. A ~3 s hold interrupts a
        running script.

    Never returns 4 (CLICKWHEEL_DOUBLECLICKED): as of 2026-08-22 the encoder
    has no double-click gesture at all. Two fast presses are two ordinary
    PRESSED/RELEASED clicks. The constant remains defined for compatibility.
    """

def clickwheel_is_initialized() -> bool:
    """Check if clickwheel hardware is initialized and ready"""

# === Service Management Functions ===

def force_service(name: str, /) -> bool:
    """Force immediate execution of a specific system service

    Args:
        name: Service name (e.g., "ProbeButton", "Peripherals")

    Returns:
        True if service found and executed, False otherwise

    Example:
        while True:
            force_service("ProbeButton")  # Ensure button updates
            button = check_button()
            time.sleep(0.001)
    """

def force_service_by_index(index: int, /) -> bool:
    """Force service execution by index (faster than name lookup)

    Args:
        index: Service index from get_service_index()

    Returns:
        True if successful, False otherwise

    Example:
        btn_idx = get_service_index("ProbeButton")
        while True:
            force_service_by_index(btn_idx)  # Fastest
            button = check_button()
    """

def get_service_index(name: str, /) -> int:
    """Get service index by name for use with force_service_by_index()

    Args:
        name: Service name

    Returns:
        Service index (0+), or -1 if not found

    Example:
        idx = get_service_index("ProbeButton")
        if idx >= 0:
            force_service_by_index(idx)
    """

# === Terminal Color Functions ===

def change_terminal_color(color: int = -1, flush: bool = True, /) -> None:
    """Set terminal color by 256-color palette index

    Args:
        color: Color index (0-255), or -1 for default
        flush: Flush output immediately (default: True)

    Example:
        change_terminal_color(196)  # Bright red
        print("This is in red")
        change_terminal_color(-1)   # Reset to default
    """

def cycle_term_color(reset: bool = False, step: float = 100.0, flush: bool = True, /) -> None:
    """Cycle through terminal colors

    Args:
        reset: If True, reset to start of color sequence
        step: Color increment step; omitted or >= 80 keeps the previous step (5.0 initially)
        flush: Flush output immediately (default: True)

    Example:
        cycle_term_color(True)         # Start fresh
        for i in range(10):
            cycle_term_color()         # Next color
            print(f"Line {i}")
    """

# === Filesystem Functions ===

def fs_exists(path: str, /) -> bool:
    """Check if file/directory exists"""

def fs_listdir(path: str, /) -> List[str]:
    """Entries; directories end in '/', names starting with '.' are skipped. OSError if path is missing. Truncated past ~2 KB of names (768 B on OG)."""

def fs_read(path: str, /) -> Optional[str]:
    """First 4095 bytes (1023 on OG) as str, stopping at the first NUL, or None if unreadable"""

def fs_write(path: str, content: Union[str, bytes], /) -> bool:
    """Write (overwrite/create) the whole file. False while a USB host has the drive mounted."""

def fs_cwd() -> str:
    """Always returns '/'; does not follow os.chdir()."""

# === Overlay Functions ===
# V5 only - on the OG, overlays are stored (1 slot) but never drawn.

def overlay_set(name: str, x: int, y: int, height: int, width: int,
                colors: Union[list, tuple], /) -> int:
    """x = column 1-30, y = row 1-10, height = rows, width = columns; colors 0xRRGGBB row-major (0 = transparent). Returns slot index or -1."""

def overlay_clear(name: str, /) -> int:
    """Clear a named overlay. Returns 1 if it was removed, 0 if not found."""

def overlay_clear_all() -> None:
    """Clear all overlays"""

def overlay_set_pixel(x: int, y: int, color: int, /) -> None:
    """Set one LED: x = column 1-30, y = row 1-10, color 0xRRGGBB (0 = transparent). Uses the '_DIRECT_PIXELS_' overlay."""

def overlay_count() -> int:
    """Return number of active overlays (including firmware ones such as _PARTS_ and _DIRECT_PIXELS_)"""

def overlay_shift(name: str, dx: int, dy: int, /) -> int:
    """Move a named overlay by dx columns and dy rows (wraps). Returns 1 if moved, 0 if not found."""

def overlay_place(name: str, x: int, y: int, /) -> int:
    """Move a named overlay so its top-left is at column x, row y. Returns 1 if moved, 0 if not found."""

def overlay_serialize() -> str:
    """Return the overlays as a JSON fragment '  "overlays": [...]' (wrap in '{' '}' before json.loads); truncated at 4095 chars (255 on OG)."""

# === Status/Debug Functions ===

def print_bridges() -> None:
    """Print all active bridges"""

def print_paths() -> None:
    """Print resolved paths"""

def print_crossbars() -> None:
    """Print raw crossbar state"""

def print_nets() -> None:
    """Print current nets"""

def print_chip_status() -> None:
    """Print CH446Q chip status"""

# === Miscellaneous Functions ===

def arduino_reset() -> None:
    """Reset the Arduino Nano"""

def pause_core2(pause: Union[bool, int, str], /) -> None:
    """Pause/resume core2 processing: bool, int (non-zero pauses) or str ('true','1','on','yes' pause)"""

def run_app(appName: str, /) -> None:
    """Launch a built-in app"""

def send_raw(chip: Union[int, str], x: int, y: int, setOrClear: int = 1, /) -> None:
    """Send raw data to crossbar chip"""

# === Help Functions ===

def help(section: str = ..., /) -> None:
    """Display help for all functions or a specific section

    Sections: ALL, DAC, ADC, GPIO, PWM, WAVEGEN, INA, NODES, NETS, SLOTS,
              OLED, PROBE, CLICKWHEEL (ENCODER), STATUS, FILESYSTEM, MISC, EXAMPLES
    """

def nodes_help() -> None:
    """Display detailed node reference"""

# === GPIO State Constants ===

HIGH: GPIOState
LOW: GPIOState
FLOATING: GPIOState

# === GPIO Direction Constants ===

INPUT: GPIODirection
OUTPUT: GPIODirection

# === Node Constants - Power Rails ===

TOP_RAIL: Node
T_RAIL: Node
BOTTOM_RAIL: Node
BOT_RAIL: Node
B_RAIL: Node
GND: Node

# === Node Constants - DACs ===

DAC0: Node
DAC_0: Node
DAC1: Node
DAC_1: Node

# === Node Constants - ADCs ===

ADC0: Node
ADC1: Node
ADC2: Node
ADC3: Node
ADC4: Node
ADC7: Node

# === Node Constants - Current Sense ===

ISENSE_PLUS: Node
ISENSE_P: Node
I_P: Node
CURRENT_SENSE_P: Node
CURRENT_SENSE_PLUS: Node
ISENSE_MINUS: Node
ISENSE_N: Node
I_N: Node
CURRENT_SENSE_N: Node
CURRENT_SENSE_MINUS: Node

# === Node Constants - Buffer ===

BUFFER_IN: Node
BUF_IN: Node
BUFFER_OUT: Node
BUF_OUT: Node

# === Node Constants - UART ===

UART_TX: Node
TX: Node
UART_RX: Node
RX: Node

# === Node Constants - Arduino Nano Digital Pins ===

D0: Node
D1: Node
D2: Node
D3: Node
D4: Node
D5: Node
D6: Node
D7: Node
D8: Node
D9: Node
D10: Node
D11: Node
D12: Node
D13: Node

NANO_D0: Node
NANO_D1: Node
NANO_D2: Node
NANO_D3: Node
NANO_D4: Node
NANO_D5: Node
NANO_D6: Node
NANO_D7: Node
NANO_D8: Node
NANO_D9: Node
NANO_D10: Node
NANO_D11: Node
NANO_D12: Node
NANO_D13: Node

# === Node Constants - Arduino Nano Analog Pins ===

A0: Node
A1: Node
A2: Node
A3: Node
A4: Node
A5: Node
A6: Node
A7: Node

NANO_A0: Node
NANO_A1: Node
NANO_A2: Node
NANO_A3: Node
NANO_A4: Node
NANO_A5: Node
NANO_A6: Node
NANO_A7: Node

# === Node Constants - GPIO Pins ===

GPIO_1: Node
GPIO_2: Node
GPIO_3: Node
GPIO_4: Node
GPIO_5: Node
GPIO_6: Node
GPIO_7: Node
GPIO_8: Node

GP1: Node
GP2: Node
GP3: Node
GP4: Node
GP5: Node
GP6: Node
GP7: Node
GP8: Node

GPIO_20: Node
GPIO_21: Node
GPIO_22: Node
GPIO_23: Node
GPIO_24: Node
GPIO_25: Node
GPIO_26: Node
GPIO_27: Node

# === Waveform Constants ===

SINE: int
TRIANGLE: int
SAWTOOTH: int
SQUARE: int
RAMP: int
ARBITRARY: int

# === Probe Button Constants ===

BUTTON_NONE: ProbeButton
BUTTON_CONNECT: ProbeButton
BUTTON_REMOVE: ProbeButton
CONNECT_BUTTON: ProbeButton
REMOVE_BUTTON: ProbeButton

# === Probe Switch Position Constants ===

SWITCH_MEASURE: int
"""Probe switch in measure mode (0)"""

SWITCH_SELECT: int
"""Probe switch in select mode (1)"""

SWITCH_UNKNOWN: int
"""Probe switch position unknown (-1)"""

# === Clickwheel Constants ===

CLICKWHEEL_NONE: int
"""No clickwheel movement (0)"""

CLICKWHEEL_UP: int
"""Clickwheel turned clockwise (1)"""

CLICKWHEEL_DOWN: int
"""Clickwheel turned counter-clockwise (2)"""

CLICKWHEEL_IDLE: int
"""Clickwheel button idle (0)"""

CLICKWHEEL_PRESSED: int
"""Clickwheel button pressed (1)"""

CLICKWHEEL_HELD: int
"""Clickwheel button held down (2)"""

CLICKWHEEL_RELEASED: int
"""Clickwheel button released (3)"""

CLICKWHEEL_DOUBLECLICKED: int
"""RESERVED (4) - never returned.

The rotary encoder has no double-click gesture (rule of 2026-08-22): its
vocabulary is turn / click / hold, and two fast presses are simply two clicks.
clickwheel_get_button() can no longer return this value. The name stays defined
so existing scripts still import, and so the numbering of the other states is
unchanged.
"""

# === Probe Pad Constants ===

NO_PAD: ProbePad
LOGO_PAD_TOP: ProbePad
LOGO_PAD_BOTTOM: ProbePad
GPIO_PAD: ProbePad
DAC_PAD: ProbePad
ADC_PAD: ProbePad
BUILDING_PAD_TOP: ProbePad
BUILDING_PAD_BOTTOM: ProbePad

# Nano power/control pad constants
NANO_VIN: ProbePad
VIN_PAD: ProbePad
NANO_RESET_0: ProbePad
RESET_0_PAD: ProbePad
NANO_RESET_1: ProbePad
RESET_1_PAD: ProbePad
NANO_GND_1: ProbePad
GND_1_PAD: ProbePad
NANO_GND_0: ProbePad
GND_0_PAD: ProbePad
NANO_3V3: ProbePad
NANO_5V: ProbePad

# Nano digital pin pad constants
D0_PAD: ProbePad
D1_PAD: ProbePad
D2_PAD: ProbePad
D3_PAD: ProbePad
D4_PAD: ProbePad
D5_PAD: ProbePad
D6_PAD: ProbePad
D7_PAD: ProbePad
D8_PAD: ProbePad
D9_PAD: ProbePad
D10_PAD: ProbePad
D11_PAD: ProbePad
D12_PAD: ProbePad
D13_PAD: ProbePad
RESET_PAD: ProbePad
AREF_PAD: ProbePad

# Nano analog pin pad constants
A0_PAD: ProbePad
A1_PAD: ProbePad
A2_PAD: ProbePad
A3_PAD: ProbePad
A4_PAD: ProbePad
A5_PAD: ProbePad
A6_PAD: ProbePad
A7_PAD: ProbePad

# Rail pad constants
TOP_RAIL_PAD: ProbePad
BOTTOM_RAIL_PAD: ProbePad
BOT_RAIL_PAD: ProbePad
TOP_RAIL_GND: ProbePad
TOP_GND_PAD: ProbePad
BOTTOM_RAIL_GND: ProbePad
BOT_RAIL_GND: ProbePad
BOTTOM_GND_PAD: ProbePad
BOT_GND_PAD: ProbePad

# === Fake GPIO ===

FAKE_GPIO_INPUT: int
"""0"""
FAKE_GPIO_OUTPUT: int
"""1"""

class FakeGpioPin:
    """machine.Pin-like GPIO on a breadboard row. Positional only.

    INPUT: a3/a4 = threshold_high/threshold_low, node a row 1-60 read through a free ADC.
    OUTPUT (default): a3/a4 = v_high/v_low; outputs are disabled in firmware, so an
    output pin does nothing."""
    def __init__(self, node: Union[int, Node], mode: int = 1, a3: Union[float, Node] = ...,
                 a4: Union[float, Node] = ..., threshold_high: float = 2.0,
                 threshold_low: float = 0.8, /) -> None: ...
    def value(self, val: int = ..., /) -> Optional[int]:
        """Read: 1/0 for an input, -1 if the node has no fake GPIO. Write: no effect."""
    def on(self) -> None: ...
    def off(self) -> None: ...
    def toggle(self) -> None: ...

class FakeGpioDisconnect:
    """Context manager taking two nodes. Currently a no-op: nothing is disconnected."""
    def __init__(self, node1: Union[int, Node], node2: Union[int, Node], /) -> None: ...
    def __enter__(self) -> 'FakeGpioDisconnect': ...
    def __exit__(self, exc_type, exc_val, exc_tb) -> None: ...

# === JFS Filesystem Module ===

class JFSFile:
    """JFS file object"""
    def read(self, size: int = -1, /) -> Union[str, bytes]: ...
    def write(self, data: Union[str, bytes, bytearray, memoryview], /) -> int: ...
    def print(self, *args) -> int: ...
    def seek(self, position: int, whence: int = 0, /) -> bool: ...
    def tell(self) -> int: ...
    def position(self) -> int: ...
    def size(self) -> int: ...
    def available(self) -> int: ...
    def name(self) -> Optional[str]: ...
    def close(self) -> None: ...
    def flush(self) -> None: ...
    def __enter__(self) -> 'JFSFile': ...
    def __exit__(self, exc_type, exc_val, exc_tb) -> bool: ...

class JFSModule:
    """Jumperless Filesystem Module"""

    SEEK_SET: int
    SEEK_CUR: int
    SEEK_END: int

    def open(self, path: str, mode: str = 'r', /) -> JFSFile:
        """Open a file. Modes r, w, a, r+, w+, a+, optionally with 'b'. At most 8 open at once."""

    def read(self, file: JFSFile, size: int = 1024, /) -> str:
        """Always returns str (use f.read() for bytes). size<0 reads the rest."""

    def write(self, file: JFSFile, data: Union[str, bytes], /) -> None:
        """Write to file"""

    def close(self, file: JFSFile, /) -> None:
        """Close file"""

    def seek(self, file: JFSFile, position: int, whence: int = 0, /) -> bool:
        """Seek in file"""

    def tell(self, file: JFSFile, /) -> int:
        """Get file position"""

    def size(self, file: JFSFile, /) -> int:
        """Get file size"""

    def available(self, file: JFSFile, /) -> int:
        """Get bytes available"""

    def exists(self, path: str, /) -> bool:
        """Check if path exists"""

    def listdir(self, path: str, /) -> List[str]:
        """List directory contents"""

    def mkdir(self, path: str, /) -> None:
        """Create directory"""

    def rmdir(self, path: str, /) -> None:
        """Remove directory"""

    def remove(self, path: str, /) -> None:
        """Remove file"""

    def rename(self, from_path: str, to_path: str, /) -> None:
        """Rename/move file"""

    def stat(self, path: str, /) -> Tuple[int, ...]:
        """Get file/directory status"""

    def info(self) -> Tuple[int, int, int]:
        """Get filesystem info (total, used, free)"""

jfs: JFSModule

