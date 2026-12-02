// SPDX-License-Identifier: MIT
// RoutableGpio - the V5's user-routable GPIO bank (8 breadboard GPIOs + UART
// Tx/Rx). Phase 1a of the RoutableGpio consolidation (CodeDocs/GPIO_plan.md):
// everything below was moved VERBATIM from Peripherals.cpp and
// remembering/PersistentStuff.cpp - zero behavior change, OG guards intact.
#include "RoutableGpio.h"

#include <Arduino.h>
#include "JumperlessDefines.h" // RP_GPIO_x / RP_UART_x for gpioDef
#include "hardware/clocks.h" // clk_sys for the PWM slice maths
#include "hardware/gpio.h"
#include "hardware/pio.h"   // the second fast PWM generator (gpioPwmPio*)
#include "hardware/pwm.h"
#include "hardware/sync.h" // __dmb() in readGPIO
#include "pico/time.h"     // repeating timers for slow PWM

#include "ArduinoStuff.h" // flashingArduino (readGPIO skips a mid-flash Arduino)
#include "AsyncPassthrough.h" // uartTrafficSinceBoot (routableGpioAvailable)
#include "CH446Q.h"       // sendXYrawUnchecked (erattaClearGPIO)
#include "Commands.h"     // requestLedShow (BCD modals)
#include "Graphics.h"     // bread b - LED matrix text (BCD modals)
#include "Highlighting.h" // brightenedNet / highlightTimer (probeToggle, toggleGPIO)
#include "InfraPaths.h"   // infraOwnsNode (routableGpioAvailable)
#include "JumperlOS.h"    // jOS.serviceInner + probing (BCD modals)
#include "Menus.h"        // Menus::getInstance().inClickMenu (BCD modals)
#include "NetsToChipConnections.h" // numberOfNets (anyGpio* predicates)
#include "Peripherals.h" // showADCreadings, getDacVoltage, initI2C
#include "PioRegistry.h"  // pioRegistryLog (gpioPwmPio*)
#include "Probing.h"       // measuredState enum, ProbeButton, probeGpioPowerClaimIdx
#include "PwmFreqStep.h"   // the PWM frequency editor's step law + readout
#include "ReadingDisplay.h" // OLED/serial mirror of the BCD modals
#include "RotaryEncoder.h" // encoder globals + EncoderAccelerator (BCD modals)
#include "States.h"        // globalState
#include "configManager.h" // configChanged (updateGPIOConfigFromState)
#include <oled.h>

// True while a GPIO/BCD on-board UI (carousel, Set Pins, BCD Counter) is open.
// Those UIs render to the OLED and deliberately do NOT paint the LED matrix -
// the breadboard's job is to keep showing the CIRCUIT while you configure it.
// Core 1 skips showNets() whenever inClickMenu == 1, so this flag overrides
// that gate, exactly like g_historyScrubActive does for the History scrub.
volatile bool g_gpioUiShowsCircuit = false;

// gpioDef[i][0] is the pin number
// gpioDef[i][1] is the RP_GPIO_x define
// gpioDef[i][2] is the index of the gpioState array
// Defined ONCE here (was a per-TU internal-linkage copy in Peripherals.h); the
// explicit `extern` keeps external linkage on a namespace-scope const so the
// extern in RoutableGpio.h binds to this one definition.
extern const int gpioDef[10][3] = {
    {20, RP_GPIO_1, 0},
    {21, RP_GPIO_2, 1},
    {22, RP_GPIO_3, 2},
    {23, RP_GPIO_4, 3},
    {24, RP_GPIO_5, 4},
    {25, RP_GPIO_6, 5},
    {26, RP_GPIO_7, 6},
    {27, RP_GPIO_8, 7},
    {0, RP_UART_TX, 8},
    {1, RP_UART_RX, 9}
};

/// GPIO states: 0=output low, 1=output high, 2=input, 3=input pullup, 
///              4=input pulldown, 5=unknown, 6=I2C, 7=bus keeper
/// GPIO array layout (50 total):
/// Indices 0-9:   Real GPIO pins (RP2040 GPIO 20-27 + UART)
/// Indices 10-17: Fake GP Outputs (FAKE_GP_OUT_0 through FAKE_GP_OUT_7)
/// Indices 18-49: Fake GP Inputs (FAKE_GP_IN_0 through FAKE_GP_IN_31)
uint8_t gpioState[ 50 ] = {
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,  // Real GPIO (0-9)
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,              // Fake GP Out (10-17)
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,  // Fake GP In 0-9 (18-27)
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,  // Fake GP In 10-19 (28-37)
    0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,  // Fake GP In 20-29 (38-47)
    0xff, 0xff                                                   // Fake GP In 30-31 (48-49)
};


uint8_t gpioReadFloating [10] = { 1,1,1,1,1,1,1,1, 0, 0 }; // For real GPIO pins - tracks if we should read floating (1 = yes, 0 = no)

uint8_t gpioReading[ 50 ] = {
    3, 3, 3, 3, 3, 3, 3, 3, 3, 3,  // Real GPIO (3 = unknown)
    3, 3, 3, 3, 3, 3, 3, 3,        // Fake GP Out
    3, 3, 3, 3, 3, 3, 3, 3, 3, 3,  // Fake GP In 0-9
    3, 3, 3, 3, 3, 3, 3, 3, 3, 3,  // Fake GP In 10-19
    3, 3, 3, 3, 3, 3, 3, 3, 3, 3,  // Fake GP In 20-29
    3, 3                           // Fake GP In 30-31
};

int gpioNet[ 50 ] = {
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  // Real GPIO
    -1, -1, -1, -1, -1, -1, -1, -1,          // Fake GP Out
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  // Fake GP In 0-9
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  // Fake GP In 10-19
    -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  // Fake GP In 20-29
    -1, -1                                   // Fake GP In 30-31
};

// PWM state tracking
float gpioPWMFrequency[ 10 ] = { 1000.0, 1000.0, 1000.0, 1000.0, 1000.0,
                                 1000.0, 1000.0, 1000.0, 1000.0, 1000.0 };
float gpioPWMDutyCycle[ 10 ] = { 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5 };
bool gpioPWMEnabled[ 10 ] = { false, false, false, false, false,
                              false, false, false, false, false };

// Slow PWM state tracking (for frequencies below 10Hz)
bool gpioSlowPWMEnabled[ 10 ] = { false, false, false, false, false,
                                  false, false, false, false, false };
repeating_timer_t gpioSlowPWMTimers[ 10 ];
volatile uint32_t gpioSlowPWMCounter[ 10 ] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
volatile uint32_t gpioSlowPWMPeriod[ 10 ] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
volatile uint32_t gpioSlowPWMDutyTicks[ 10 ] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };

// One bit per pin: it has a frequency of its own. setupPWM / setupSlowPWM
// raise it, so a script and a slot that loads the pin running both count;
// the board's PWM editor then keeps it exact - turning PWM on, a duty change
// and a cancelled Freq adjust put it back as it was, and only a confirmed
// Freq raises it. While it is set, gpioPWMFrequency[] is that pin's own
// frequency; while it is clear the array holds a start value nobody chose
// (and a slot's stored number cannot say either way - old slots hold 1.00
// for every pin, newer ones 10.00).
// ponytail: RAM only. A reboot forgets it for every pin that is not running;
// a per-pin "set" flag in the slot is the upgrade if that matters.
static uint16_t s_gpioPwmFreqSet = 0;

// ============================================================================
// The second fast generator: a PIO state machine (Kevin, 2026-11-23).
//
// GPIO 1/2, 3/4, 5/6 and 7/8 each share one PWM slice, and a slice has one
// frequency. "Adjusting one gpio's frequency shouldn't affect another pin",
// so a pin that wants 10 Hz or more while its pair partner is running the
// slice at a DIFFERENT frequency gets a state machine of its own instead of
// retuning the partner. The rules, in Kevin's words: "only claim PIO if we
// need it and unclaim when we don't, and if we're out, throw an error for the
// user letting them know".
//
//   need     partner on the slice, and this request is not the slice's own
//            setting (pwmFreqSameSlice). Anything else runs on the slice or,
//            below 10 Hz, the timer - and never touches PIO.
//   claim    one state machine per such pin, and the 4-word program once per
//            block (loaded for the block's first pin, removed with its last).
//            PIO2 first, PIO0 as the fallback - that spends a StateMachine
//            LEDs.cpp leaves for scripts. NEVER PIO1: its 32/32 fit is
//            swapped at runtime by the probe LED, and a program landing in
//            that window would lock the probe's own out.
//   unclaim  the moment the pin stops, drops below 10 Hz, or lands on the
//            slice's own setting - and when the partner leaves the slice, the
//            survivor is moved back onto it (gpioPwmLeaveFast), which costs
//            it one disturbed cycle.
//   tell     the first time a pin moves onto a state machine, one line on
//            the terminal about the shared slice (gpioPwmPrintPioNote). It
//            explains; it does not ask.
//   out      setupPWM returns -5 with nothing changed and prints why.
//
// Nothing here can panic or block: the claim is the non-required one, the
// program is only added where pio_can_add_program says it fits, pio_sm_init
// is checked, and the FIFO writes are the non-blocking kind into a FIFO the
// init just emptied.
//
// gpioPWMEnabled[] stays "a fast PWM is running on this pin" for both
// generators, so every reader outside this file is unchanged; which one is
// s_gpioPwmPioSm[].
// ============================================================================
extern volatile bool core2initFinished; // main.cpp: core 1 has made its fixed PIO claims

static PIO s_gpioPwmPio[ 8 ] = { };
static int8_t s_gpioPwmPioSm[ 8 ] = { -1, -1, -1, -1, -1, -1, -1, -1 };
static uint8_t s_gpioPwmPioUsers[ NUM_PIOS ] = { };  // our state machines on each block
static uint8_t s_gpioPwmPioOffset[ NUM_PIOS ] = { }; // the program's place while users > 0

// The program (PwmFreqStep.h has the listing and the cycle count the model is
// derived from). Built with the SDK's own encoders on first use.
static uint16_t s_gpioPwmPioInsns[ 4 ];
static const struct pio_program s_gpioPwmPioProgram = {
    .instructions = s_gpioPwmPioInsns,
    .length = 4,
    .origin = -1,
};

static inline bool gpioPwmOnPio( int idx ) {
    return idx >= 0 && idx <= 7 && s_gpioPwmPioSm[ idx ] >= 0;
}

// On its pair's slice. (machine.PWM marks a pin through DisplayBus without
// this engine: gpioPWMFrequency[] is then not what the slice runs, the
// same-setting test fails, and the partner goes to a state machine - which
// leaves machine.PWM's slice alone, where the old code retuned it.)
static inline bool gpioPwmOnSlice( int idx ) {
    return idx >= 0 && idx <= 7 && gpioPWMEnabled[ idx ] && s_gpioPwmPioSm[ idx ] < 0;
}

// Find a state machine this pin could run on, and with `claim` take it.
// Without `claim` nothing changes - the editor asks before it offers the wheel
// a range.
static bool gpioPwmPioFind( int idx, bool claim ) {
    if ( idx < 0 || idx > 7 || !core2initFinished ) {
        return false; // core 1's fixed claims (strobe SM3, the strips) come first
    }
#if NUM_PIOS > 2
    PIO blocks[] = { pio2, pio0 };
#else
    PIO blocks[] = { pio0 };
#endif
    uint pin = (uint)gpioDef[ idx ][ 0 ];
    for ( PIO pio : blocks ) {
        uint base = pio_get_gpio_base( pio ); // RP2350B: the block's window must reach the pin
        if ( pin < base || pin >= base + 32u ) {
            continue;
        }
        uint b = pio_get_index( pio );
        if ( s_gpioPwmPioUsers[ b ] == 0 &&
             !pio_can_add_program( pio, &s_gpioPwmPioProgram ) ) {
            continue;
        }
        if ( !claim ) {
            for ( uint sm = 0; sm < NUM_PIO_STATE_MACHINES; sm++ ) {
                if ( !pio_sm_is_claimed( pio, sm ) ) {
                    return true;
                }
            }
            continue;
        }
        int sm = pio_claim_unused_sm( pio, false );
        if ( sm < 0 ) {
            continue;
        }
        if ( s_gpioPwmPioUsers[ b ] == 0 ) {
            s_gpioPwmPioInsns[ 0 ] = (uint16_t)( pio_encode_mov( pio_x, pio_isr ) |
                                                 pio_encode_sideset_opt( 1, 1 ) );
            s_gpioPwmPioInsns[ 1 ] = (uint16_t)pio_encode_jmp_x_dec( 1 );
            s_gpioPwmPioInsns[ 2 ] = (uint16_t)( pio_encode_mov( pio_x, pio_osr ) |
                                                 pio_encode_sideset_opt( 1, 0 ) );
            s_gpioPwmPioInsns[ 3 ] = (uint16_t)pio_encode_jmp_x_dec( 3 );
            int offset = pio_add_program( pio, &s_gpioPwmPioProgram );
            if ( offset < 0 ) {
                pio_sm_unclaim( pio, (uint)sm );
                continue;
            }
            s_gpioPwmPioOffset[ b ] = (uint8_t)offset;
            pioRegistryLog( pio, -1, (uint)offset, s_gpioPwmPioProgram.length, "gpio-pwm" );
        }
        s_gpioPwmPioUsers[ b ]++;
        s_gpioPwmPio[ idx ] = pio;
        s_gpioPwmPioSm[ idx ] = (int8_t)sm;
        return true;
    }
    return false;
}

// Give the pin's state machine back, and the program with the block's last
// one. The pad is the caller's to re-mux.
static void gpioPwmPioRelease( int idx ) {
    if ( !gpioPwmOnPio( idx ) ) {
        return;
    }
    PIO pio = s_gpioPwmPio[ idx ];
    uint sm = (uint)s_gpioPwmPioSm[ idx ];
    uint b = pio_get_index( pio );
    pio_sm_set_enabled( pio, sm, false );
    pio_sm_unclaim( pio, sm );
    s_gpioPwmPio[ idx ] = nullptr;
    s_gpioPwmPioSm[ idx ] = -1;
    if ( s_gpioPwmPioUsers[ b ] > 0 && --s_gpioPwmPioUsers[ b ] == 0 ) {
        pio_remove_program( pio, &s_gpioPwmPioProgram, s_gpioPwmPioOffset[ b ] );
        pioRegistryUnlog( pio, s_gpioPwmPioOffset[ b ], "gpio-pwm" );
    }
}

// (Re)start the pin's state machine at this frequency and duty. The same
// machine and the same loaded program every time, so a duty or frequency
// change on a running pin cannot fail; the one fallible call, pio_sm_init,
// comes before the pad is touched.
static bool gpioPwmPioStart( int idx, float frequency, float duty_cycle ) {
    PIO pio = s_gpioPwmPio[ idx ];
    uint sm = (uint)s_gpioPwmPioSm[ idx ];
    uint offset = s_gpioPwmPioOffset[ pio_get_index( pio ) ];
    uint pin = (uint)gpioDef[ idx ][ 0 ];

    uint32_t count = pwmFreqPioCount( frequency, clock_get_hz( clk_sys ) );
    uint32_t high = pwmFreqPioHighCycles( count, duty_cycle );

    pio_sm_config c = pio_get_default_sm_config( ); // clkdiv 1: one cycle is one clk_sys
    sm_config_set_wrap( &c, offset, offset + 3 );
    sm_config_set_sideset( &c, 2, true, false ); // ".side_set 1 opt"
    sm_config_set_sideset_pins( &c, pin );
    sm_config_set_set_pins( &c, pin, 1 );
    if ( pio_sm_init( pio, sm, offset, &c ) != PICO_OK ) { // stops the machine, empties the FIFOs
        return false;
    }
    // The level it rests at, then the pad.
    pio_sm_exec( pio, sm, pio_encode_set( pio_pins, ( high >= count ) ? 1u : 0u ) );
    pio_sm_set_consecutive_pindirs( pio, sm, pin, 1, true );
    pio_gpio_init( pio, pin );
    if ( high == 0 || high >= count ) {
        return true; // 0% / 100%: a constant level, the machine stays stopped
    }
    // ISR = the high loop's count, OSR = the low loop's (each phase is the
    // loaded value + 2 cycles).
    pio_sm_put( pio, sm, high - 2 );
    pio_sm_exec( pio, sm, pio_encode_pull( false, false ) );
    pio_sm_exec( pio, sm, pio_encode_mov( pio_isr, pio_osr ) );
    pio_sm_put( pio, sm, count - high - 2 );
    pio_sm_exec( pio, sm, pio_encode_pull( false, false ) );
    pio_sm_exec( pio, sm, pio_encode_jmp( offset ) );
    pio_sm_set_enabled( pio, sm, true );
    return true;
}

// The note for a pin that has just moved onto a state machine (Kevin,
// 2026-11-23: "put little prompt / warning info in the terminal about pwm
// slices when we need to use PIO but then allow us to just use PIO"). It
// explains and does not ask. Printed where the claim is made, so the menus, a
// script and a slot load all get it - and once per pin per boot, because a
// script that retunes a matched pair in a loop claims a machine on every pass.
static uint8_t s_gpioPwmPioTold = 0;

static void gpioPwmPrintPioNote( int idx ) {
    if ( s_gpioPwmPioTold & ( 1u << idx ) ) {
        return;
    }
    s_gpioPwmPioTold |= (uint8_t)( 1u << idx );
    int partner = idx ^ 1;
    uint32_t clkHz = clock_get_hz( clk_sys );
    char theirs[ 12 ], top[ 12 ];
    pwmFreqFormat( pwmFreqActual( gpioPWMFrequency[ partner ], clkHz, PWM_GEN_SLICE ),
                   theirs, sizeof( theirs ) );
    pwmFreqFormat( (float)clkHz / (float)PWM_FREQ_PIO_MIN_COUNT, top, sizeof( top ) );
    Serial.printf( "\r\nnote: GPIO %d and GPIO %d share one PWM slice, and a slice has one "
                   "frequency. GPIO %d has it at %sHz, so GPIO %d is running from a PIO "
                   "state machine instead (PIO%u SM%d, up to %sHz). It is given back when "
                   "GPIO %d stops, drops below 10 Hz or matches GPIO %d.\r\n",
                   idx + 1, partner + 1, partner + 1, theirs, idx + 1,
                   (unsigned)pio_get_index( s_gpioPwmPio[ idx ] ), (int)s_gpioPwmPioSm[ idx ],
                   top, idx + 1, partner + 1 );
}

// The one explanation of "no state machine", printed where it is refused so a
// script gets it too (MicroPython's wrapper only raises "PWM setup failed").
// The menus add an OLED toast and do not print it again.
static void gpioPwmPrintNoPio( int idx ) {
    int partner = idx ^ 1;
    char freqText[ 12 ];
    pwmFreqFormat( pwmFreqActual( gpioPWMFrequency[ partner ], clock_get_hz( clk_sys ),
                                  PWM_GEN_SLICE ),
                   freqText, sizeof( freqText ) );
    Serial.printf( "\r\nGPIO %d: no PIO state machine free. It shares a PWM timer with "
                   "GPIO %d (running at %sHz), so a different frequency of 10 Hz or more "
                   "needs a state machine of its own. Free one (stop another pin's PWM or "
                   "a MicroPython StateMachine), match GPIO %d, or use a pin from another "
                   "pair.\r\n",
                   idx + 1, partner + 1, freqText, partner + 1 );
}

// The Freq editor is auditioning frequencies on a pin with the wheel. While
// it is, the generators stay put when the pair passes THROUGH a match: a pin
// on a state machine keeps it (no release and re-claim a detent apart, with
// a script free to take the machine in between), and a partner on one is not
// pulled onto the slice (the next detent would need a machine again, for the
// wheel's own pin this time, and cap it at the machine's top).
static bool s_gpioPwmLiveEdit = false;

// A pair that has SETTLED on one slice setting needs no state machine: the
// pin that was on one joins the slice and the machine goes back. Called
// where a frequency is final - a script's call, a slot load, the editor's
// way out - for either pin of the pair.
static void gpioPwmHandBackIfMatched( int idx ) {
    if ( s_gpioPwmLiveEdit || idx < 0 || idx > 7 ) {
        return;
    }
    int onPio = gpioPwmOnPio( idx ) ? idx : ( idx ^ 1 );
    int onSlice = onPio ^ 1;
    if ( !gpioPwmOnPio( onPio ) || !gpioPwmOnSlice( onSlice ) ||
         !pwmFreqSameSlice( gpioPWMFrequency[ onPio ], gpioPWMFrequency[ onSlice ],
                            clock_get_hz( clk_sys ) ) ) {
        return;
    }
    // setupPWM takes the slice path now (the settings match) and releases the
    // machine; whether the pin has a frequency of its own is not this call's
    // to say.
    const uint16_t freqSetBefore = s_gpioPwmFreqSet;
    setupPWM( onPio + 1, gpioPWMFrequency[ onPio ], gpioPWMDutyCycle[ onPio ] );
    s_gpioPwmFreqSet = freqSetBefore;
}

// The ONE way a pin leaves a fast generator (stopPWM, and a pin dropping to
// the timer through setupSlowPWM): its state machine goes back, or the slice
// stops unless the partner is still on it, and a partner that was on a state
// machine only because this pin held the slice is moved onto the slice. The
// caller has already taken the pad away from the generator.
static void gpioPwmLeaveFast( int idx ) {
    if ( idx < 0 || idx > 7 || !gpioPWMEnabled[ idx ] ) {
        return;
    }
    int partner = idx ^ 1;
    if ( gpioPwmOnPio( idx ) ) {
        gpioPwmPioRelease( idx );
    } else if ( !gpioPwmOnSlice( partner ) ) {
        pwm_set_enabled( pwm_gpio_to_slice_num( (uint)gpioDef[ idx ][ 0 ] ), false );
    }
    gpioPWMEnabled[ idx ] = false; // before the hand-back: the slice is free now
    if ( gpioPwmOnPio( partner ) ) {
        // "Unclaim when we don't" need it. setupPWM takes the slice path now
        // and releases the machine; the partner keeps its frequency and duty,
        // and whether it has a frequency of its own is not this call's to say.
        const uint16_t freqSetBefore = s_gpioPwmFreqSet;
        setupPWM( partner + 1, gpioPWMFrequency[ partner ], gpioPWMDutyCycle[ partner ] );
        s_gpioPwmFreqSet = freqSetBefore;
    }
}

// ============================================================================
// THE central OG guard (Phase 1b-ii). Every mutating entry point in this
// module opens with a one-line check on this helper instead of carrying its
// own #if block - this is the ONLY OG_JUMPERLESS conditional in the file.
//
// Why it must fail closed: gpioDef describes the V5 routable-GPIO bank, but on
// the OG (RP2040) those same physical pins are real control lines:
//   20-23 = CH446Q crossbar chip selects for chips I/J/K/L (setCSex) - re-mux
//           one to a GPIO input and every breadboard<->SF (nano/DAC/ADC)
//           connection silently fails to program while A-H keep working
//   24    = CH446Q RESET - driving it can wedge the whole crossbar
//   25    = WS2812 breadboard-LED data (PIO-claimed by initLEDs on core1) -
//           gpio_init() here races that claim, wins, and leaves the strip
//           dark (observed: pin 25 stuck in SIO)
//   26-27 = RP2040 ADC inputs - driving them corrupts every reading
//   0/1   = the OG's real GPIO 0 and the MCP4822 DAC SPI chip select
// A lost guard doesn't no-op - it drives those lines. The OG's only routable
// GPIO (RP_GPIO_0 + UART TX/RX) are owned by their own subsystems.
// ponytail: when the OG routable-GPIO map is finalized (Phase 2) this should
// consult board::currentBoard().gpio instead of a compile-time macro.
static inline bool routableGpioAbsent( void ) {
#if defined(OG_JUMPERLESS)
    return true;
#else
    return false;
#endif
}

void initGPIO( void ) {
    if ( routableGpioAbsent( ) ) {
        return;
    }
    for ( int i = 0; i < 8; i++ ) {
        int gpio_pin = 0;
        if ( i < 8 ) {         // Regular GPIO pins 0-7 are on pins 20-27
            gpio_pin = i + 20; // Map GPIO 0-7 to pins 20-27

        } else if ( i == 8 ) { // UART TX (pin 0)
            gpio_pin = 0;
        } else if ( i == 9 ) { // UART RX (pin 1)
            gpio_pin = 1;
        }
        gpio_init( gpio_pin );

        switch ( globalState.config.gpioDirection[ i ] ) {
        case 0:                             // output
            gpio_set_dir( gpio_pin, true ); // Set as output
            break;
        default:                             // input
            gpio_set_dir( gpio_pin, false ); // Set as input
            break;
        }

        switch ( globalState.config.gpioPulls[ i ] ) {
        case 2:                                       // no pull
            gpio_set_pulls( gpio_pin, false, false ); // No pulls
            break;
        case 1:                                      // pullup
            gpio_set_pulls( gpio_pin, true, false ); // Pull up
            break;
        case 0:                                      // pulldown
            gpio_set_pulls( gpio_pin, false, true ); // Pull down
            break;
        case 3:                                     // bus keeper - weakly retains current logical state when not driven
            gpio_set_pulls( gpio_pin, true, true ); // Both pulls enabled = bus keeper
            break;
        default:
            gpio_set_pulls( gpio_pin, false, true ); // No pulls
            break;
        }
    }
}

int getGPIOIndexFromPin(int pin) {
    for (int i = 0; i < 10; i++) {
        if (gpioDef[i][0] == pin) {
            return i;
        }
    }
    Serial.print("getGPIOIndexFromPin: ");
    Serial.println(pin);
    Serial.println("Failed to find GPIO index");
    Serial.flush();
    return -1;
}

void setGPIO( void ) {
    ///return;
    // Runs on every refreshConnections() - on OG that would re-assert
    // gpio_set_dir()/gpio_put() on the LED/CS bank each refresh.
    if ( routableGpioAbsent( ) ) {
        return;
    }
    // Restore GPIO configurations from jumperlessConfig after
    // refreshConnections()
    for ( int i = 0; i < 10; i++ ) {
        uint8_t gpio_pin = gpioDef[ i ][ 0 ];

        // Skip PWM-enabled pins — setGPIO() must not override the PWM function
        // or drive the pin with gpio_put() while PWM is active.
        if ( globalState.config.gpioPwmEnabled[ i ] ) {
            continue;
        }

        // Skip MicroPython-claimed pins (same contract as readGPIO()).
        // machine.Pin owns dir/pulls until jl_gpio_release_all_pins(); without
        // this, every refreshConnections() stomps e.g. a Pin.PULL_UP back to
        // the persisted config's pulldown and Pin.irq() edges get swallowed.
        if ( globalState.config.gpioPythonOwned[ i ] ) {
            continue;
        }

        // Skip bus-role pins (gpioState 6: the display service's soft-I2C, the
        // oled.cpp precedent). Re-asserting config dir/pulls here put a
        // PULLDOWN on a live bus's ACK window and re-stamped state 4, which
        // then sent core 1's readGPIO down the pull-twiddling float path mid-
        // transaction (sweep finding, high - the mark existed exactly to
        // prevent this and nothing honored it).
        if ( gpioState[ i ] == 6 ) {
            continue;
        }

        // Set direction
        if ( globalState.config.gpioDirection[ i ] == 0 ) {
            gpio_set_dir( gpio_pin, true ); // Set as output
        } else {
            gpio_set_dir( gpio_pin, false ); // Set as input
        }

        // Set pull resistors and update gpioState for animation system
        switch ( globalState.config.gpioPulls[ i ] ) {
        case 0: // pulldown
            gpio_set_pulls( gpio_pin, false, true );
            if ( globalState.config.gpioDirection[ i ] == 1 ) { // input
                gpioState[ i ] = 4;                            // input with pulldown
            }
            break;
        case 1: // pullup
            gpio_set_pulls( gpio_pin, true, false );
            if ( globalState.config.gpioDirection[ i ] == 1 ) { // input
                gpioState[ i ] = 3;                            // input with pullup
            }
            break;
        case 2: // no pull
            gpio_set_pulls( gpio_pin, false, false );
            if ( globalState.config.gpioDirection[ i ] == 1 ) { // input
                gpioState[ i ] = 2;                            // input with no pull
            }
            break;
        case 3: // bus keeper - weakly retains current logical state when not driven
            gpio_set_pulls( gpio_pin, true, true );
            if ( globalState.config.gpioDirection[ i ] == 1 ) { // input
                gpioState[ i ] = 7;                            // bus keeper mode
            }
            break;
        default:
            gpio_set_pulls( gpio_pin, false, false );
            if ( globalState.config.gpioDirection[ i ] == 1 ) { // input
                gpioState[ i ] = 2;                            // input with no pull
            }
            break;
        }

        // Set initial output state for output pins. Only state 1 is HIGH:
        // every other code (2..7, 0xff) is a mode marker, never a level.
        if ( globalState.config.gpioDirection[ i ] == 0 ) {
            gpio_put( gpio_pin, gpioState[ i ] == 1 );
        }
    }
}

int gpioReadWithFloating(
    int pin, unsigned long usDelay ) { // 2 = floating, 1 = high, 0 = low
    // On OG never twiddle pulls/input-enable on this bank (CH446Q CS/RESET,
    // WS2812 data, ADC inputs - see routableGpioAbsent()): just report the
    // plain level. Safe before the lock: on OG every pull/IE-twiddling path
    // is behind the central guard, so no concurrent twiddler exists and a
    // bare gpio_get() needs no serialization.
    if ( routableGpioAbsent( ) ) {
        return gpio_get( pin );
    }
    enum measuredState state = unknownState;
    int settleDelay = 18;
    int reading = -1;
    int readingPulldown = -1;
    int readingPullup = -1;
    // readingGPIO is a real lock, not just a status flag: this function is
    // called concurrently from core 1 (jl_gpio_get / MicroPython) and core 2
    // (readGPIO background scan). Both twiddle the SAME pad's input-enable and
    // pulls; unserialized overlap makes a driven-HIGH pin read low ~40% of the
    // time (one core disables IE right as the other core reads). Spin here
    // until the other core's read finishes (worst case ~200us).
    //
    // 100ms takeover timeout (same pattern as readingADC): a legit hold is
    // ~200us, so a wait this long means the holder crashed or was hard-parked
    // (doorbell idleOtherCore during a flash write) while holding the lock.
    // Taking it over risks one corrupted reading; spinning forever wedges this core
    // (and, from core 0, stops USB).
    unsigned long gpioWaitStart = micros( );
    while ( __atomic_test_and_set( (volatile char *)&readingGPIO, __ATOMIC_ACQUIRE ) ) {
        if ( micros( ) - gpioWaitStart > 100000 ) {
            break; // take it over
        }
        delayMicroseconds( 1 );
    }

    if (gpio_get_function(pin) == GPIO_FUNC_I2C || gpio_get_function(pin) == GPIO_FUNC_UART || pin < 2){
        // Never twiddle pulls/input-enable on these pads - but DO report the
        // level (a hardcoded 0 made a Tx/Rx pin configured as an SIO input read
        // LOW forever; the real read below it was unreachable).
        int plain = gpio_get( pin );
        __atomic_clear( (volatile char *)&readingGPIO, __ATOMIC_RELEASE );  // unlock before early return
        return plain;
    }

    int dir = gpio_get_dir( pin );
    
    if ( dir == 1 ) { // we'll just quickly set the pin to input and read it and
                      // then set it back to whatever it was
    
        if (pin > 1 && gpio_get_function(pin) != GPIO_FUNC_I2C && gpio_get_function(pin) != GPIO_FUNC_UART){
        gpio_set_input_enabled(pin, false);
        gpio_set_input_enabled(pin, true);
        }
        int result = gpio_get( pin );
        __atomic_clear( (volatile char *)&readingGPIO, __ATOMIC_RELEASE );  // unlock before early return
        return result;
    }

    
    int pullupState = 0;
    int pulldownState = 0;
    //if ( gpio_is_pulled_up( pin ) == 0 && gpio_is_pulled_down( pin ) == 0 ) {
        // pullupState = -1;
        // pulldownState = -1;
    //} else 
    if ( gpio_is_pulled_up( pin ) == 1 ) {
        pullupState = 1;
        // The input buffer is left disabled between reads, and a disabled
        // buffer always reads 0 — enable it or this check always returns low.
        gpio_set_input_enabled( pin, true );
        // Allow time for pullup to settle before checking
        delayMicroseconds( settleDelay );
        if ( gpio_get( pin ) == 0 ) { /// don't mess with the pullups if the pin is
                                      /// already being pulled down by external source
            // state = high;
            __atomic_clear( (volatile char *)&readingGPIO, __ATOMIC_RELEASE );  // unlock before early return
            return low;
        }
        gpio_disable_pulls( pin );
    } else if ( gpio_is_pulled_down( pin ) == 1 ) {
        pulldownState = 1;
        
        // Apply RP2350 errata fix FIRST to ensure proper input buffer state
        if (pin >1 && gpio_get_function(pin) != GPIO_FUNC_I2C && gpio_get_function(pin) != GPIO_FUNC_UART){
            gpio_set_input_enabled(pin, false);
            delayMicroseconds(1);
            gpio_set_input_enabled(pin, true);
        }
        
        // Allow time for pulldown to settle before checking
        delayMicroseconds( settleDelay * 3 );  // Extra time for pulldown to take effect
        
        if ( gpio_get( pin ) == 1 ) { /// pin is still HIGH despite pulldown - external pull-up detected
            //gpio_set_pulls(pin, pullupState, pulldownState);
            __atomic_clear( (volatile char *)&readingGPIO, __ATOMIC_RELEASE );  // unlock before early return
            return high;
        }

        gpio_disable_pulls( pin );
    }

    gpio_set_input_enabled( pin, true );
    delayMicroseconds( settleDelay );

    reading = gpio_get( pin );
    gpio_set_input_enabled( pin, false );

    if ( reading != 0 ) { // if the pin is high, check with pulldowns to make sure
                          // it's not floating high

        gpio_set_pulls( pin, false, true );

        // RP2350-E9 errata: enabling the input buffer while the pad is still
        // above ~1V makes the pad leak enough current to overpower the
        // internal pulldown and latch at ~2.2V, which still reads high — so a
        // floating pin randomly reads high instead of floating. Discharge the
        // node with the input buffer disabled (no leakage path), then enable
        // it only to take the reading.
        delayMicroseconds( settleDelay * 3 );

        gpio_set_input_enabled( pin, true );
        delayMicroseconds( 2 );
        readingPulldown = gpio_get( pin );
        gpio_set_input_enabled( pin, false );

        if ( readingPulldown == 0 ) {
            state = floating;
        } else {
            state = high;
        }

    } else { // if the pin is low, check with pullups to make sure it's not
             // floating low
        gpio_set_pulls( pin, true, false );

        // Same ordering as the pulldown check above: charge the node with the
        // input buffer disabled, then enable it only to take the reading.
        delayMicroseconds( settleDelay * 3 );

        gpio_set_input_enabled( pin, true );
        delayMicroseconds( 2 );
        readingPullup = gpio_get( pin );
        gpio_set_input_enabled( pin, false );

        if ( readingPullup == 1 ) {
            state = floating;
        } else {
            state = low;
        }
    }

    gpio_set_pulls( pin, pullupState,
                    pulldownState ); // set the pullups and pulldowns back to
                                     // whatever they were

    // The float checks above leave the input buffer disabled (that's the E9
    // discharge dance, not a resting state) and a disabled buffer always reads
    // 0 — every later plain gpio_get() on this pad (bus keeper, state-6 bus
    // reads, MicroPython) would be stuck low until something re-enabled it.
    gpio_set_input_enabled( pin, true );

    if ( dir == 1 ) {
        /// gpio_set_dir(pin, true); //set the pin back to whatever it was
    }

    __atomic_clear( (volatile char *)&readingGPIO, __ATOMIC_RELEASE );

    return state;
}

// The GPIO function mux differs by MCU: RP2350 adds HSTX, PIO2, XIP_CS1,
// CORESIGHT_TRACE and UART_AUX functions that don't exist on the RP2040.
// File-local: gpio_function_name_for_pin() below is the only reader.
struct gpio_function_name_struct {
    gpio_function_t function;
    char name[10];
    };

static gpio_function_name_struct gpio_function_names[] = {
#if defined(PICO_RP2350)
    { GPIO_FUNC_HSTX, "HSTX" },
#endif
    { GPIO_FUNC_SPI, "SPI" },
    { GPIO_FUNC_UART, "UART" },
    { GPIO_FUNC_I2C, "I2C" },
    { GPIO_FUNC_PWM, "PWM" },
    { GPIO_FUNC_SIO, "SIO" },
    { GPIO_FUNC_PIO0, "PIO0" },
    { GPIO_FUNC_PIO1, "PIO1" },
#if defined(PICO_RP2350)
    { GPIO_FUNC_PIO2, "PIO2" },
#endif
    { GPIO_FUNC_GPCK, "GPCK" },
#if defined(PICO_RP2350)
    { GPIO_FUNC_XIP_CS1, "XIP_CS1" },
    { GPIO_FUNC_CORESIGHT_TRACE, "CORESIGHT" },
#endif
    { GPIO_FUNC_USB, "USB" },
#if defined(PICO_RP2350)
    { GPIO_FUNC_UART_AUX, "UART_AUX" },
#endif
    { GPIO_FUNC_NULL, "NULL" } };

// sizeof-based so the per-MCU entry count above stays correct on both targets.
#define GPIO_FUNCTION_NAMES_COUNT                                              \
    ( (int)( sizeof( gpio_function_names ) / sizeof( gpio_function_names[0] ) ) )

// Register truth for the routable bank (Phase 1b-i): the pin's current mux
// function straight from the pads. There is no shadow function map anymore -
// anything that wants to know what a routable pin is doing asks the
// hardware. idx is a gpioDef index 0..9.
gpio_function_t routableGpioFunction( int idx ) {
    if ( idx < 0 || idx > 9 ) {
        return GPIO_FUNC_NULL;
    }
    return gpio_get_function( (uint)gpioDef[ idx ][ 0 ] );
}

// Pin-aware function name lookup for RP2350
// Function code 9 maps to different peripherals depending on the GPIO pin:
// - XIP_CS1n:    GPIO 0, 8, 19, 47
// - TRACECLK:    GPIO 1
// - TRACEDATA0:  GPIO 2
// - TRACEDATA1:  GPIO 3
// - TRACEDATA2:  GPIO 4
// - TRACEDATA3:  GPIO 5
// - GPIN0:       GPIO 12, 20
// - GPIN1:       GPIO 22
// - GPOUT0:      GPIO 13, 21
// - GPOUT1:      GPIO 14, 23
// - GPOUT2:      GPIO 24
// - GPOUT3:      GPIO 25
const char* gpio_function_name_for_pin( uint gpio, gpio_function_t function ) {
    // Handle function code 9 which has multiple meanings per pin
    if ( function == 9 ) {
        // XIP_CS1 pins
        if ( gpio == 0 || gpio == 8 || gpio == 19 || gpio == 47 ) {
            return "XIP_CS1";
        }
        // Trace pins
        if ( gpio == 1 ) {
            return "TRACECLK";
        }
        if ( gpio == 2 ) {
            return "TRACEDAT0";
        }
        if ( gpio == 3 ) {
            return "TRACEDAT1";
        }
        if ( gpio == 4 ) {
            return "TRACEDAT2";
        }
        if ( gpio == 5 ) {
            return "TRACEDAT3";
        }
        // Clock input pins
        if ( gpio == 12 || gpio == 20 ) {
            return "GPIN0";
        }
        if ( gpio == 22 ) {
            return "GPIN1";
        }
        // Clock output pins
        if ( gpio == 13 || gpio == 21 ) {
            return "GPOUT0";
        }
        if ( gpio == 14 || gpio == 23 ) {
            return "GPOUT1";
        }
        if ( gpio == 24 ) {
            return "GPOUT2";
        }
        if ( gpio == 25 ) {
            return "GPOUT3";
        }
        // Default for F9 on other pins (shouldn't happen, but fallback)
        return "F9_UNK";
    }

    // For all other function codes, use the simple lookup
    // Function codes 0-8 and 10+ have unique meanings.
    // Bound by the actual table size: it's 15 on RP2350 (unchanged) but smaller
    // on RP2040 where the RP2350-only mux functions are compiled out, so a raw
    // `< 15` would index past the end. The F9 special-casing above is RP2350
    // pin mapping; on RP2040 this lookup is best-effort for the debug display.
    // The table is hand-ordered and conditionally compiled, so index != enum
    // value (RP2040 shifts every row by one without HSTX; RP2350's rows 10/11
    // are not USB/UART_AUX). Match on the enum the row carries.
    for ( int k = 0; k < GPIO_FUNCTION_NAMES_COUNT; k++ ) {
        if ( gpio_function_names[ k ].function == function ) {
            return gpio_function_names[ k ].name;
        }
    }

    // GPIO_FUNC_NULL (0x1f) or other special values
    if ( function == GPIO_FUNC_NULL ) {
        return "NULL";
    }

    return "UNKNOWN";
}

void printGPIOState( Stream* target ) {

    
    target->println( );
    target->println(
        "   number:\t\b1\t\b2\t\b3\t\b4\t\b5\t\b6\t\b7\t\b8\t\bTx\t\bRx" );
    
    target->print( "      net:\t" );
    for ( int i = 0; i < 10; i++ ) {
        if ( gpioNet[ i ] == -1 ) {
            target->print( "." );
        } else {
            target->print( gpioNet[ i ] );
        }
        target->print( "\t" );
    }

    target->println( );

    target->print( " function:\t" );
    for ( int i = 0; i < 10; i++ ) {
        target->print( gpio_function_name_for_pin( gpioDef[ i ][ 0 ], routableGpioFunction( i ) ) );

        target->print( "\t" );
    }
    target->println( );
    target->print( "set direction:\t" );
    for ( int i = 0; i < 8; i++ ) {
        switch ( globalState.config.gpioDirection[ i ] ) {
        case 0:
            target->print( "out" );
            break;
        case 1:
            target->print( "in" );
            break;
        }
        target->print( "\t" );
    }
    target->println( );

    target->print( "direction:\t" );
    for ( int i = 0; i < 8; i++ ) {
        switch ( gpio_get_dir( i + 20 ) ) {
        case 1:
            target->print( "out" );
            break;
        case 0:
            target->print( "in" );
            break;
        }
        target->print( "\t" );
    }
    target->println( );
    target->print( "    pulls:\t" );
    for ( int i = 0; i < 10; i++ ) {
        uint8_t pin = i + 20;
        if ( i == 8 ) {
            pin = 0;
        } else if ( i == 9 ) {
            pin = 1;
        }
        uint8_t pulls;
        bool pullup_enabled = gpio_is_pulled_up( pin );
        bool pulldown_enabled = gpio_is_pulled_down( pin );

        if ( pullup_enabled && pulldown_enabled ) {
            pulls = 3; // bus keeper
        } else if ( pullup_enabled ) {
            pulls = 1; // pullup
        } else if ( pulldown_enabled ) {
            pulls = 0; // pulldown
        } else {
            pulls = 2; // no pull
        }

        switch ( pulls ) {
        case 0:
            target->print( "down" );
            break;
        case 1:
            target->print( "up" );
            break;
        case 2:
            target->print( "none" );
            break;
        case 3:
            target->print( "keeper" );
            break;
        }
        target->print( "\t" );
    }
    target->println( );
    target->print( "  reading:\t" );
    for ( int i = 0; i < 10; i++ ) {
        switch ( gpioReading[ i ] ) {
        case 0:
            target->print( "low" );
            break;
        case 1:
            target->print( "high" );
            break;
        case 2:
            target->print( "float" );
            break;
        case 3:
            target->print( "?" );
            break;
        }
        target->print( "\t" );
    }
    target->println( );
}

uint32_t gpioReadingColors[ 50 ] = { 
    0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507,  // Real GPIO
    0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507,                      // Fake GP Out
    0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507,  // Fake GP In 0-9
    0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507,  // Fake GP In 10-19
    0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507, 0x050507,  // Fake GP In 20-29
    0x050507, 0x050507                                                                                   // Fake GP In 30-31
};

volatile bool readingGPIO = false;
unsigned long lastReadGPIOStartTime = 0;
unsigned long readGPIOInterval = 1000;

void __not_in_flash_func(readGPIO)( ) {

    // Symmetric guard for the core1/core2 race: if the other core is mid-read
    // (jl_gpio_get / MicroPython), skip this scan pass instead of contending.
    // Atomic acquire-load pairs with the __atomic_test_and_set/__atomic_clear
    // in gpioReadWithFloating(); a microsecond overlap window remains but the
    // real serialization is that lock — this check only avoids wasting a pass.
    if ( __atomic_load_n( (volatile char *)&readingGPIO, __ATOMIC_ACQUIRE ) ) {
        return;
    }

    if ( micros( ) - lastReadGPIOStartTime < readGPIOInterval ) {
        return;
    }

    lastReadGPIOStartTime = micros( );
    
    // CRITICAL: Memory barrier to ensure Core 2 sees latest ownership flags from Core 1
    // Without this, Core 2 might use cached values and not skip claimed pins
    __dmb();  // Data Memory Barrier
    
    for ( int i = 0; i < 8; i++ ) { // if you want to read the UART pins, set this to 10

        // Skip pins owned by MicroPython for timing-critical operations (e.g., NeoPixels)
        // The volatile keyword + memory barrier ensures we see the latest value from Core 1
        if ( globalState.config.gpioPythonOwned[ i ] ) {
            // Pin is owned by MicroPython - skip to avoid interference with timing-critical operations
            continue;
        }

        // Leave the GPIO alone while an Arduino is being flashed - keep the
        // previous state rather than perturb the programming pins.
        if ( flashingArduino == true ) {
            return;
        }

        uint8_t pin = gpioDef[ i ][ 0 ];
        if ( i == 8 ) {
            pin = gpioDef[ i ][ 0 ];

        } else if ( i == 9 ) {
            pin = gpioDef[ i ][ 0 ];
        }
        if (gpio_get_function(gpioDef[i][0]) == GPIO_FUNC_UART) {
            // int read = gpio_get(pin);
            // gpioReadingColors[i] = read == 0 ? 0x002004 : 0x200400;
            continue;
        }

        if ( gpioNet[ i ] == -1 ) {
            // OUTPUTS keep their 0/1 level: this stamp is the input-pulldown
            // marker, and both appliers hand gpioState[] to gpio_put() as the
            // level, so an unrouted output was driven HIGH on every refresh.
            if ( gpioState[ i ] != 6 && !bcdOwnsPin( i ) &&
                 globalState.config.gpioDirection[ i ] != 0 ) {
                // bus-role marks survive the acquire-to-route window (sweep),
                // and so does a live BCD counter bit: an unrouted counter pin
                // is still driving a real level, and stamping it to 4 here
                // makes the next setGPIO() turn the bit back into an input.
                gpioState[ i ] = 4;
            }
            // continue;
        } else if ( gpioNet[ i ] == -2 ) {
            // gpioState[i] = 6;
            continue;
        } else if ( gpioNet[ i ] == -3 ) {
            // gpioState[i] = 5;
            continue;
        }

        if ( gpioNet[ i ] >= 0 ) {
            int reading = 0;

            if ( globalState.config.gpioDirection[ i ] == 0 ) {
                reading = gpio_get_out_level( gpioDef[ i ][ 0 ] );

                switch ( reading ) {
                case 0:
                    gpioReading[ i ] = 0;
                    gpioReadingColors[ i ] = 0x052302;
                    break;
                case 1:
                    gpioReading[ i ] = 1;
                    gpioReadingColors[ i ] = 0x230205;
                    break;
                }
                continue;
            } else if ( gpioState[ i ] == 6 ) {
                reading = gpio_get( gpioDef[ i ][ 0 ] );
            } else if ( gpioState[ i ] == 7 ) {
                // Bus keeper mode - just read current state, no floating detection
                // needed
                reading = gpio_get( gpioDef[ i ][ 0 ] );
            } else if (gpio_get_function(gpioDef[i][0]) == GPIO_FUNC_UART) {
                // For UART pins, just read the current state without floating detection
                reading = gpio_get( gpioDef[ i ][ 0 ] );
            } else if (gpioReadFloating[i] == 1) {
                reading = gpioReadWithFloating(gpioDef[ i ][ 0 ] ); // check if the pin is floating or has a state
            } else {
                reading = gpio_get( gpioDef[ i ][ 0 ] );
            }

            delayMicroseconds( 2 );
            
            switch ( reading ) {

            case 0:
                gpioReading[ i ] = 0;
                gpioReadingColors[ i ] = 0x002004;
                break;
            case 1:

                gpioReading[ i ] = 1;
                gpioReadingColors[ i ] = 0x200400;
                break;
            case 2:

                gpioReading[ i ] = 2;
            
                gpioReadingColors[ i ] = 0x040408; // just in case it isn't

                break;
            }
        } else {
            gpioReading[ i ] = 3;
        }
        
    }
}

void erattaClearGPIO( int gpio ) {
    // NEW coverage (was unguarded, reachable via cmd_erattaClear on OG): the
    // chip-L crosspoint layout below is the V5 map - on OG these
    // sendXYrawUnchecked() calls would program bogus crosspoints.
    if ( routableGpioAbsent( ) ) {
        return;
    }

    int freeYL = -1;
    if ( gpio == -1 ) {

        // check free y connections on chip L
        for ( int i = 0; i < 8; i++ ) {

            if ( globalState.connections.chipStates[ 11 ].yStatus[ i ] == -1 ) {
                freeYL = i;
                break;
            }
        }

        if ( freeYL == -1 ) {
            // idk do something else if all y connections are taken
            return;
        }

        // we should check if thse connections are already made

        // Unchecked on purpose: this momentary GND<->GPIO bridge IS the
        // discharge - RouteSafety would (correctly) refuse it as a short.
        sendXYrawUnchecked( 11, 15, freeYL, 1 );

        for ( int i = 0; i < 8; i++ ) {
            if ( gpio_get( gpioDef[ i ][ 0 ] ) == 0 ) {
                continue;
            }
            sendXYrawUnchecked( 11, 4 + i, freeYL, 1 );


            sendXYrawUnchecked( 11, 4 + i, freeYL, 0 );
        }

        sendXYrawUnchecked( 11, 15, freeYL, 0 );
    }
}

int probeToggle( int buttonState ) {
    // OG coverage note: this function's ONLY pin mutations flow through
    // toggleGPIO(), which carries the central routableGpioAbsent() guard and
    // returns -2 ("no gpio found") on OG - so the connect path falls through
    // to -6/-3 and the disconnect path to -5/-2 exactly as an empty bank
    // reads today. An entry guard here would be WRONG: the -5 return drives
    // the two-press regular-net disconnect warning, which is live OG
    // functionality. (The DAC block below is dead - `&& false`.)

    // If buttonState is -1, read from hardware (legacy behavior)
    if ( buttonState == -1 ) {
        buttonState = ProbeButton::getInstance().getButtonState();
    }

    if ( buttonState == 0 ) {
        return -1; // no button pressed
    }

    // Handle DAC voltage control for nets 4 and 5
    if ( (brightenedNet == 4 || brightenedNet == 5 )&& false) {
        float currentVoltage = getDacVoltage( brightenedNet == 4 ? 0 : 1 );
        float dacStep = 0.25; // Default step size
        float newVoltage = currentVoltage;

        // if ( buttonState == 2 ) { // Connect button - increase voltage
        //     newVoltage = currentVoltage + dacStep;
        //     if ( newVoltage > 8.0 )
        //         newVoltage = 8.0;        // Clamp to max
        // } else if ( buttonState == 1 ) { // Disconnect button - decrease voltage
        //     newVoltage = currentVoltage - dacStep;
        //     if ( newVoltage < -8.0 )
        //         newVoltage = -8.0; // Clamp to min
        // }

        // // Set the new voltage (setDac functions update globalState.power)
        // if ( brightenedNet == 4 ) {
        //     setDac0voltage( newVoltage, 1, 0, true );
        // } else {
        //     setDac1voltage( newVoltage, 1, 0, true );
        // }

        // Reset the highlight timer to keep DAC highlighted during adjustment
        highlightTimer = millis( );

        // Update display - show only current voltage
        Serial.print( "\r                                 \r" );
        Serial.printf( "DAC %d   %0.2f V", brightenedNet == 4 ? 0 : 1, newVoltage );
        Serial.flush( );

        char oledString[ 30 ];
        sprintf( oledString, "DAC %d\n%0.2f V", brightenedNet == 4 ? 0 : 1,
                 newVoltage );
        oled.clearPrintShow( oledString, 1, true, true, true );

        return brightenedNet; // Return the DAC net number
    }

    if ( buttonState == 2 ) { // connect button
        int toggleResult = toggleGPIO( 2, -1 );

        if ( toggleResult >= 0 ) {
            return toggleResult;
        } else {
            if ( brightenedNet > 0 ) {
                return -6; // no net highlighted - connect button pressed
            }
            return -3; // no gpio connected - connect button pressed
        }
    }

    if ( buttonState == 1 ) { // disconnect button

        if ( brightenedNet > 0 ) {
            int toggleResult = toggleGPIO( 2, -1, 1 );
            if ( toggleResult != -2 ) { //-2 means gpio is not found/connected
                // GPIO output is connected - return -4 to unhighlight it
                // Note: Don't clear brightenedNet here, let caller handle it
                return -4; // gpio output is connected - disconnect button pressed
            } else {
                // No GPIO output on this net - this is a regular net that might have connections
                return -5; // no gpio output - disconnect button pressed on regular net
            }
        } else {

            return -2; // no net highlighted - disconnect button pressed
        }
    }

    return -1;
}

int toggleGPIO( int lowHigh, int gpio, int onlyCheck ) {
    // NEW coverage (was unguarded): gpio_put()/dir mutations on the gpioDef
    // bank. -2 reads as "no gpio found/connected" to both probeToggle paths -
    // the true answer on OG, where this bank doesn't exist.
    if ( routableGpioAbsent( ) ) {
        return -2;
    }

    int gpioOutputFound = -2;
    if ( gpio >= 0 && gpio <= 9 ) {
        // An explicit in-range arg is the GPIO INDEX (0..9), resolved to its
        // physical pin through gpioDef. (Pre-fix, an explicit arg skipped the
        // search entirely, leaving gpioOutputFound = -2 - negative-index reads
        // of gpioDirection/gpioDef, a stray gpioState[] write, and gpio_put()
        // on the raw 0..9 value as a physical pin. Latent: no live caller
        // passes an explicit arg today, only probeToggle with -1.)
        gpioOutputFound = gpio;
        gpio = gpioDef[ gpioOutputFound ][ 0 ];
    } else {
        for ( int i = 0; i < 10; i++ ) {
            // Keep scanning past input pins on the net: only an OUTPUT
            // (direction 0) match ends the search. (The old loop broke on the
            // first gpioNet match even when that pin was an input, shadowing
            // an output later in the bank on the same net -> spurious -2.)
            if ( gpioNet[ i ] == brightenedNet &&
                 globalState.config.gpioDirection[ i ] == 0 ) {
                gpio = gpioDef[ i ][ 0 ];
                gpioOutputFound = i;
                break;
            }
        }
        if ( gpioOutputFound == -2 ) {
            return -2;
        }
        // return -2;
    }

    if ( onlyCheck == 1 ) {
        return gpioOutputFound;
    }

    if ( globalState.config.gpioDirection[ gpioOutputFound ] == 0 ) {

        if ( lowHigh == 0 ) {
            gpio_put( gpio, 0 );
            gpioState[ gpioDef[ gpioOutputFound ][ 2 ] ] = 0;
            Serial.print( "\r                                  \r" );
            Serial.print( " gpio " );
            Serial.print( gpioDef[ gpioOutputFound ][ 2 ] + 1 );
            // printNodeOrName(gpioDef[gpioOutputFound][1], 1);
            Serial.print( "\t" );
            Serial.print( gpio_get_out_level( gpio ) ? "high" : "low" );
            Serial.print( " > " );
            Serial.print( "low" );
            Serial.flush( );
            return 0;
        } else if ( lowHigh == 1 ) {
            gpio_put( gpio, 1 );
            gpioState[ gpioDef[ gpioOutputFound ][ 2 ] ] = 1;
            Serial.print( "\r                                  \r" );
            Serial.print( " gpio " );
            // Serial.print(gpioDef[gpioOutputFound][0]);
            Serial.print( gpioDef[ gpioOutputFound ][ 2 ] + 1 );
            Serial.print( "\t" );
            Serial.print( gpio_get_out_level( gpio ) ? "high" : "low" );
            Serial.print( " > " );
            Serial.print( "high" );
            // Serial.print();
            Serial.flush( );
            return 1;
        } else {
            bool currentState = gpio_get_out_level( gpio );
            gpioState[ gpioDef[ gpioOutputFound ][ 2 ] ] = !currentState;
            gpio_put( gpio, !currentState );
            Serial.print( "\r                                  \r" );
            Serial.print( " gpio " );
            Serial.print( gpioDef[ gpioOutputFound ][ 2 ] + 1 );
            Serial.print( "\t " );
            Serial.print( currentState ? "high" : "low" );
            Serial.print( " > " );
            Serial.print( !currentState ? "high" : "low" );
           // Serial.println( );
            Serial.flush( );
            return !currentState;
        }
    }
    return -1;
}

/// @brief check if any measurements or gpio outputs are connected
/// @return  0 = gpio output, 1 = gpio input, 2 = adc, -1 if no measurements or
/// outputs are connected
int anythingInteractiveConnected( int net ) {

    if ( anyAdcConnected( net ) != -1 ) {
        // Serial.print("adc connected");
        return 2;
    }
    if ( anyGpioOutputConnected( net ) != -1 ) {
        // Serial.print("gpio output connected");
        return 0;
    }
    if ( anyGpioInputConnected( net ) != -1 ) {
        // Serial.print("gpio input connected");
        return 1;
    }
    // Serial.print("no interactive connected");
    return -1;
}

/// @brief check if any gpio outputs are connected
/// @return  gpio number if a gpio output is connected, -1 if no outputs are
/// connected (remember user facing gpio numbers are 1-8, this will return 0-10)
int anyGpioOutputConnected( int net ) {
    if ( net == -1 ) {
        for ( int i = 0; i < 10; i++ ) {
            if ( gpioNet[ i ] > 0 && gpioNet[ i ] <= numberOfNets ) {
                if ( globalState.config.gpioDirection[ i ] == 0 ) {
                    // Only treat as GPIO output if pin function is SIO
                    if ( routableGpioFunction( i ) == GPIO_FUNC_SIO ) {
                        return i;
                    }
                }
            }
        }
    } else {
        for ( int i = 0; i < 10; i++ ) {
            if ( gpioNet[ i ] == net ) {
                if ( globalState.config.gpioDirection[ i ] == 0 ) {
                    // Only treat as GPIO output if pin function is SIO
                    if ( routableGpioFunction( i ) == GPIO_FUNC_SIO ) {
                        return i;
                    }
                }
            }
        }
    }
    return -1;
}




/// @brief check if any gpio inputs are connected
/// @return  gpio number if a gpio input is connected, -1 if no inputs are
/// connected (remember user facing gpio numbers are 1-8, this will return 0-10)
int anyGpioInputConnected( int net ) {
    if ( net == -1 ) {
        for ( int i = 0; i < 10; i++ ) {
            if ( gpioNet[ i ] > 0 && gpioNet[ i ] <= numberOfNets ) {
                if ( globalState.config.gpioDirection[ i ] == 1 ) {
                    if ( routableGpioFunction( i ) == GPIO_FUNC_SIO ) {
                        return i;
                    }
                }
            }
        }
        return -1;
    } else {
        for ( int i = 0; i < 10; i++ ) {
            if ( gpioNet[ i ] == net ) {
                if ( globalState.config.gpioDirection[ i ] == 1 ) {
                    if ( routableGpioFunction( i ) == GPIO_FUNC_SIO ) {
                        return i;
                    }
                }
            }
        }
    }
    return -1;
}

/// @brief check if any measurements are connected
/// @return -1 if no measurements are connected, return adc number if a
/// measurement is connected
int anyAdcConnected( int net ) {
    if ( net == -1 ) {
        for ( int i = 0; i < 8; i++ ) {
            // Serial.print("showADCreadings[i]: ");
            // Serial.println(showADCreadings[i]);

            if ( showADCreadings[ i ] > 0 && showADCreadings[ i ] <= numberOfNets &&
                 i != 7 ) {
                return i;
            }
        }
    } else {
        for ( int i = 0; i < 8; i++ ) {
            if ( showADCreadings[ i ] == net ) {
                return i;
            }
        }
    }
    return -1;
}

// The PWM family (8 entry points below) resolves gpio_pin 1-8 through gpioDef
// to physical pins 20-27 - on OG those are real control lines (see
// routableGpioAbsent()), so each opens with the central guard returning a
// SILENT -1: the MicroPython jl_pwm_* wrappers and DisplayBus call these with
// no OG gate of their own and depend on the bare -1. (The old OG-only
// "PWM isn't available" Serial-printing helper and its 4 call blocks were
// statically unreachable - each sat behind a primary guard's unconditional
// return -1 - and are deleted with this change.)

// Slow PWM Functions (for frequencies below 10Hz)
// Hardware timer callback for slow PWM
bool __not_in_flash_func( slowPWMTimerCallback )( repeating_timer_t* rt ) {
    // Get the GPIO index from the user data
    int gpio_index = (int)(uintptr_t)rt->user_data;

    // Increment counter
    gpioSlowPWMCounter[ gpio_index ]++;

    // Check if we've reached the period
    if ( gpioSlowPWMCounter[ gpio_index ] >= gpioSlowPWMPeriod[ gpio_index ] ) {
        gpioSlowPWMCounter[ gpio_index ] = 0; // Reset counter
    }

    // Set pin state based on duty cycle
    int physical_pin = gpioDef[ gpio_index ][ 0 ];
    if ( gpioSlowPWMCounter[ gpio_index ] < gpioSlowPWMDutyTicks[ gpio_index ] ) {
        gpio_put( physical_pin, 1 ); // HIGH
    } else {
        gpio_put( physical_pin, 0 ); // LOW
    }

    return true; // Continue timer
}

// Setup slow PWM using hardware timer
int setupSlowPWM( int gpio_pin, float frequency, float duty_cycle ) {
    if ( routableGpioAbsent( ) ) {
        return -1; // silent by contract: jl_pwm_* / DisplayBus depend on bare -1
    }
    // Validate GPIO pin number (1-8 for regular GPIO pins)
    if ( gpio_pin < 1 || gpio_pin > 8 ) {
        return -1; // Invalid pin
    }

    // Validate frequency (0.001Hz to 10Hz for slow PWM)
    if ( frequency < 0.001 || frequency > 10.0 ) {
        return -2; // Invalid frequency
    }

    // Validate duty cycle (0.0 to 1.0)
    if ( duty_cycle < 0.0 || duty_cycle > 1.0 ) {
        return -3; // Invalid duty cycle
    }

    int gpio_index = gpio_pin - 1;                 // Convert to 0-based index
    int physical_pin = gpioDef[ gpio_index ][ 0 ]; // Get physical pin number

    // Stop any existing slow PWM on this pin
    if ( gpioSlowPWMEnabled[ gpio_index ] ) {
        cancel_repeating_timer( &gpioSlowPWMTimers[ gpio_index ] );
        gpioSlowPWMEnabled[ gpio_index ] = false;
    }

    // Configure pin as output
    gpio_set_function( physical_pin, GPIO_FUNC_SIO );
    gpio_set_dir( physical_pin, true );
    gpio_put( physical_pin, 0 ); // Start low

    // A pin coming down from a fast generator gives it up here (this used to
    // leave the slice running behind the re-muxed pad, and would leak a state
    // machine now).
    gpioPwmLeaveFast( gpio_index );

    // Calculate timer parameters
    // Use 1ms timer resolution for good precision
    uint32_t timer_interval_us = 1000; // 1ms intervals
    // Nearest whole millisecond, from the function every readout uses
    // (PwmFreqStep.h), so the screen shows the period that runs here.
    uint32_t period_ms = pwmFreqSlowPeriodMs( frequency );
    uint32_t duty_ms = (uint32_t)( period_ms * duty_cycle );

    // Convert to timer ticks
    gpioSlowPWMPeriod[ gpio_index ] = period_ms;  // Period in ms
    gpioSlowPWMDutyTicks[ gpio_index ] = duty_ms; // Duty cycle in ms
    gpioSlowPWMCounter[ gpio_index ] = 0;

    // Start the repeating timer
    bool success = add_repeating_timer_ms( -1, slowPWMTimerCallback,
                                           (void*)(uintptr_t)gpio_index,
                                           &gpioSlowPWMTimers[ gpio_index ] );
    if ( !success ) {
        return -4; // Timer setup failed
    }

    // Update state tracking
    gpioPWMFrequency[ gpio_index ] = frequency;
    gpioPWMDutyCycle[ gpio_index ] = duty_cycle;
    gpioSlowPWMEnabled[ gpio_index ] = true;
    gpioPWMEnabled[ gpio_index ] = false; // Not using hardware PWM
    s_gpioPwmFreqSet |= (uint16_t)( 1u << gpio_index );

    // Update config
    globalState.config.gpioPwmFrequency[ gpio_index ] = frequency;
    globalState.config.gpioPwmDutyCycle[ gpio_index ] = duty_cycle;
    globalState.config.gpioPwmEnabled[ gpio_index ] = true;
    globalState.markDirty();

    return 0; // Success
}

// Set slow PWM duty cycle
int setSlowPWMDutyCycle( int gpio_pin, float duty_cycle ) {
    if ( routableGpioAbsent( ) ) {
        return -1; // silent by contract: jl_pwm_* / DisplayBus depend on bare -1
    }
    // Validate GPIO pin number (1-8 for regular GPIO pins)
    if ( gpio_pin < 1 || gpio_pin > 8 ) {
        return -1; // Invalid pin
    }

    // Validate duty cycle (0.0 to 1.0)
    if ( duty_cycle < 0.0 || duty_cycle > 1.0 ) {
        return -2; // Invalid duty cycle
    }

    int gpio_index = gpio_pin - 1; // Convert to 0-based index

    // Check if slow PWM is enabled
    if ( !gpioSlowPWMEnabled[ gpio_index ] ) {
        // Set up slow PWM with default frequency if not already enabled
        float default_freq = ( gpioPWMFrequency[ gpio_index ] < 0.01 )
                                 ? 1.0
                                 : gpioPWMFrequency[ gpio_index ];
        return setupSlowPWM( gpio_pin, default_freq, duty_cycle );
    }

    // Update duty cycle
    uint32_t period_ms = gpioSlowPWMPeriod[ gpio_index ];
    uint32_t duty_ms = (uint32_t)( period_ms * duty_cycle );
    gpioSlowPWMDutyTicks[ gpio_index ] = duty_ms;
    gpioPWMDutyCycle[ gpio_index ] = duty_cycle;
    globalState.config.gpioPwmDutyCycle[ gpio_index ] = duty_cycle;
    globalState.markDirty();

    return 0; // Success
}

// Set slow PWM frequency
int setSlowPWMFrequency( int gpio_pin, float frequency ) {
    if ( routableGpioAbsent( ) ) {
        return -1; // silent by contract: jl_pwm_* / DisplayBus depend on bare -1
    }
    // Validate GPIO pin number (1-8 for regular GPIO pins)
    if ( gpio_pin < 1 || gpio_pin > 8 ) {
        return -1; // Invalid pin
    }

    // Validate frequency (0.001Hz to 10Hz for slow PWM)
    if ( frequency < 0.001 || frequency > 10.0 ) {
        return -2; // Invalid frequency
    }

    int gpio_index = gpio_pin - 1; // Convert to 0-based index

    // Check if slow PWM is enabled
    if ( !gpioSlowPWMEnabled[ gpio_index ] ) {
        // Set up slow PWM with default duty cycle if not already enabled
        float default_duty = ( gpioPWMDutyCycle[ gpio_index ] < 0.0 ||
                               gpioPWMDutyCycle[ gpio_index ] > 1.0 )
                                 ? 0.5
                                 : gpioPWMDutyCycle[ gpio_index ];
        return setupSlowPWM( gpio_pin, frequency, default_duty );
    }

    // Re-setup slow PWM with new frequency
    return setupSlowPWM( gpio_pin, frequency, gpioPWMDutyCycle[ gpio_index ] );
}

// Stop slow PWM
int stopSlowPWM( int gpio_pin ) {
    if ( routableGpioAbsent( ) ) {
        return -1; // silent by contract: jl_pwm_* / DisplayBus depend on bare -1
    }
    // Validate GPIO pin number (1-8 for regular GPIO pins)
    if ( gpio_pin < 1 || gpio_pin > 8 ) {
        return -1; // Invalid pin
    }

    int gpio_index = gpio_pin - 1;                 // Convert to 0-based index
    int physical_pin = gpioDef[ gpio_index ][ 0 ]; // Get physical pin number

    // Stop the timer
    if ( gpioSlowPWMEnabled[ gpio_index ] ) {
        cancel_repeating_timer( &gpioSlowPWMTimers[ gpio_index ] );
        gpioSlowPWMEnabled[ gpio_index ] = false;
    }

    // Set pin low and back to input
    gpio_put( physical_pin, 0 );
    gpio_set_function( physical_pin, GPIO_FUNC_SIO );
    gpio_set_dir( physical_pin, false );

    // Update state tracking. The fast flag is never set next to the timer's,
    // but this write must not be the one that strands a state machine.
    gpioPwmLeaveFast( gpio_index );
    gpioPWMEnabled[ gpio_index ] = false;
    globalState.config.gpioPwmEnabled[ gpio_index ] = false;
    globalState.markDirty();

    // Restore gpioState to LOW so setGPIO() drives the pin LOW on the next refresh.
    gpioState[ gpio_index ] = 0;

    return 0; // Success
}

// PWM Functions
int setupPWM( int gpio_pin, float frequency, float duty_cycle ) {
    if ( routableGpioAbsent( ) ) {
        return -1; // silent by contract: jl_pwm_* / DisplayBus depend on bare -1
    }
    // Validate GPIO pin number (1-8 for regular GPIO pins)
    if ( gpio_pin < 1 || gpio_pin > 8 ) {
        return -1; // Invalid pin
    }

    // Validate frequency (0.01Hz to 62.5MHz)
    if ( frequency < 0.01 || frequency > 62500000.0 ) {
        return -2; // Invalid frequency
    }

    // For frequencies below 10Hz, use slow PWM with hardware timer
    if ( frequency < 10.0 ) {
        return setupSlowPWM( gpio_pin, frequency, duty_cycle );
    }

    int gpio_index = gpio_pin - 1;                 // Convert to 0-based index
    int physical_pin = gpioDef[ gpio_index ][ 0 ]; // Get physical pin number
    uint32_t clkHz = clock_get_hz( clk_sys );

    // Which generator: the pair's slice, unless the partner is running on it
    // at a setting this request is not - then a state machine of this pin's
    // own (see gpioPwmPio* above), and the partner is not touched. Decided,
    // claimed and set up BEFORE anything this pin has is torn down, so a
    // refusal changes nothing.
    int partner = gpio_index ^ 1;
    bool wantPio = gpioPwmOnSlice( partner ) &&
                   ( !pwmFreqSameSlice( frequency, gpioPWMFrequency[ partner ], clkHz ) ||
                     ( s_gpioPwmLiveEdit && gpioPwmOnPio( gpio_index ) ) );
    if ( wantPio ) {
        // A state machine tops out at clk / 4. Keep the request inside that,
        // so the number that is stored means the same frequency whichever
        // generator a reloaded slot puts this pin on.
        float pioTop = (float)clkHz / (float)PWM_FREQ_PIO_MIN_COUNT;
        if ( frequency > pioTop ) {
            frequency = pioTop;
        }
        bool fresh = !gpioPwmOnPio( gpio_index );
        if ( fresh && !gpioPwmPioFind( gpio_index, true ) ) {
            gpioPwmPrintNoPio( gpio_index );
            return -5; // no state machine free
        }
        if ( !gpioPwmPioStart( gpio_index, frequency, duty_cycle ) ) {
            // Not reachable - the block's pin window was checked at the claim.
            if ( fresh ) {
                gpioPwmPioRelease( gpio_index );
            }
            return -5;
        }
        if ( fresh ) {
            gpioPwmPrintPioNote( gpio_index ); // why this pin is not on its PWM slice
        }
    }

    // A slow (timer) PWM on this pin dies first: left alone its 1 ms callback
    // kept gpio_put-ing the pad under the hardware PWM, and every later
    // setPWMDutyCycle()/setPWMFrequency() saw the stale flag and took the slow
    // path (setupSlowPWM tears down the other direction already).
    if ( gpioSlowPWMEnabled[ gpio_index ] ) {
        cancel_repeating_timer( &gpioSlowPWMTimers[ gpio_index ] );
        gpioSlowPWMEnabled[ gpio_index ] = false;
    }

    if ( !wantPio ) {
        // The slice. A state machine this pin held is not needed any more.
        gpioPwmPioRelease( gpio_index );
        gpio_set_function( physical_pin, GPIO_FUNC_PWM );

        // Find out which PWM slice is connected to this GPIO
        uint slice_num = pwm_gpio_to_slice_num( physical_pin );

        // The divider and count come from the function every readout uses
        // (PwmFreqStep.h), against the clock the slice really runs from, so
        // the screen shows the frequency that is set here. (It was a
        // hard-coded 150 MHz and a truncated count: every request ran a
        // little fast, and "62.5 MHz" was 75.) With the partner on the slice
        // these are the numbers it already holds - that is what sent this
        // request here - so the partner does not move.
        uint32_t divider, count;
        pwmFreqSliceParams( frequency, clkHz, &divider, &count );
        uint32_t wrap = count - 1;

        // Set the PWM parameters
        pwm_set_clkdiv( slice_num, divider );
        pwm_set_wrap( slice_num, wrap );

        // Set duty cycle
        uint32_t level = (uint32_t)( duty_cycle * ( wrap + 1 ) );
        pwm_set_gpio_level( physical_pin, level );

        // Enable PWM
        pwm_set_enabled( slice_num, true );
    }

    // Update state tracking
    gpioPWMFrequency[ gpio_index ] = frequency;
    gpioPWMDutyCycle[ gpio_index ] = duty_cycle;
    gpioPWMEnabled[ gpio_index ] = true;
    s_gpioPwmFreqSet |= (uint16_t)( 1u << gpio_index );

    // Update config
    globalState.config.gpioPwmFrequency[ gpio_index ] = frequency;
    globalState.config.gpioPwmDutyCycle[ gpio_index ] = duty_cycle;
    globalState.config.gpioPwmEnabled[ gpio_index ] = true;
    globalState.markDirty();

    // The slice now runs what the partner's state machine was claimed to
    // make: the partner joins it and the machine goes back.
    gpioPwmHandBackIfMatched( gpio_index );

    return 0; // Success
}

int setPWMDutyCycle( int gpio_pin, float duty_cycle ) {
    if ( routableGpioAbsent( ) ) {
        return -1; // silent by contract: jl_pwm_* / DisplayBus depend on bare -1
    }
    // Validate GPIO pin number (1-8 for regular GPIO pins)
    if ( gpio_pin < 1 || gpio_pin > 8 ) {
        return -1; // Invalid pin
    }

    // Validate duty cycle (0.0 to 1.0)
    if ( duty_cycle < 0.0 || duty_cycle > 1.0 ) {
        return -2; // Invalid duty cycle
    }

    int gpio_index = gpio_pin - 1;                 // Convert to 0-based index
    int physical_pin = gpioDef[ gpio_index ][ 0 ]; // Get physical pin number

    // Check if slow PWM is enabled
    if ( gpioSlowPWMEnabled[ gpio_index ] ) {
        return setSlowPWMDutyCycle( gpio_pin, duty_cycle );
    }

    // Check if regular PWM is enabled
    if ( !gpioPWMEnabled[ gpio_index ] ) {
        // Set up PWM with default frequency if not already enabled
        float default_freq = ( gpioPWMFrequency[ gpio_index ] < 0.01 )
                                 ? 1000.0
                                 : gpioPWMFrequency[ gpio_index ];
        return setupPWM( gpio_pin, default_freq, duty_cycle );
    }

    // Re-setup PWM with the new duty cycle (simpler approach)
    return setupPWM( gpio_pin, gpioPWMFrequency[ gpio_index ], duty_cycle );
}

int setPWMFrequency( int gpio_pin, float frequency ) {
    if ( routableGpioAbsent( ) ) {
        return -1; // silent by contract: jl_pwm_* / DisplayBus depend on bare -1
    }
    // Validate GPIO pin number (1-8 for regular GPIO pins)
    if ( gpio_pin < 1 || gpio_pin > 8 ) {
        return -1; // Invalid pin
    }

    // Validate frequency (0.01Hz to 62.5MHz)
    if ( frequency < 0.01 || frequency > 62500000.0 ) {
        return -2; // Invalid frequency
    }

    int gpio_index = gpio_pin - 1; // Convert to 0-based index

    // Check if slow PWM is enabled
    if ( gpioSlowPWMEnabled[ gpio_index ] ) {
        return setSlowPWMFrequency( gpio_pin, frequency );
    }

    // Check if regular PWM is enabled
    if ( !gpioPWMEnabled[ gpio_index ] ) {
        // Set up PWM with default duty cycle if not already enabled
        float default_duty = ( gpioPWMDutyCycle[ gpio_index ] < 0.0 ||
                               gpioPWMDutyCycle[ gpio_index ] > 1.0 )
                                 ? 0.5
                                 : gpioPWMDutyCycle[ gpio_index ];
        return setupPWM( gpio_pin, frequency, default_duty );
    }

    // Re-setup PWM with new frequency
    return setupPWM( gpio_pin, frequency, gpioPWMDutyCycle[ gpio_index ] );
}

int stopPWM( int gpio_pin ) {
    if ( routableGpioAbsent( ) ) {
        return -1; // silent by contract: jl_pwm_* / DisplayBus depend on bare -1
    }
    // Validate GPIO pin number (1-8 for regular GPIO pins)
    if ( gpio_pin < 1 || gpio_pin > 8 ) {
        return -1; // Invalid pin
    }

    int gpio_index = gpio_pin - 1;                 // Convert to 0-based index
    int physical_pin = gpioDef[ gpio_index ][ 0 ]; // Get physical pin number

    // Check if slow PWM is enabled
    if ( gpioSlowPWMEnabled[ gpio_index ] ) {
        return stopSlowPWM( gpio_pin );
    }

    // The pad leaves its generator first, then the generator is given up:
    // the state machine goes back, or the slice stops unless the partner is
    // still on it (halting it froze the neighbour's PWM at whatever level it
    // was at while its flags still said "running") - and a partner that was
    // on a state machine only because this pin held the slice moves onto it.
    gpio_set_function( physical_pin, GPIO_FUNC_SIO );
    gpioPwmLeaveFast( gpio_index );

    // Update state tracking
    gpioPWMEnabled[ gpio_index ] = false;
    globalState.config.gpioPwmEnabled[ gpio_index ] = false;
    globalState.markDirty();

    // Restore gpioState to LOW so setGPIO() drives the pin LOW on the next refresh.
    // (The pin is now in SIO/output mode; drive it LOW immediately to match.)
    gpioState[ gpio_index ] = 0;
    gpio_put( physical_pin, 0 );

    return 0; // Success
}

void updateStateFromGPIOConfig(int onlyIdx) {
  if ( routableGpioAbsent( ) ) {
    return;
  }
  // NOTE: the probe's GPIO buffer-power claim (debug.probe_power_gpio) holds
  // one of these pins output-HIGH; forcing it through the "output starts
  // low" default here grounded ROUTABLE_BUFFER_IN and broke measure-mode
  // probing with the claim bridge still in place. Skip the claimed pin.
  // (An old stray `break` also made this function only ever touch the FIRST
  // SIO pin - i.e. GPIO_1, the usual claim - regardless of which pin the
  // caller had changed. Callers now pass the index they modified.)
  int claimIdx = probeGpioPowerClaimIdx();

  for (int i = 0; i < 10; i++) {  // Changed from 8 to 10 to include UART pins
    // Map gpioState to direction and pull settings

    int gpio_pin = gpioDef[i][0];  // Map GPIO 0-7 to pins 20-27
    if (onlyIdx >= 0 && i != onlyIdx) {
      continue;
    }
    if (i == claimIdx) {
      continue;
    }
    if (routableGpioFunction(i) == GPIO_FUNC_SIO) {

      switch (globalState.config.gpioDirection[i]) {
        case 0: { // output: a NEW output starts low, an existing one keeps its level
          bool wasOut = gpio_is_dir_out(gpio_pin);
          gpioState[i] = (wasOut && gpio_get_out_level(gpio_pin)) ? 1 : 0;
          gpio_set_dir(gpio_pin, true);  // Set as output
          gpio_set_pulls(gpio_pin, false, false);  // No pulls
          if (!wasOut) {
            // gpio_set_dir only flips OE; a stale SIO OUT latch (from a PWM
            // level, an earlier HIGH) would drive the row HIGH the moment the
            // pin became an output. This put used to be commented out.
            gpio_put(gpio_pin, 0);
          }
          break;
        }
        case 1: // input (pulls per config)
          switch (globalState.config.gpioPulls[i]) {
            case 0: // pulldown
              gpioState[i] = 4;
              gpio_set_dir(gpio_pin, false);  // Set as input
              gpio_set_pulls(gpio_pin, false, true);  // Pull down
              break;
            case 1: // pullup
              gpioState[i] = 3;
              gpio_set_dir(gpio_pin, false);  // Set as input
              gpio_set_pulls(gpio_pin, true, false);  // Pull up
              break;
            case 2: // no pull
              gpioState[i] = 2;
              gpio_set_dir(gpio_pin, false);  // Set as input
              gpio_set_pulls(gpio_pin, false, false);  // No pulls
              break;
            case 3: // bus keeper
              gpioState[i] = 7;  // New state for bus keeper
              gpio_set_dir(gpio_pin, false);  // Set as input
              gpio_set_pulls(gpio_pin, true, true);  // Both pulls enabled = bus keeper
              break;

            }
          break;

        }

      }
    }
  }

void updateGPIOConfigFromState(int onlyIdx) {
  if ( routableGpioAbsent( ) ) {
    return;
  }
  // Serial.println("updateGPIOConfigFromState");
  // Serial.flush();
  // return;
  int changed = 0;
  for (int i = 0; i < 10; i++) {  // Changed from 8 to 10 to include UART pins
    // Map gpioState to direction and pull settings
    // onlyIdx >= 0: the caller changed ONE pin's gpioState - copying the
    // whole bank turned core 1's readGPIO stamps into config for every
    // unrouted pin (input-pulldown over the user's own settings).
    if (onlyIdx >= 0 && i != onlyIdx) {
      continue;
    }

    int gpio_pin = gpioDef[i][0];  // Map GPIO 0-7 to pins 20-27

    // Skip MicroPython-claimed pins (same contract as readGPIO()/setGPIO()):
    // machine.Pin owns dir/pulls until jl_gpio_release_all_pins(), and claimed
    // pins report GPIO_FUNC_SIO so they'd otherwise be stomped right here.
    if (globalState.config.gpioPythonOwned[i]) {
      continue;
    }

    if (routableGpioFunction(i) == GPIO_FUNC_SIO) {

      switch (gpioState[i]) {
        case 0: // output low
          if (globalState.config.gpioDirection[i] != 0 || globalState.config.gpioPulls[i] != 2) {
            changed = 1;
            }
          globalState.config.gpioDirection[i] = 0; // output
          globalState.config.gpioPulls[i] = 2; // no pull
          gpio_set_dir(gpio_pin, true);  // Set as output
          gpio_set_pulls(gpio_pin, false, false);  // No pulls
          break;
        case 1: // output high
          if (globalState.config.gpioDirection[i] != 0 || globalState.config.gpioPulls[i] != 2) {
            changed = 1;
            }
          globalState.config.gpioDirection[i] = 0; // output
          globalState.config.gpioPulls[i] = 2;
          gpio_set_dir(gpio_pin, true);  // Set as output
          gpio_set_pulls(gpio_pin, false, false);  // No pulls
          break;
        case 2: // input
          if (globalState.config.gpioDirection[i] != 1 || globalState.config.gpioPulls[i] != 2) {
            changed = 1;
            }
          globalState.config.gpioDirection[i] = 1; // input
          globalState.config.gpioPulls[i] = 2; // no pull
          gpio_set_dir(gpio_pin, false);  // Set as input
          gpio_set_pulls(gpio_pin, false, false);  // No pulls
          break;
        case 3: // input pullup
          if (globalState.config.gpioDirection[i] != 1 || globalState.config.gpioPulls[i] != 1) {
            changed = 1;
            }
          globalState.config.gpioDirection[i] = 1; // input
          globalState.config.gpioPulls[i] = 1; // pullup
          gpio_set_dir(gpio_pin, false);  // Set as input
          gpio_set_pulls(gpio_pin, true, false);  // Pull up
          break;
        case 4: // input pulldown
          if (globalState.config.gpioDirection[i] != 1 || globalState.config.gpioPulls[i] != 0) {
            changed = 1;
            }
          globalState.config.gpioDirection[i] = 1; // input
          globalState.config.gpioPulls[i] = 0; // pulldown
          gpio_set_dir(gpio_pin, false);  // Set as input
          gpio_set_pulls(gpio_pin, false, true);  // Pull down
          break;
        case 5: // unknown
          if (globalState.config.gpioDirection[i] != 1 || globalState.config.gpioPulls[i] != 0) {
            changed = 1;
            }
          globalState.config.gpioDirection[i] = 1; // default to input
          globalState.config.gpioPulls[i] = 0; // default to pulldown
          gpio_set_dir(gpio_pin, false);  // Set as input
          gpio_set_pulls(gpio_pin, false, true);  // Pull down
          break;
        case 6: // do nothing
          break;
        case 7: // bus keeper
          if (globalState.config.gpioDirection[i] != 1 || globalState.config.gpioPulls[i] != 3) {
            changed = 1;
            }
          globalState.config.gpioDirection[i] = 1; // input
          globalState.config.gpioPulls[i] = 3; // bus keeper
          gpio_set_dir(gpio_pin, false);  // Set as input
          gpio_set_pulls(gpio_pin, true, true);  // Both pulls enabled = bus keeper
          break;
        }
      }
    }


  if (changed == 1) {
    configChanged = true; // Mark config as changed so it will be saved
    }

  }

// The readSettingsFromConfig() GPIO block (remembering/PersistentStuff.cpp),
// extracted verbatim - readSettingsFromConfig() now calls this instead.
void applyGpioSettingsFromConfig(void) {
  // Runs at boot and on every config change, AFTER initCH446Q() has set the
  // OG's CS pins 20-23 to OUTPUT on core1 - the central guard replaces the
  // whole-body #if wrapper this function carried through Phase 1a.
  if ( routableGpioAbsent( ) ) {
    return;
  }
  // The counter's truth is the PINS (a probe toggle / pad action / jl_gpio_set
  // moves a bit without touching bcdValue): sample it before the loop stamps
  // gpioState, so the re-drive at the bottom encodes what the user sees.
  int liveBcd = (globalState.config.bcdPins != 0) ? bcdReadValue() : 0;
  for (int i = 0; i < 10; i++) {  // Changed from 8 to 10 to include UART pins

    // Combine direction and pull settings into a single value
    // 0 = output low, 1 = output high, 2 = input, 3 = input pullup, 4 = input pulldown

    int gpio_pin = gpioDef[i][0];

    // Skip bus-role pins (gpioState 6), same contract as setGPIO().
    if (gpioState[i] == 6) {
      continue;
      }
    // Same skips as setGPIO(): machine.Pin owns dir/pulls until release, and a
    // live PWM (hardware or slow-timer) owns the mux/direction.
    if (globalState.config.gpioPythonOwned[i]) {
      continue;
      }
    if (i <= 7 && (gpioPWMEnabled[i] || gpioSlowPWMEnabled[i])) {
      continue;
      }

    // if (i == 8) {
    //   gpio_pin = 0; // UART TX
    //   } else if (i == 9) {
    //     gpio_pin = 1; // UART RX
    //     }

   
   // gpio_init(gpio_pin);

   // if (gpio_get_function(gpio_pin) == GPIO_FUNC_SIO) {
    if (globalState.config.gpioDirection[i] == 0) { // output
      // An output that is ALREADY an output keeps its live level (this runs
      // on every config.txt save, and stamping 0 here made the next refresh
      // drive every user-HIGH output LOW); a pin turning INTO an output
      // starts low, latch cleared explicitly.
      bool wasOut = gpio_is_dir_out(gpio_pin);
      gpioState[i] = (wasOut && gpio_get_out_level(gpio_pin)) ? 1 : 0;
      gpio_set_dir(gpio_pin, true);
      if (!wasOut) {
        gpio_put(gpio_pin, 0);
      }
      // Serial.print("gpio_pin: ");
      // Serial.print(gpio_pin);
      // Serial.print(" gpioState[i]: ");
      // Serial.print(gpioState[i]);
      // Serial.print(" actual: ");
      // Serial.println(gpio_get_dir(gpio_pin));
      //Serial.flush();
      } else if (globalState.config.gpioDirection[i] == 1) { // input
        gpio_set_dir(gpio_pin, false);
        gpioState[i] = 2;
        //         Serial.print("gpio_pin: ");
        // Serial.print(gpio_pin);
        // Serial.print(" gpioState[i]: ");
        // Serial.print(gpioState[i]);
        // Serial.print(" actual: ");
        // Serial.println(gpio_get_dir(gpio_pin));
        // Serial.flush();
        if (globalState.config.gpioPulls[i] == 2) { // no pull
          //  gpioState[i] = 2;
          gpio_set_pulls(gpio_pin, false, false);
          } else if (globalState.config.gpioPulls[i] == 1) { // pullup
            gpioState[i] = 3;
            gpio_set_pulls(gpio_pin, true, false);
            } else if (globalState.config.gpioPulls[i] == 0) { // pulldown
              gpioState[i] = 4;
              gpio_set_pulls(gpio_pin, false, true);
              } else if (globalState.config.gpioPulls[i] == 3) { // bus keeper
              gpioState[i] = 7;
              gpio_set_pulls(gpio_pin, true, true);
              } else {
              gpioState[i] = 5; // unknown
              gpio_set_pulls(gpio_pin, false, false);
              }
        } else {
        gpioState[i] = 5; // unknown
        // gpio_set_dir(gpio_pin, false);
        // gpio_set_pulls(gpio_pin, false, false);
        }
     // }
    }

    // Re-drive a configured counter (Phase 3). REQUIRED, not cosmetic: the
    // loop above just stamped gpioState[i] = 0 on every output, and every
    // config.txt save reaches here through readSettingsFromConfig() - without
    // this the next setGPIO() refresh drives every counter bit LOW while the
    // UI still shows the old count. fromLoad = no markDirty (this runs on
    // pure load/apply paths; dirtying here made the idle autosave rewrite the
    // slot file after every config change). Encode the LIVE value sampled
    // above, not the stored bcdValue - they diverge whenever a bit was moved
    // by something other than the counter.
    if (globalState.config.bcdPins != 0) {
        globalState.config.bcdValue = liveBcd;
        bcdApply(true);
    }
}

// Whose BCD range it is. One picked in Range (Start + Width) is the user's and
// is kept as picked. Any other - defined on first open, snapped to Routed, or
// loaded with a state - follows the wiring, and is worked out again from the
// routed pins every time the counter opens (Kevin, 2026-12-01: 7 GPIOs wired,
// the counter still on the 3 that were wired when it was first opened). RAM
// only, so after a reboot the range is automatic again. Cleared in
// applyStateGpioToHardware(), which is every loaded state: a slot load, and
// also the end of a preview, the exit from an app's temporary slot and a slot
// delete. A config.txt save does NOT clear it (that one goes through
// applyGpioSettingsFromConfig()).
static bool s_bcdRangeByHand = false;

// The applyStateToHardware() GPIO loop (routing/States.cpp), moved here
// verbatim so the central guard covers it - it was the 19th scattered
// OG_JUMPERLESS block, wrapping a fourth copy of the config->hardware apply
// loop that runs on every slot load. Its semantics deliberately differ from
// updateStateFromGPIOConfig() and are preserved EXACTLY:
//   - only skip: bus-role pins (gpioState 6) - no FUNC_SIO gate, no probe
//     power-claim skip, no Python-owned skip, no PWM skip
//   - pulls are applied per config even to OUTPUT pins
//   - outputs keep their loaded level: gpio_put(pin, gpioState[i]) restores
//     the slot's saved high/low instead of forcing "starts low"
// (Closest relative is setGPIO(), minus its PWM/Python skips.)
void applyStateGpioToHardware(void) {
    s_bcdRangeByHand = false; // the range that came with this state follows the wiring
    if ( routableGpioAbsent( ) ) {
        return;
    }
    for (int i = 0; i < 10; i++) {
        uint8_t gpio_pin = gpioDef[i][0];

        // Skip bus-role pins (gpioState 6: the display service's soft-I2C),
        // same guard as setGPIO(). A slot load otherwise re-asserts the config
        // direction/pulls on the live bus - a PULLDOWN across SDA's ACK window
        // - and re-stamps state 4, which sends readGPIO down the pull-twiddling
        // float path mid-transaction.
        if (gpioState[i] == 6) {
            continue;
        }
        // machine.Pin owns dir/pulls until release; a live PWM (hardware or
        // the slow timer, which drives an SIO OUTPUT) owns the mux/direction -
        // re-asserting the config's default INPUT here killed slow PWM on
        // every slot load and stomped Python pins. Same skips as setGPIO().
        if (globalState.config.gpioPythonOwned[i]) {
            continue;
        }
        if (i <= 7 && (gpioPWMEnabled[i] || gpioSlowPWMEnabled[i])) {
            continue;
        }

        // Apply direction to hardware
        if (globalState.config.gpioDirection[i] == 0) {
            gpio_set_dir(gpio_pin, true);  // output
        } else {
            gpio_set_dir(gpio_pin, false);  // input
        }

        // Apply pull resistors to hardware and update gpioState for animations
        switch (globalState.config.gpioPulls[i]) {
            case 0: // pulldown
                gpio_set_pulls(gpio_pin, false, true);
                if (globalState.config.gpioDirection[i] == 1) {
                    gpioState[i] = 4;  // input with pulldown
                }
                break;
            case 1: // pullup
                gpio_set_pulls(gpio_pin, true, false);
                if (globalState.config.gpioDirection[i] == 1) {
                    gpioState[i] = 3;  // input with pullup
                }
                break;
            case 2: // no pull
                gpio_set_pulls(gpio_pin, false, false);
                if (globalState.config.gpioDirection[i] == 1) {
                    gpioState[i] = 2;  // input with no pull
                }
                break;
            case 3: // bus keeper
                gpio_set_pulls(gpio_pin, true, true);
                if (globalState.config.gpioDirection[i] == 1) {
                    gpioState[i] = 7;  // bus keeper mode
                }
                break;
            default:
                gpio_set_pulls(gpio_pin, false, false);
                if (globalState.config.gpioDirection[i] == 1) {
                    gpioState[i] = 2;  // input with no pull
                }
                break;
        }

        // Set initial output state for output pins (only state 1 is HIGH;
        // mode markers 2..7 / 0xff must never be interpreted as a level)
        if (globalState.config.gpioDirection[i] == 0) {
            gpio_put(gpio_pin, gpioState[i] == 1);
        }
    }

    // A slot that saved PWM on a pin (gpioPwmEnabled persists) never re-armed
    // it on load: nothing called setupPWM, so the pin came back as a plain SIO
    // pin while the persisted flag made routableGpioAvailable() report a ghost
    // "PWM" owner that refused every UI assignment until the flag was cleared
    // by hand. Re-arm here (the docs promise PWM rides with the slot), then
    // put the dirty flag back - setupPWM marks dirty and this is a LOAD.
    {
        bool wasDirty = globalState.isDirty();
        // Two passes: a frequency only the slice can make (above a state
        // machine's clk / 4 top) is armed before its pair partner, whichever
        // of the two comes first by number - otherwise the partner would take
        // the slice and leave it the state machine's top instead.
        uint32_t clkHz = clock_get_hz(clk_sys);
        for (int pass = 0; pass < 2; pass++)
        for (int i = 0; i <= 7; i++) {
            if (!globalState.config.gpioPwmEnabled[i]) continue;
            if (gpioPWMEnabled[i] || gpioSlowPWMEnabled[i]) continue;   // already live
            if (gpioState[i] == 6 || globalState.config.gpioPythonOwned[i]) continue;
            if (probeGpioPowerClaimIdx() == i) continue;
            float f = globalState.config.gpioPwmFrequency[i];
            float d = globalState.config.gpioPwmDutyCycle[i];
            if (f < 0.01f || f > 62500000.0f || d < 0.0f || d > 1.0f) continue;
            bool sliceOnly = f > (float)clkHz / (float)PWM_FREQ_PIO_MIN_COUNT * 1.001f;
            if (sliceOnly != (pass == 0)) continue;
            // A saved pair can hold two frequencies now, so this can be the
            // first state-machine claim after boot. If there is none
            // (setupPWM has printed why), the pin is NOT running: drop the
            // flag instead of leaving the ghost "PWM" owner this loop exists
            // to prevent.
            if (setupPWM(i + 1, f, d) != 0) {
                globalState.config.gpioPwmEnabled[i] = false;
            }
        }
        if (!wasDirty) globalState.clearDirty();
    }

    // Re-drive a loaded slot's counter (Phase 3): the loop above restored
    // per-pin config; the counter overlays its encoded value on the range.
    // fromLoad = true: a slot LOAD must not come out dirty (applyPinConfig's
    // unconditional markDirty made the idle autosave rewrite the file on
    // every boot and left read-only templates nagging "unsaved edits").
    if (globalState.config.bcdPins != 0) {
        bcdApply(true);
    }
}

// The single mutation funnel (Phase 1b-ii). Applies globalState.config for
// one gpioDef index to hardware + gpioState[] and marks the state dirty for
// the slot autosave. Assigning a pin RE-MUXES it to SIO: a live PWM claim is
// displaced through its own stop path (stopPWM/stopSlowPWM force SIO and
// clear both flag sets), anything else (UART passthrough, stale I2C) is
// re-muxed directly - otherwise updateStateFromGPIOConfig's SIO gate would
// silently drop the change on exactly the pins a user is reassigning.
// Pins a service OWNS are refused outright (fail closed even if the caller
// skipped the routableGpioAvailable() check).
void applyPinConfig( int idx ) {
    if ( idx < 0 || idx > 9 ) {
        return;
    }
    if ( routableGpioAbsent( ) ) {
        return;
    }
    if ( gpioState[ idx ] == 6 ) {
        return; // bus role: OLED / soft-I2C holds this pin
    }
    if ( globalState.config.gpioPythonOwned[ idx ] ) {
        return; // MicroPython machine.Pin claim
    }
    if ( probeGpioPowerClaimIdx( ) == idx ) {
        return; // probe buffer-power claim holds it output-HIGH
    }
    if ( idx <= 7 ) { // PWM only exists on GPIO 1-8
        if ( gpioSlowPWMEnabled[ idx ] ) {
            stopSlowPWM( idx + 1 );
        }
        if ( gpioPWMEnabled[ idx ] ) {
            stopPWM( idx + 1 );
        }
    }
    if ( routableGpioFunction( idx ) != GPIO_FUNC_SIO ) {
        gpio_set_function( (uint)gpioDef[ idx ][ 0 ], GPIO_FUNC_SIO );
    }
    updateStateFromGPIOConfig( idx );
    globalState.markDirty( );
}

// May the USER assign this pin? (Phase 1b-ii availability gate.) Ordered most
// specific owner first so ownerOut names the real holder. Deliberately NO
// user-bridge check: a user bridge on the pin's node is the EXPECTED state
// for assignment (they wired GPIO 3 to a row precisely to configure it) -
// the four firmware skip-list scans (rpGpio/partsFreeGpios/claimRovingGpio/
// oscTryGpioRoute) answer the different question "which pin can the firmware
// silently borrow" and must not be copied here.
bool routableGpioAvailable( int idx, const char** ownerOut ) {
    const char* owner = nullptr;

    if ( idx < 0 || idx > 9 ) {
        owner = "index"; // out of range - not a routable pin at all
    } else if ( routableGpioAbsent( ) ) {
        owner = "board"; // OG: the bank is CH446Q CS/RESET, WS2812, ADC lines
    } else if ( globalState.config.gpioPythonOwned[ idx ] ) {
        owner = "python"; // machine.Pin claim (jl_gpio_claim_pin)
    } else if ( probeGpioPowerClaimIdx( ) == idx ) {
        owner = "probe power"; // buffer-power claim holds it output-HIGH
    } else if ( infraOwnsNode( gpioDef[ idx ][ 1 ] ) ) {
        // The infra registry holds the UART nodes (RP_UART_TX/RX) only via the
        // serial_1 lock bridges (rpSerial1), so on idx 8/9 name the real
        // owner; everything else in the registry is a routing/feed claim.
        owner = ( idx >= 8 ) ? "serial lock" : "routing";
    } else if ( gpioState[ idx ] == 6 ) {
        owner = "OLED"; // bus-role mark: display soft-I2C / oled::connect
    } else if ( globalState.config.gpioPwmEnabled[ idx ] ||
                gpioPWMEnabled[ idx ] || gpioSlowPWMEnabled[ idx ] ) {
        // The config flag can be a slot-load ghost (dropGhostPwmClaim); the
        // RAM flags are live truth. Check all three so neither a ghost claim
        // nor a live-but-unsaved PWM slips through.
        owner = "PWM";
    } else if ( idx >= 8 && AsyncPassthrough::uartTrafficSinceBoot( ) ) {
        owner = "UART"; // real bytes moved through the passthrough this boot
    }

    if ( owner != nullptr ) {
        if ( ownerOut != nullptr ) {
            *ownerOut = owner;
        }
        return false;
    }
    return true;
}

// ============================================================================
// Binary counter (Phase 3, CodeDocs/GPIO_plan.md). Range + value live in
// globalState.config (persisted per-slot); the pure encode/wrap/format
// helpers below are file-static and touch NO globals so bcdSelfCheck() can
// assert them without pin writes.
//
// The encoding is plain binary and the readout is HEXADECIMAL - the
// decimal/BCD-nibble mode is gone (Kevin: "with the BCD thing, we shouldn't
// even make decimal an option, just 0-F"). The name stays because the
// feature, the config keys and the pad actions are all called BCD.
// ============================================================================

// The pins the counter should have when it opens, from what is stored and
// what is routed now. 0 = nothing stored and nothing routed: the caller
// picks a free run.
static int bcdRangeOnOpen( int stored, int routed, bool byHand ) {
    if ( stored != 0 && byHand ) {
        return stored;
    }
    return routed != 0 ? routed : stored;
}

// Pins in a mask (mask semantics: bit i = gpioDef index i, 10 pins total).
static int bcdPinCount( int mask ) {
    return __builtin_popcount( (unsigned)( mask & 0x3FF ) );
}

// Counter bit k (LSB-first) -> gpioDef index: the k-th SET bit of `mask`.
// Returns -1 when k is negative or the mask has fewer than k+1 pins.
static int bcdBitIndexIn( int mask, int k ) {
    if ( k < 0 ) {
        return -1;
    }
    mask &= 0x3FF;
    for ( int idx = 0; idx <= 9; idx++ ) {
        if ( mask & ( 1 << idx ) ) {
            if ( k == 0 ) {
                return idx;
            }
            k--;
        }
    }
    return -1;
}

// Largest value a mask's pins can show: 2^popcount - 1. (The decimal/
// BCD-nibble mode is gone - the counter is plain binary and the readout is
// hex.) An empty mask floors at 1 bit so the format/wrap math keeps its
// shape; the public entry points gate on bcdPins != 0 before it matters.
static int bcdMaxValueForMask( int mask ) {
    int count = bcdPinCount( mask );
    if ( count < 1 ) {
        count = 1;
    }
    return ( 1 << count ) - 1;
}

// Hex digits the readout needs: one per 4 bits of pin count, rounded up.
// count 1-4 -> 1 ("0".."F"), 5-8 -> 2 ("00".."FF"), 9-10 -> 3
// ("000".."3FF"). Clamped 1..3 - the mask holds at most 10 pins.
static int bcdHexDigitsFor( int count ) {
    int digits = ( count + 3 ) / 4;
    if ( digits < 1 ) {
        digits = 1;
    }
    if ( digits > 3 ) {
        digits = 3;
    }
    return digits;
}

// The readout, count-parameterised so bcdSelfCheck() can assert it without
// touching globalState.
static void bcdFormatValueForCount( int value, int count, char* buf,
                                    size_t bufLen ) {
    if ( buf == nullptr || bufLen == 0 ) {
        return;
    }
    if ( value < 0 ) {
        value = 0;
    }
    snprintf( buf, bufLen, "%0*X", bcdHexDigitsFor( count ), (unsigned)value );
}

void bcdFormatValue( int value, char* buf, size_t bufLen ) {
    bcdFormatValueForCount( value, bcdPinCount( globalState.config.bcdPins ),
                            buf, bufLen );
}

// Wrap (not clamp) into [0, maxValue] - both directions, so max+1 -> 0 and
// 0-1 -> max.
static int bcdWrapValue( int value, int maxValue ) {
    int span = maxValue + 1;
    if ( span <= 0 ) {
        return 0;
    }
    int wrapped = value % span;
    if ( wrapped < 0 ) {
        wrapped += span;
    }
    return wrapped;
}

// Level (0/1) of counter bit `bit` (LSB-first) for `value` - plain binary.
static int bcdEncodeBit( int value, int bit ) {
    if ( bit < 0 ) {
        return 0;
    }
    return ( value >> bit ) & 1;
}

// Inverse of bcdEncodeBit over a whole level array - the self-check's
// round-trip decoder. Count-parameterised: which pins carry the bits does
// not change the arithmetic.
static int bcdDecodeLevels( const int* levels, int count ) {
    if ( count < 1 ) {
        count = 1;
    }
    if ( count > 10 ) {
        count = 10;
    }
    int value = 0;
    for ( int bit = 0; bit < count; bit++ ) {
        value |= ( levels[ bit ] & 1 ) << bit;
    }
    return value;
}

// May the COUNTER claim this pin? routableGpioAvailable() with one carve-out:
// a pin refused only for leftover PWM is claimable, because the apply path
// funnels through applyPinConfig() which displaces the PWM. Every other
// owner (python / probe power / routing / serial lock / OLED / UART) wins.
static bool bcdPinClaimable( int idx ) {
    const char* owner = nullptr;
    if ( routableGpioAvailable( idx, &owner ) ) {
        return true;
    }
    return owner != nullptr && strcmp( owner, "PWM" ) == 0;
}

int bcdBitIndex( int bit ) {
    return bcdBitIndexIn( globalState.config.bcdPins, bit );
}

// Is this pin a live bit of the configured counter, driving as an output?
// readGPIO's sweep uses this to leave a driven bit alone (see the gpioNet
// == -1 stamp): an unrouted counter pin is still a counter pin.
bool bcdOwnsPin( int idx ) {
    if ( globalState.config.bcdPins == 0 || idx < 0 || idx > 9 ) {
        return false;
    }
    if ( globalState.config.gpioDirection[ idx ] != 0 ) {
        return false; // only an OUTPUT bit is ours to protect
    }
    return ( globalState.config.bcdPins & ( 1 << idx ) ) != 0;
}

// Take/release the readingGPIO lock around counter pin mutations. A logo-pad
// tap counts while inClickMenu == 0, so core 2's readGPIO sweep is LIVE and
// can be mid-gpioReadWithFloating on the very pin being claimed - that
// function twiddles the pad's input-enable and pulls under this same lock,
// and unserialized overlap is exactly the "driven HIGH reads low" failure its
// comment documents. Same 100ms takeover as every other holder: a legit hold
// is ~200us, so a longer wait means the holder was parked mid-lock and
// spinning forever would wedge this core.
static void bcdLockGpioReads( void ) {
    unsigned long waitStart = micros( );
    while ( __atomic_test_and_set( (volatile char*)&readingGPIO, __ATOMIC_ACQUIRE ) ) {
        if ( micros( ) - waitStart > 100000 ) {
            break; // take it over
        }
        delayMicroseconds( 1 );
    }
}

static void bcdUnlockGpioReads( void ) {
    __atomic_clear( (volatile char*)&readingGPIO, __ATOMIC_RELEASE );
}

void bcdApply( bool fromLoad ) {
    int mask = globalState.config.bcdPins;
    if ( mask == 0 || routableGpioAbsent( ) ) {
        return;
    }
    int count = bcdPinCount( mask );
    // Encode from a locally wrapped copy: a hand-edited or stale slot file
    // can load bcdValue out of range (deserialize deliberately doesn't
    // validate), and wrapping here keeps the pins in range without writing
    // the correction back on a pure load path.
    int value = bcdWrapValue( globalState.config.bcdValue,
                              bcdMaxValueForMask( mask ) );
    bcdLockGpioReads( );
    for ( int bit = 0; bit < count; bit++ ) {
        int idx = bcdBitIndexIn( mask, bit );
        if ( idx < 0 ) {
            break; // fewer set bits than the count - cannot happen
        }
        if ( fromLoad ) {
            // LOAD PATH: no markDirty, anywhere. applyPinConfig() marks
            // dirty unconditionally, and its PWM displacement runs stopPWM()
            // which marks dirty too - either one leaves a freshly-loaded
            // slot looking edited, so the idle autosave rewrites the file on
            // every boot and a read-only template nags "unsaved edits"
            // forever. Here the mux/dir/level go on inline, config fields are
            // written only when they actually differ, and a pin PWM still
            // owns is left alone (strict availability, not bcdPinClaimable):
            // that bit stays undriven until the next user-initiated count,
            // which takes the funnel below and displaces the PWM then.
            if ( !routableGpioAvailable( idx ) ) {
                continue;
            }
            if ( globalState.config.gpioDirection[ idx ] != 0 ) {
                globalState.config.gpioDirection[ idx ] = 0;
            }
            if ( routableGpioFunction( idx ) != GPIO_FUNC_SIO ) {
                gpio_set_function( (uint)gpioDef[ idx ][ 0 ], GPIO_FUNC_SIO );
            }
            gpio_set_dir( (uint)gpioDef[ idx ][ 0 ], true );
        } else {
            if ( !bcdPinClaimable( idx ) ) {
                continue; // something owns this bit's pin - the bit stays skipped
            }
            // Claimable: force the pin to an SIO output through the funnel
            // (displaces leftover PWM, re-muxes to SIO, marks dirty).
            globalState.config.gpioDirection[ idx ] = 0;
            applyPinConfig( idx );
        }
        // Drive the bit's level and mirror gpioState so LEDs/readouts agree
        // (0 = output low, 1 = output high).
        int level = bcdEncodeBit( value, bit );
        gpio_put( gpioDef[ idx ][ 0 ], level );
        gpioState[ idx ] = (uint8_t)level;
    }
    bcdUnlockGpioReads( );
}

int bcdReadValue( void ) {
    int mask = globalState.config.bcdPins;
    if ( mask == 0 || routableGpioAbsent( ) ) {
        return 0;
    }
    int count = bcdPinCount( mask );
    int value = 0;
    // Input bits are sampled off the pad: hold the same lock core 1's floating
    // sweep takes, or a read can land mid-twiddle (input-enable off) and count
    // a driven-HIGH bit as 0.
    bcdLockGpioReads( );
    for ( int bit = 0; bit < count; bit++ ) {
        int idx = bcdBitIndexIn( mask, bit );
        if ( idx < 0 ) {
            break; // fewer set bits than the count - cannot happen
        }
        // Strict availability, same rule as bcdApply's load path: a PWM-owned
        // bit (hardware OR the slow timer, which toggles an SIO output and so
        // passed the mux test below) is not our level - it flapped the count.
        if ( !routableGpioAvailable( idx ) ) {
            continue;
        }
        if ( routableGpioFunction( idx ) != GPIO_FUNC_SIO ) {
            continue; // UART / a stale mux holds the pad - not our level
        }
        uint pin = (uint)gpioDef[ idx ][ 0 ];
        // An OUTPUT's truth is the level SIO DRIVES, which is what readGPIO()
        // and toggleGPIO() both read (gpio_get_out_level); gpio_get() on a
        // driven output reports the pad, so a shorted row would read back as
        // a different count. An input is whatever is on the pad.
        int level = ( globalState.config.gpioDirection[ idx ] == 0 )
                        ? ( gpio_get_out_level( pin ) ? 1 : 0 )
                        : ( gpio_get( pin ) ? 1 : 0 );
        value |= level << bit;
    }
    bcdUnlockGpioReads( );
    return value;
}

int bcdMaxValue( void ) {
    return bcdMaxValueForMask( globalState.config.bcdPins );
}

int bcdIncrement( int delta ) {
    if ( globalState.config.bcdPins == 0 ) {
        return -1; // no range configured - nothing moved, nothing dirtied
    }
    // Count from what is ACTUALLY on the pins: a probe toggle, a pad action
    // or a MicroPython write between two taps must not be undone by
    // arithmetic on a stale stored value.
    int value = bcdWrapValue( bcdReadValue( ) + delta, bcdMaxValue( ) );
    globalState.setBcdValue( value ); // markDirty via the setter
    bcdApply( );
    return value;
}

bool bcdSelfCheck( Stream* out ) {
    if ( out == nullptr ) {
        out = &Serial;
    }
    bool allPass = true;
    auto report = [ & ]( const char* label, bool pass ) {
        out->print( pass ? "  pass  " : "  FAIL  " );
        out->println( label );
        if ( !pass ) {
            allPass = false;
        }
    };
    // Encode every value a mask can show, decode the levels back, expect
    // the same value (bit arithmetic is count-based - which pins carry the
    // bits doesn't enter it).
    auto roundTrip = [ & ]( int mask, const char* label ) {
        int count = bcdPinCount( mask );
        int maxV = bcdMaxValueForMask( mask );
        bool pass = true;
        for ( int v = 0; v <= maxV; v++ ) {
            int levels[ 10 ] = { 0 };
            for ( int bit = 0; bit < count; bit++ ) {
                levels[ bit ] = bcdEncodeBit( v, bit );
            }
            if ( bcdDecodeLevels( levels, count ) != v ) {
                pass = false;
                break;
            }
        }
        report( label, pass );
    };
    // Hex readout: format `value` at a mask's pin count, compare `expect`.
    auto hexIs = [ & ]( int value, int mask, const char* expect,
                        const char* label ) {
        char buf[ 8 ] = { 0 };
        bcdFormatValueForCount( value, bcdPinCount( mask ), buf,
                                sizeof( buf ) );
        report( label, strcmp( buf, expect ) == 0 );
    };

    out->println( "\r\nbcdSelfCheck: encode/wrap/hex/mask logic (no pin writes)" );

    // Contiguous masks reproduce every pre-mask expectation.
    roundTrip( 0x001, "1-pin round-trip (0-1)" );
    roundTrip( 0x00F, "4-pin round-trip (0-15)" );
    roundTrip( 0x3FF, "10-pin round-trip (0-1023)" );

    report( "1-pin mask max = 1", bcdMaxValueForMask( 0x001 ) == 1 );
    report( "4-pin mask max = 15", bcdMaxValueForMask( 0x00F ) == 15 );
    report( "8-pin mask max = 255", bcdMaxValueForMask( 0x0FF ) == 255 );
    report( "10-pin mask max = 1023", bcdMaxValueForMask( 0x3FF ) == 1023 );

    {
        static const int expected5[ 4 ] = { 1, 0, 1, 0 }; // 5 = 0b0101, LSB-first
        bool pass = true;
        for ( int bit = 0; bit < 4; bit++ ) {
            if ( bcdEncodeBit( 5, bit ) != expected5[ bit ] ) {
                pass = false;
            }
        }
        report( "5 @ width 4 = 1010 (LSB-first)", pass );
    }

    report( "4-pin wrap 15+1 -> 0",
            bcdWrapValue( 15 + 1, bcdMaxValueForMask( 0x00F ) ) == 0 );
    report( "4-pin wrap 0-1 -> 15",
            bcdWrapValue( 0 - 1, bcdMaxValueForMask( 0x00F ) ) == 15 );
    report( "10-pin wrap 1023+1 -> 0",
            bcdWrapValue( 1023 + 1, bcdMaxValueForMask( 0x3FF ) ) == 0 );
    report( "10-pin wrap 0-1 -> 1023",
            bcdWrapValue( 0 - 1, bcdMaxValueForMask( 0x3FF ) ) == 1023 );

    // One uppercase hex digit per 4 bits of pin count, zero-padded.
    report( "4 pins -> 1 hex digit", bcdHexDigitsFor( 4 ) == 1 );
    report( "8 pins -> 2 hex digits", bcdHexDigitsFor( 8 ) == 2 );
    report( "10 pins -> 3 hex digits", bcdHexDigitsFor( 10 ) == 3 );
    hexIs( 0, 0x00F, "0", "hex 0 @ 4 pins = \"0\"" );
    hexIs( 10, 0x00F, "A", "hex 10 @ 4 pins = \"A\"" );
    hexIs( 15, 0x00F, "F", "hex 15 @ 4 pins = \"F\"" );
    hexIs( 5, 0x0FF, "05", "hex 5 @ 8 pins = \"05\"" );
    hexIs( 255, 0x0FF, "FF", "hex 255 @ 8 pins = \"FF\"" );
    hexIs( 1023, 0x3FF, "3FF", "hex 1023 @ 10 pins = \"3FF\"" );

    // Sparse masks - the mask model's own cases. 0b0000001101 = gpioDef
    // indices 0, 2, 3: a 3-bit counter whose bit k is the k-th SET bit, so
    // 5 (= 0b101 LSB-first) lands bit0 -> idx 0 HIGH, bit1 -> idx 2 LOW,
    // bit2 -> idx 3 HIGH.
    report( "mask 0b1101 counts 3 pins", bcdPinCount( 0x00D ) == 3 );
    report( "mask 0b1101 max = 7", bcdMaxValueForMask( 0x00D ) == 7 );
    report( "mask 0b1101 bit walk k=0/1/2/3 -> 0/2/3/-1",
            bcdBitIndexIn( 0x00D, 0 ) == 0 && bcdBitIndexIn( 0x00D, 1 ) == 2 &&
            bcdBitIndexIn( 0x00D, 2 ) == 3 && bcdBitIndexIn( 0x00D, 3 ) == -1 );
    report( "5 on mask 0b1101: idx0=1 idx2=0 idx3=1",
            bcdEncodeBit( 5, 0 ) == 1 && bcdEncodeBit( 5, 1 ) == 0 &&
            bcdEncodeBit( 5, 2 ) == 1 );
    roundTrip( 0x00D, "sparse 0b1101 round-trip (0-7)" );

    // Legacy slot-file conversion (deserializeConfig's compat branch):
    // start 2 width 4 covered gpioDef indices 2..5 - exactly mask 0b0111100.
    report( "legacy start 2 width 4 -> mask 0b0111100",
            (int)( ( ( ( 1u << 4 ) - 1 ) << 2 ) & 0x3FFu ) == 0x03C );

    // The range on open: an automatic range follows the routed pins, a
    // hand-picked one is kept, and with nothing routed what is stored stays.
    report( "open: auto range 0b111, 7 routed -> the 7 routed",
            bcdRangeOnOpen( 0x007, 0x07F, false ) == 0x07F );
    report( "open: hand-picked 0b111, 7 routed -> stays 0b111",
            bcdRangeOnOpen( 0x007, 0x07F, true ) == 0x007 );
    report( "open: auto range, a pin unrouted -> shrinks to the routed",
            bcdRangeOnOpen( 0x07F, 0x00D, false ) == 0x00D );
    report( "open: nothing stored, 3 routed -> the 3 routed",
            bcdRangeOnOpen( 0, 0x007, false ) == 0x007 );
    report( "open: auto range, nothing routed -> keeps what it has",
            bcdRangeOnOpen( 0x00F, 0, false ) == 0x00F );
    report( "open: nothing stored, nothing routed -> 0 (pick a free run)",
            bcdRangeOnOpen( 0, 0, false ) == 0 && bcdRangeOnOpen( 0, 0, true ) == 0 );

    out->println( allPass ? "bcdSelfCheck: ALL PASS" : "bcdSelfCheck: FAILURES" );
    return allPass;
}

// ============================================================================
// BCD modals (VoltageAdjuster::adjust idiom - Peripherals.cpp)
// ============================================================================

// One frame of the counter/range modals: OLED + serial through the shared
// reading display (repeat calls dedupe).
//
// NOTHING here paints the LED matrix. Kevin: "We shouldn't print the gpio
// options on the breadboard so we can see the circuit." The whole GPIO/BCD
// UI renders on the OLED and the terminal only, so the matrix keeps showing
// the nets/highlights the user is configuring against.
static void bcdDrawFrame( const char* label, const char* valueText ) {
    ReadingDisplay::show( label, -1, valueText );
}

// One frame of the COUNTER modal. Along the TOP: the live states of every
// pin the counter involves - pin labels over levels (mono font keeps the
// columns aligned), '-' for a bit whose pin something else owns (that bit
// isn't driven). Below: the hex count, big. (Kevin 2026-08-31: "show along
// the top the states of all the gpio involved on the oled".) Serial mirrors
// the same line; nothing here touches the LED matrix - the breadboard keeps
// showing the circuit.
static void bcdDrawAdjustFrame( int value ) {
    char valueText[ 16 ];
    bcdFormatValue( value, valueText, sizeof( valueText ) );

    int mask = globalState.config.bcdPins;
    int count = bcdPinCount( mask );
    char labels[ 32 ] = { 0 };
    char levels[ 32 ] = { 0 };
    int n = 0;
    for ( int bit = 0; bit < count && n < 30; bit++ ) {
        int idx = bcdBitIndexIn( mask, bit );
        if ( idx < 0 ) {
            break;
        }
        if ( n > 0 ) {
            labels[ n ] = ' ';
            levels[ n ] = ' ';
            n++;
        }
        labels[ n ] = ( idx == 8 ) ? 'T' : ( ( idx == 9 ) ? 'R' : (char)( '1' + idx ) );
        levels[ n ] = !bcdPinClaimable( idx )
                          ? '-'
                          : ( ( ( value >> bit ) & 1 ) ? '1' : '0' );
        n++;
    }

    if ( oled.oledConnected ) {
        const int16_t f = 12; // Andale Mono 5pt
        OledTextRow rows[ 3 ] = { };
        rows[ 0 ].segs[ 0 ] = { labels, f, OLED_ALIGN_INHERIT };
        rows[ 0 ].segCount = 1;
        rows[ 0 ].align = OLED_ALIGN_CENTER;
        rows[ 0 ].fixedH = 7;
        rows[ 1 ].segs[ 0 ] = { levels, f, OLED_ALIGN_INHERIT };
        rows[ 1 ].segCount = 1;
        rows[ 1 ].align = OLED_ALIGN_CENTER;
        rows[ 1 ].fixedH = 7;
        rows[ 2 ].segs[ 0 ] = { "BCD", f, OLED_ALIGN_INHERIT };
        rows[ 2 ].segs[ 1 ] = { valueText, 19, OLED_ALIGN_RIGHT }; // 8pt value
        rows[ 2 ].segCount = 2;
        rows[ 2 ].align = OLED_ALIGN_LEFT;
        oled.clearPrintShowRich( rows, 3, 1, true, true, true );
        ReadingDisplay::resetLastShown( ); // painted around ReadingDisplay - its dedupe key is stale
    }
    Serial.printf( "\rBCD %-4s  %s   ", valueText, levels );
}

// User-facing pin name for a gpioDef index: "GPIO 1".."GPIO 8", "Tx", "Rx".
static void bcdPinLabel( int idx, char* buf, size_t bufLen ) {
    if ( idx == 8 ) {
        snprintf( buf, bufLen, "Tx" );
    } else if ( idx == 9 ) {
        snprintf( buf, bufLen, "Rx" );
    } else {
        snprintf( buf, bufLen, "GPIO %d", idx + 1 );
    }
}

// One-char pin label for the compact mask readout: '1'..'8', 'T', 'R'.
static char bcdPinChar( int idx ) {
    if ( idx == 8 ) {
        return 'T';
    }
    if ( idx == 9 ) {
        return 'R';
    }
    return (char)( '1' + idx );
}

// Compact text for a pin mask: contiguous runs collapse ("1-4"), sparse
// masks list ("1,3,T"), mixed does both ("1-3,5,T-R"). "off" for mask 0.
static void bcdFormatMask( int mask, char* buf, size_t bufLen ) {
    if ( buf == nullptr || bufLen == 0 ) {
        return;
    }
    mask &= 0x3FF;
    if ( mask == 0 ) {
        snprintf( buf, bufLen, "off" );
        return;
    }
    size_t n = 0;
    bool first = true;
    for ( int idx = 0; idx <= 9; ) {
        if ( !( mask & ( 1 << idx ) ) ) {
            idx++;
            continue;
        }
        int runEnd = idx;
        while ( runEnd < 9 && ( mask & ( 1 << ( runEnd + 1 ) ) ) ) {
            runEnd++;
        }
        char piece[ 6 ];
        if ( runEnd > idx ) {
            snprintf( piece, sizeof( piece ), "%s%c-%c", first ? "" : ",",
                      bcdPinChar( idx ), bcdPinChar( runEnd ) );
        } else {
            snprintf( piece, sizeof( piece ), "%s%c", first ? "" : ",",
                      bcdPinChar( idx ) );
        }
        size_t pieceLen = strlen( piece );
        if ( n + pieceLen + 1 > bufLen ) {
            break; // out of room - what fits already names the pins
        }
        memcpy( buf + n, piece, pieceLen );
        n += pieceLen;
        first = false;
        idx = runEnd + 1;
    }
    buf[ n ] = '\0';
}

// Define a counter range on the spot rather than sending the user through
// the range picker. Kevin: "we shouldn't need to select the number, just
// click BCD and then scrolling the wheel updates them live" and "make the
// BCD counter default to all the gpio pins that are currently routed."
//
// DEFAULT: the mask of every ROUTED (gpioNet > 0) claimable pin - routed
// pins need not be contiguous, and the mask model counts them without
// phantom bits, so a wired-up display never shows garbage columns. When
// anything is routed, preferredStart is ignored ("all the routed pins" is
// the ask). Nothing routed? Fall back to the old shape: a contiguous
// claimable run from preferredStart (the carousel/pin app pass the pin the
// user is on) or the lowest claimable pin, capped at 4 bits - one hex
// digit, matching "just 0-F". Returns true when a range is configured
// (already-configured counts as success), false when no pin is claimable
// at all.
static bool bcdEnsureRange( int preferredStart ) {
    int stored = globalState.config.bcdPins;

    // Every routed claimable pin (gpioDef index i reads gpioNet[i] - the
    // routable bank occupies gpioNet slots 0-9 in gpioDef order).
    int routed = 0;
    for ( int idx = 0; idx <= 9; idx++ ) {
        if ( gpioNet[ idx ] > 0 && bcdPinClaimable( idx ) ) {
            routed |= ( 1 << idx );
        }
    }
    int mask = bcdRangeOnOpen( stored, routed, s_bcdRangeByHand );
    if ( mask != 0 ) {
        if ( mask != stored ) {
            s_bcdRangeByHand = false;
            globalState.setBcdPins( mask ); // wraps the stored value in range
            if ( stored != 0 ) {
                // The range moved under a counter that was already on some
                // of these pins: keep what the pins hold (the same "start
                // from the pins" rule bcdAdjust applies), so widening the
                // range never changes a level.
                globalState.setBcdValue( bcdReadValue( ) );
            }
            bcdApply( false ); // drive the fresh range NOW - a claimed-but-undriven mask persisted as inputs and every later load flipped them to outputs silently
        }
        return true;
    }

    // Nothing routed: contiguous claimable run from where the user is.
    int start = -1;
    if ( preferredStart >= 0 && preferredStart <= 9 &&
         bcdPinClaimable( preferredStart ) ) {
        start = preferredStart;
    } else {
        for ( int idx = 0; idx <= 9; idx++ ) {
            if ( bcdPinClaimable( idx ) ) {
                start = idx;
                break;
            }
        }
    }
    if ( start < 0 ) {
        return false; // nothing free - the caller toasts
    }
    int width = 0;
    for ( int idx = start; idx <= 9 && width < 4; idx++ ) {
        if ( !bcdPinClaimable( idx ) ) {
            break;
        }
        width++;
    }
    if ( width < 1 ) {
        width = 1; // start itself was claimable
    }
    s_bcdRangeByHand = false;
    globalState.setBcdPins(
        (int)( ( ( ( 1u << width ) - 1 ) << start ) & 0x3FFu ) );
    return true;
}

int bcdAdjust( int preferredStart ) {
    if ( routableGpioAbsent( ) ) {
        return -1;
    }
    // No range? Define one instead of asking: every routed claimable pin,
    // or a contiguous run from where the user is when nothing is routed.
    // The explicit start/width pick lives in bcdRangeSetup(), reachable
    // only from the BCD app's "Range" item - nothing forces a user
    // through it.
    if ( !bcdEnsureRange( preferredStart ) ) {
        Serial.println( "\r\nBCD refused reason=\"no free pins\"" );
        oled.clearPrintShow( "BCD\nno free pins", 2, 1200 );
        return -3; // refused to open - NOT the escape gesture (see launcher)
    }

    // CRITICAL: reset button state so the press that launched this UI can't
    // instantly confirm (VoltageAdjuster::adjust idiom).
    Menus::getInstance( ).inClickMenu = 1;
    g_gpioUiShowsCircuit = true;
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;

    // START FROM THE PINS, not the stored field: a probe toggle, a pad
    // action or a MicroPython write since the last count is the truth, and
    // driving the stored value here would stomp exactly that. Sync the
    // config to it only when it actually differs, so opening the modal on an
    // untouched counter doesn't dirty the slot.
    int value = bcdReadValue( );
    if ( value != globalState.config.bcdValue ) {
        globalState.setBcdValue( value );
    }

    int lastDivider = rotaryDivider;
    rotaryDivider = 3;

    // Slow preset + divider 3 is the bench-proven "one step per careful
    // detent, ~5 on a fast spin" pairing (Probing.cpp node selection).
    EncoderAccelerator accelerator = EncoderAccelerator::Slow( );
    long lastEncoderPosition = encoderPosition;
    float encoderAccumulator = 0.0f;

    ReadingDisplay::resetLastShown( ); // this modal paints the panel directly
    bcdDrawAdjustFrame( value );
    unsigned long lastLivePoll = millis( );

    // getButtonState() is a LEVEL, not an edge, and a human probe press
    // outlasts the first loop pass - so the press that ENTERED this modal
    // (carousel BCD item confirmed by probe-connect) would instantly exit it
    // again. Arm both codes only once the button reads clear.
    bool probeConfirmArmed = false;
    bool probeCancelArmed = false;

    while ( true ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        // Discard the pad reading but keep the call: it services the probe
        // state machine the raw getButtonState() comparisons below need.
        probing.justReadProbe( true );

        int probeState = probeButton.getButtonState( );
        if ( !probeConfirmArmed && probeState != 2 ) {
            probeConfirmArmed = true;
        }
        if ( !probeCancelArmed && probeState != 1 ) {
            probeCancelArmed = true;
        }

        // The counter reads the LIVE pins, so a change that lands on them
        // while this modal is open (MicroPython, another surface) moves the
        // number and the top-row states. Pad taps do NOT land here -
        // ProbePads isn't serviced inside modals, so bcd_up/bcd_down wait
        // for the modal to close. ~10 Hz is plenty.
        if ( millis( ) - lastLivePoll > 100 ) {
            lastLivePoll = millis( );
            int live = bcdReadValue( );
            if ( live != value ) {
                value = live;
                if ( globalState.config.bcdValue != live ) {
                    globalState.setBcdValue( live );
                }
                bcdDrawAdjustFrame( value );
            }
        }

        // Exit (hold / raw probe 1 - raw pre-swap codes, copied verbatim
        // from VoltageAdjuster::adjust). The counter is LIVE: what is on the
        // pins IS the value, so leaving keeps it. Reverting to the entry
        // value would contradict "the wheel updates them live", so there is
        // no restore on any exit path.
        if ( encoderButtonState == HELD ||
             ( probeCancelArmed && probeState == 1 ) ) {
            rotaryDivider = lastDivider;
            encoderButtonState = IDLE;
            requestLedShow( -1 );
            Menus::getInstance( ).inClickMenu = 0;
            g_gpioUiShowsCircuit = false;
            return -1;
        }

        // Confirm (click-release / raw probe 2): keep the value (already
        // live on the pins and marked dirty by bcdIncrement).
        if ( ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeConfirmArmed && probeState == 2 ) ) {
            encoderButtonState = IDLE;
            rotaryDivider = lastDivider;
            Menus::getInstance( ).inClickMenu = 0;
            g_gpioUiShowsCircuit = false;
            requestLedShow( -1 );
            return value;
        }

        // Serial byte exits too - and, like every other exit, keeps what the
        // wheel put on the pins. It returns -2, NOT -1: the sub-editor
        // contract is that a typed byte tears down the WHOLE UI so the bytes
        // after it reach the single-char command parser. Returning -1 here
        // made each keystroke peel one level and get eaten.
        if ( Serial.available( ) > 0 ) {
            Serial.read( );
            rotaryDivider = lastDivider;
            Menus::getInstance( ).inClickMenu = 0;
            g_gpioUiShowsCircuit = false;
            requestLedShow( -1 );
            return -2;
        }

        // Encoder: negated like the probe node-selection idiom so clockwise
        // counts up (VoltageAdjuster's value -= delta, same convention).
        long currentEncoderPosition = encoderPosition;
        long encoderDelta = -( currentEncoderPosition - lastEncoderPosition );
        if ( encoderDelta != 0 ) {
            lastEncoderPosition = currentEncoderPosition;
            encoderAccumulator += accelerator.getAcceleratedDelta( encoderDelta );
            int steps = (int)encoderAccumulator;
            if ( steps != 0 ) {
                encoderAccumulator -= steps; // keep the fractional part
                value = bcdIncrement( steps ); // live on the pins, wraps, marks dirty
                bcdDrawAdjustFrame( value );
            }
        }
    }

    // Should never reach here (VoltageAdjuster tail)
    rotaryDivider = lastDivider;
    Menus::getInstance( ).inClickMenu = 0;
    g_gpioUiShowsCircuit = false;
    return -1;
}

int bcdRangeSetup( void ) {
    if ( routableGpioAbsent( ) ) {
        return -1;
    }

    // Step-1 candidates: every pin the counter may claim (PWM counts - the
    // apply path displaces it).
    int candidates[ 10 ];
    int candidateCount = 0;
    for ( int idx = 0; idx < 10; idx++ ) {
        if ( bcdPinClaimable( idx ) ) {
            candidates[ candidateCount++ ] = idx;
        }
    }
    if ( candidateCount == 0 ) {
        Serial.println( "\r\nBCD refused reason=\"no free pins\"" );
        oled.clearPrintShow( "BCD\nno free pins", 2, 1200 );
        return -3; // refused to open - NOT the escape gesture (see launcher)
    }

    // First stop of the start picker: "Routed" - one click snaps the counter
    // to every wired pin (the same set the no-range default claims). Kevin's
    // bench flow: the wires ARE the range; start+width stays for the rest.
    // The stop exists even with NOTHING routed (it shows "none" and refuses
    // the click): a stop that vanished with the wiring silently changed
    // what a learned blind click-click did - stop 0 became "Start GPIO 1"
    // and committed a width mask instead.
    int routedMask = 0;
    for ( int idx = 0; idx <= 9; idx++ ) {
        if ( gpioNet[ idx ] > 0 && bcdPinClaimable( idx ) ) {
            routedMask |= ( 1 << idx );
        }
    }
    int hasRouted = 1; // cursor 0 = the Routed stop, always

    Menus::getInstance( ).inClickMenu = 1;
    g_gpioUiShowsCircuit = true;
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;

    int lastDivider = rotaryDivider;
    rotaryDivider = 3;

    long lastEncoderPosition = encoderPosition;

    int step = 0; // 0 = pick start pin, 1 = pick width
    int cursor = 0;
    // Open on the current mask's lowest set bit when it's still free (-1
    // when the counter is off - no candidate matches, cursor stays 0).
    int currentStart = bcdBitIndexIn( globalState.config.bcdPins, 0 );
    for ( int i = 0; i < candidateCount; i++ ) {
        if ( candidates[ i ] == currentStart ) {
            cursor = i + hasRouted; // slot 0 is the Routed stop when present
            break;
        }
    }
    int stopCount = candidateCount + hasRouted;
    int start = -1;
    int width = 1;
    int maxWidth = 1;

    // getButtonState() is a LEVEL (currentButtonState), not an edge - one
    // probe press must not confirm both steps, so the probe confirm disarms
    // on the step transition and re-arms once the button reads released.
    // Start DISARMED: the probe press that entered this picker is still down
    // (getButtonState is a level), and an armed confirm would pick step 0's
    // opening candidate instantly. The cancel code arms the same way.
    bool probeConfirmArmed = false;
    bool probeCancelArmed = false;

    char valueText[ 16 ];
    char maskText[ 16 ];
    if ( hasRouted && cursor == 0 ) {
        if ( routedMask == 0 ) {
            snprintf( valueText, sizeof( valueText ), "none" );
        } else {
            bcdFormatMask( routedMask, maskText, sizeof( maskText ) );
            snprintf( valueText, sizeof( valueText ), "%s", maskText );
        }
        bcdDrawFrame( "Routed", valueText );
    } else {
        bcdPinLabel( candidates[ cursor - hasRouted ], valueText,
                     sizeof( valueText ) );
        bcdDrawFrame( "Start", valueText );
    }

    while ( true ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        probing.justReadProbe( true );

        if ( !probeConfirmArmed && probeButton.getButtonState( ) != 2 ) {
            probeConfirmArmed = true;
        }
        if ( !probeCancelArmed && probeButton.getButtonState( ) != 1 ) {
            probeCancelArmed = true;
        }

        // Cancel (hold / raw probe 1 / serial byte): nothing changed. A
        // serial byte returns -2 (tear down the whole UI, sub-editor
        // contract); hold/probe return -1 (cancel just this picker).
        bool serialCancel = ( Serial.available( ) > 0 );
        if ( serialCancel ) {
            Serial.read( );
        }
        if ( encoderButtonState == HELD ||
             ( probeCancelArmed && probeButton.getButtonState( ) == 1 ) ||
             serialCancel ) {
            rotaryDivider = lastDivider;
            encoderButtonState = IDLE;
            requestLedShow( -1 );
            Menus::getInstance( ).inClickMenu = 0;
            g_gpioUiShowsCircuit = false;
            return serialCancel ? -2 : -1;
        }

        // Confirm (click-release / raw probe 2)
        if ( ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeConfirmArmed && probeButton.getButtonState( ) == 2 ) ) {
            encoderButtonState = IDLE;
            lastButtonEncoderState = IDLE; // step 2 needs a NEW press
            probeConfirmArmed = false;     // ...and a NEW probe press
            if ( step == 0 && hasRouted && cursor == 0 ) {
                if ( routedMask == 0 ) {
                    // "Routed  none": nothing to commit - refuse and stay
                    // (the pin list's refuse idiom), so the stop keeps its
                    // place without inventing a range.
                    Serial.println(
                        "\r\nBCD refused reason=\"nothing routed\"" );
                    bcdDrawFrame( "Routed", "none" );
                    continue;
                }
                // Routed picked: commit every wired+claimable pin, done -
                // no width step (the wires already chose it). The range
                // follows the wiring again from here.
                s_bcdRangeByHand = false;
                globalState.setBcdPins( routedMask );
                bcdApply( );
                rotaryDivider = lastDivider;
                Menus::getInstance( ).inClickMenu = 0;
                g_gpioUiShowsCircuit = false;
                requestLedShow( -1 );
                return 0;
            }
            if ( step == 0 ) {
                // Start picked - the width pick spans the contiguous
                // claimable run from it.
                start = candidates[ cursor - hasRouted ];
                maxWidth = 0;
                for ( int idx = start; idx <= 9; idx++ ) {
                    if ( !bcdPinClaimable( idx ) ) {
                        break;
                    }
                    maxWidth++;
                }
                if ( maxWidth < 1 ) {
                    maxWidth = 1; // start itself was claimable
                }
                width = bcdPinCount( globalState.config.bcdPins );
                if ( width < 1 ) {
                    width = 4; // counter off - open on one hex digit
                }
                if ( width > maxWidth ) {
                    width = maxWidth;
                }
                step = 1;
                lastEncoderPosition = encoderPosition;
                snprintf( valueText, sizeof( valueText ), "%d bit%s", width,
                          width == 1 ? "" : "s" );
                bcdDrawFrame( "Width", valueText );
                continue;
            }
            // Width picked - commit the contiguous mask (the accessor
            // wraps the stored value into it), drive the value. This range
            // is the user's: opening the counter leaves it alone until a
            // reboot, a slot load, or Routed.
            s_bcdRangeByHand = true;
            globalState.setBcdPins(
                (int)( ( ( ( 1u << width ) - 1 ) << start ) & 0x3FFu ) );
            bcdApply( );
            rotaryDivider = lastDivider;
            Menus::getInstance( ).inClickMenu = 0;
            g_gpioUiShowsCircuit = false;
            requestLedShow( -1 );
            return 0;
        }

        long currentEncoderPosition = encoderPosition;
        long encoderDelta = -( currentEncoderPosition - lastEncoderPosition );
        if ( encoderDelta != 0 ) {
            lastEncoderPosition = currentEncoderPosition;
            // NO acceleration on a <=11-stop dial: the bench run (2026-08-31)
            // overshot the width pick all night (8->6->4->1). One detent =
            // one step, and the width CLAMPS at its ends instead of wrapping
            // - a dial with endpoints reads as a dial.
            int steps = ( encoderDelta > 0 ) ? 1 : -1;
            if ( step == 0 ) {
                cursor = ( ( cursor + steps ) % stopCount + stopCount ) % stopCount;
                if ( hasRouted && cursor == 0 ) {
                    if ( routedMask == 0 ) {
                        snprintf( valueText, sizeof( valueText ), "none" );
                    } else {
                        bcdFormatMask( routedMask, maskText,
                                       sizeof( maskText ) );
                        snprintf( valueText, sizeof( valueText ), "%s",
                                  maskText );
                    }
                    bcdDrawFrame( "Routed", valueText );
                } else {
                    bcdPinLabel( candidates[ cursor - hasRouted ], valueText,
                                 sizeof( valueText ) );
                    bcdDrawFrame( "Start", valueText );
                }
            } else {
                width += steps;
                if ( width < 1 ) width = 1;
                if ( width > maxWidth ) width = maxWidth;
                snprintf( valueText, sizeof( valueText ), "%d bit%s", width,
                          width == 1 ? "" : "s" );
                bcdDrawFrame( "Width", valueText );
            }
        }
    }

    // Should never reach here
    rotaryDivider = lastDivider;
    Menus::getInstance( ).inClickMenu = 0;
    g_gpioUiShowsCircuit = false;
    return -1;
}

// ============================================================================
// GPIO options carousel (Phase 2, CodeDocs/GPIO_plan.md). Launched from
// encoderNetHighlight() mode-1 when a turn lands on a highlighted routable-
// GPIO net. Two-level modal: the carousel scrolls Direction - PWM - Pulls -
// BCD; click/probe-connect enters an item's sub-editor; the sub-editor
// returns to the carousel on confirm OR cancel (the carousel is the
// stay-in-place level); hold/probe-remove/serial byte exits the whole thing.
//
// This is the codebase's first NESTED modal, and the raw probe codes and
// encoder HELD are LEVELS, not edges (RotaryEncoder.cpp re-stamps HELD every
// pass while the button is down past the threshold) - so every trigger that
// crossed a level boundary is disarmed on the way back up and re-arms only
// once its level reads clear. Without that, the probe-remove that cancelled
// a sub-editor would cascade-cancel the carousel on the very next pass.
// ============================================================================

// Sub-editor return codes: 0 = confirmed, -1 = cancelled (nothing beyond
// what the editor already applied live), -2 = serial byte (the carousel
// propagates this as a full exit - a typing user wants the terminal back),
// -3 = refused to open (bcdAdjust/bcdRangeSetup with no free pins). -3 is
// NOT the escape gesture: every caller falls through to its stay-in-place
// re-assert block, so a refusal never teleports the user out of the menu.

enum GpioCarouselItem {
    GPIO_ITEM_DIRECTION = 0,
    GPIO_ITEM_PWM,
    GPIO_ITEM_PULLS,
    GPIO_ITEM_BCD,
};

// Order matches config.gpioPulls / updateStateFromGPIOConfig's switch:
// 0 = pulldown, 1 = pullup, 2 = none, 3 = bus keeper.
static const char* gpioPullNames[ 4 ] = { "down", "up", "none", "keep" };

// The frequency a pin really runs at for the request stored in
// gpioPWMFrequency[] (PwmFreqStep.h: the timer's whole milliseconds below
// 10 Hz, the slice's whole divider and count above). Every screen shows this,
// never the request - "only show frequencies that can actually be generated"
// (Kevin, 2026-11-23).
float gpioPwmRealFrequency( int gpioIdx ) {
    if ( gpioIdx < 0 || gpioIdx > 9 ) {
        return 0.0f;
    }
    return pwmFreqActual( gpioPWMFrequency[ gpioIdx ], clock_get_hz( clk_sys ),
                          gpioPwmOnPio( gpioIdx ) ? PWM_GEN_PIO : PWM_GEN_SLICE );
}

// Short text for what a request of `freq` puts on THIS pin, on the generator
// it is on right now, for the editor and the Set Pins list: engineering
// notation from 1 kHz, six characters at most: "0.500", "10.0", "440",
// "1.000k", "44.10k", "75.00M".
static void gpioFormatFrequency( int gpioIdx, float freq, char* buf, size_t bufLen ) {
    pwmFreqFormat( pwmFreqActual( freq, clock_get_hz( clk_sys ),
                                  gpioPwmOnPio( gpioIdx ) ? PWM_GEN_PIO : PWM_GEN_SLICE ),
                   buf, bufLen );
}

// Where a pin that has never had a frequency starts when PWM is turned on
// from the board: 10 Hz until one has been confirmed in a Freq editor, then
// that one, so a second pin starts where the first was left (Kevin,
// 2026-11-22). It is a starting point and nothing more: a pin that has had a
// frequency of its own (s_gpioPwmFreqSet) comes back on that, and this never
// moves a pin that is running (Kevin, 2026-11-23: "I just meant it should
// start there in the adjustment if it's never been set").
// ponytail: RAM only, back to 10 Hz after a reboot; make it a config key if
// that turns out to matter.
static float s_gpioPwmLastFreq = 10.0f;

// The request this pin's pair partner is running on their shared slice, or 0
// when the slice is free (gpioPwmPio* near the top of this file has the whole
// story of the pairs). A pin with a partner there needs a state machine for
// any other frequency of 10 Hz or more.
static float gpioPwmPartnerRequest( int gpioIdx ) {
    if ( gpioIdx < 0 || gpioIdx > 7 ) {
        return 0.0f;
    }
    int partner = gpioIdx ^ 1;
    return gpioPwmOnSlice( partner ) ? gpioPWMFrequency[ partner ] : 0.0f;
}

// The error for "no state machine free", on the panel: held with a bounded,
// serviced wait, cut short by a key or the wheel button. (Not oled.oledHold:
// every editor frame goes out through clearPrintShowRich's priority flush,
// which bypasses the hold gate, and clearPrintShow's own waitToFinish does
// nothing.) setupPWM has already printed the reason when it was the one that
// refused; `print` is for the wheel, which stops at the partner's frequency
// without asking. The caller repaints its frame and resyncs the wheel.
static void gpioPwmNoPioNotice( int gpioIdx, bool print ) {
    if ( print ) {
        gpioPwmPrintNoPio( gpioIdx );
    }
    if ( !oled.oledConnected ) {
        return; // the terminal line is the whole notice
    }
    char toast[ 32 ];
    snprintf( toast, sizeof( toast ), "no PIO free\nshares GPIO %d", ( gpioIdx ^ 1 ) + 1 );
    oled.clearPrintShow( toast, 2, 0 ); // the (text, size, wait) overload; the wait does nothing
    ReadingDisplay::resetLastShown( );
    unsigned long start = millis( );
    while ( millis( ) - start < 1200 ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        if ( Serial.available( ) > 0 ||
             ( millis( ) - start > 300 && isEncoderButtonPhysicallyPressed( ) ) ) {
            break;
        }
    }
}

// Current-state text for a carousel row, read from config / the live PWM
// flags - cheap lookups only.
static void gpioCarouselItemState( int gpioIdx, int item, char* buf,
                                   size_t bufLen ) {
    switch ( item ) {
        case GPIO_ITEM_DIRECTION:
            snprintf( buf, bufLen, "%s",
                      globalState.config.gpioDirection[ gpioIdx ] == 0 ? "out"
                                                                       : "in" );
            break;
        case GPIO_ITEM_PWM:
            snprintf( buf, bufLen, "%s",
                      ( gpioPWMEnabled[ gpioIdx ] || gpioSlowPWMEnabled[ gpioIdx ] )
                          ? "on"
                          : "off" );
            break;
        case GPIO_ITEM_PULLS: {
            int pull = globalState.config.gpioPulls[ gpioIdx ];
            if ( pull < 0 || pull > 3 ) {
                pull = 2;
            }
            snprintf( buf, bufLen, "%s", gpioPullNames[ pull ] );
            break;
        }
        case GPIO_ITEM_BCD:
            if ( globalState.config.bcdPins == 0 ) {
                snprintf( buf, bufLen, "off" );
            } else {
                // The LIVE pins, not the stored field: a probe tap / pad
                // action / MicroPython write shows up here immediately.
                bcdFormatValue( bcdReadValue( ), buf, bufLen );
            }
            break;
        default:
            buf[ 0 ] = '\0';
            break;
    }
}

// One CHOOSING frame: a small header over "< item  state >", and the same on
// one overwritten terminal line. The arrows are what say "turn to pick" -
// every screen that edits a value paints it big through bcdDrawFrame
// instead, so the two never look alike (Kevin, 2026-11-23: the PWM Freq /
// Duty picker and the adjust it opens used to be the same frame).
//
// The LED matrix is deliberately untouched - the highlighted net IS this
// pin's net, and painting the option name over it hid the circuit the user
// is configuring (Kevin's ruling).
static void gpioChoiceDrawFrame( const char* header, const char* itemName,
                                 const char* stateText ) {
    bool haveState = ( stateText != nullptr && stateText[ 0 ] != '\0' );
    if ( oled.oledConnected ) {
        char optionText[ 24 ];
        if ( haveState ) {
            // Two spaces while the row stays inside 15 characters - what
            // Pragmatism 8pt fits across 128 px ("< Pulls  keep >") - and one
            // for the wide ones ("< Freq 75.00M >").
            const char* gap =
                ( strlen( itemName ) + strlen( stateText ) <= 9 ) ? "  " : " ";
            snprintf( optionText, sizeof( optionText ), "< %s%s%s >", itemName,
                      gap, stateText );
        } else {
            snprintf( optionText, sizeof( optionText ), "< %s >", itemName );
        }
        // Header in Andale Mono 5pt (index 12, the ReadingDisplay header
        // idiom, pinned to its 7px cap height); option row in Pragmatism 8pt
        // (index 19).
        OledTextRow rows[ 2 ] = { };
        rows[ 0 ].segs[ 0 ] = { header, 12, OLED_ALIGN_INHERIT };
        rows[ 0 ].segCount = 1;
        rows[ 0 ].align = OLED_ALIGN_CENTER;
        rows[ 0 ].fixedH = 7;
        rows[ 1 ].segs[ 0 ] = { optionText, 19, OLED_ALIGN_INHERIT };
        rows[ 1 ].segCount = 1;
        rows[ 1 ].align = OLED_ALIGN_CENTER;
        oled.clearPrintShowRich( rows, 2, 1, true, true, true );
        ReadingDisplay::resetLastShown( ); // the next editor frame goes through ReadingDisplay::show, which dedupes on lastLine
    }

    // Serial is the whole readout on a board with no OLED (the LED matrix
    // used to be the fallback) - one overwritten line, not a scroll.
    Serial.print( "\r  " );
    Serial.print( header );
    Serial.print( ": " );
    Serial.print( itemName );
    if ( haveState ) {
        Serial.print( "  " );
        Serial.print( stateText );
    }
    Serial.print( "                    \r" );
    Serial.flush( );
}

// One options-carousel frame: the pin's name over the focused option and
// what it is set to right now.
static void gpioCarouselDrawFrame( int gpioIdx, int item ) {
    static const char* itemNames[ 4 ] = { "Dir", "PWM", "Pulls", "BCD" };
    char stateText[ 16 ];
    gpioCarouselItemState( gpioIdx, item, stateText, sizeof( stateText ) );
    char pinLabel[ 16 ];
    bcdPinLabel( gpioIdx, pinLabel, sizeof( pinLabel ) );
    gpioChoiceDrawFrame( pinLabel, itemNames[ item ], stateText );
}

// The editor's one way to put a frequency on a running pin. setupPWM routes
// it - the timer below 10 Hz, the pair's slice, or a state machine of the
// pin's own when the partner has the slice at another frequency - and crosses
// between them cleanly in either direction (setPWMFrequency() cannot: it
// routes by the generator the pin is on and refuses the slow->fast crossing).
// The request goes on the millihertz grid first, which is what a slot's
// three-decimal text holds exactly. The cancel-restore path comes through
// here too.
//
// Returns false, with nothing changed, when the pin would need a state
// machine and none is free (setupPWM has printed why).
static bool gpioPwmApplyFrequency( int gpioIdx, float freq ) {
    if ( freq < 0.01f ) {
        freq = 0.01f;
    }
    if ( freq > 62500000.0f ) {
        freq = 62500000.0f;
    }
    // ... unless it already is the partner's slice setting (the wheel's
    // no-machine walk hands back the partner's own number): at tens of hertz
    // the slice's counts sit closer than a millihertz, and rounding could
    // turn "join the partner" into "needs a state machine".
    float theirs = gpioPwmPartnerRequest( gpioIdx );
    if ( !( theirs > 0.0f && pwmFreqSameSlice( freq, theirs, clock_get_hz( clk_sys ) ) ) ) {
        freq = (float)( (double)(int64_t)( (double)freq * 1000.0 + 0.5 ) / 1000.0 );
    }
    float duty = gpioPWMDutyCycle[ gpioIdx ];
    if ( duty < 0.0f || duty > 1.0f ) {
        duty = 0.5f;
    }
    return setupPWM( gpioIdx + 1, freq, duty ) == 0;
}

// Sub-editor frame label: "GPIO 2 Dir", "Tx Pull". Every editor frame
// names WHICH pin it edits - three near-identical "Dir  in" screens in a
// row (the mux-select bench flow) invited editing the wrong line, and only
// the carousel header carried the identity. Longest is "GPIO 8 Duty"
// (11 chars), well inside ReadingDisplay's 21-char header budget.
static void gpioEditorFrameLabel( int gpioIdx, const char* what, char* buf,
                                  size_t bufLen ) {
    char pinName[ 12 ];
    bcdPinLabel( gpioIdx, pinName, sizeof( pinName ) );
    snprintf( buf, bufLen, "%s %s", pinName, what );
}

// Direction sub-editor: encoder toggles Input/Output, click/probe-connect
// confirms (config write + applyPinConfig), hold/probe-remove cancels with
// nothing written. Engine semantic (updateStateFromGPIOConfig's switch):
// direction 0 = output, 1 = input.
static int gpioDirectionEditor( int gpioIdx ) {
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;

    EncoderAccelerator accelerator = EncoderAccelerator::Slow( );
    long lastEncoderPosition = encoderPosition;
    float encoderAccumulator = 0.0f;

    int dir = ( globalState.config.gpioDirection[ gpioIdx ] == 1 ) ? 1 : 0;

    // The probe raw-2 level that ENTERED this editor must not instantly
    // confirm; the raw-1 arm mirrors it so nothing stale cancels either.
    bool probeConfirmArmed = false;
    bool probeCancelArmed = false;

    char frameLabel[ 20 ];
    gpioEditorFrameLabel( gpioIdx, "Dir", frameLabel, sizeof( frameLabel ) );
    bcdDrawFrame( frameLabel, dir == 0 ? "out" : "in" );

    while ( true ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        probing.justReadProbe( true );

        int probeState = probeButton.getButtonState( );
        if ( !probeConfirmArmed && probeState != 2 ) {
            probeConfirmArmed = true;
        }
        if ( !probeCancelArmed && probeState != 1 ) {
            probeCancelArmed = true;
        }

        if ( Serial.available( ) > 0 ) {
            Serial.read( );
            return -2; // carousel exits fully
        }

        if ( encoderButtonState == HELD ||
             ( probeCancelArmed && probeState == 1 ) ) {
            encoderButtonState = IDLE;
            return -1; // nothing written
        }

        if ( ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeConfirmArmed && probeState == 2 ) ) {
            encoderButtonState = IDLE;
            // Only a CHANGED direction goes through the funnel: an unchanged
            // confirm must not re-run "output starts low" over a pin the
            // user set HIGH (or displace its live PWM for nothing).
            if ( dir != globalState.config.gpioDirection[ gpioIdx ] ) {
                globalState.config.gpioDirection[ gpioIdx ] = dir;
                applyPinConfig( gpioIdx ); // re-mux + dir/pulls + markDirty
            }
            return 0;
        }

        long currentEncoderPosition = encoderPosition;
        long encoderDelta = -( currentEncoderPosition - lastEncoderPosition );
        if ( encoderDelta != 0 ) {
            lastEncoderPosition = currentEncoderPosition;
            encoderAccumulator += accelerator.getAcceleratedDelta( encoderDelta );
            int steps = (int)encoderAccumulator;
            if ( steps != 0 ) {
                encoderAccumulator -= steps;
                dir = 1 - dir; // two options: any detent batch flips
                bcdDrawFrame( frameLabel, dir == 0 ? "out" : "in" );
            }
        }
    }

    return -1; // unreachable
}

// Pulls sub-editor: encoder cycles Down/Up/None/Keeper, click confirms.
// An INPUT applies immediately through applyPinConfig(); an OUTPUT just
// stores + markDirty (pulls take effect when it becomes an input - the
// config funnel would stomp the output level for nothing).
static int gpioPullsEditor( int gpioIdx ) {
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;

    EncoderAccelerator accelerator = EncoderAccelerator::Slow( );
    long lastEncoderPosition = encoderPosition;
    float encoderAccumulator = 0.0f;

    int sel = globalState.config.gpioPulls[ gpioIdx ];
    if ( sel < 0 || sel > 3 ) {
        sel = 2; // none
    }

    bool probeConfirmArmed = false;
    bool probeCancelArmed = false;

    char frameLabel[ 20 ];
    gpioEditorFrameLabel( gpioIdx, "Pull", frameLabel, sizeof( frameLabel ) );
    bcdDrawFrame( frameLabel, gpioPullNames[ sel ] );

    while ( true ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        probing.justReadProbe( true );

        int probeState = probeButton.getButtonState( );
        if ( !probeConfirmArmed && probeState != 2 ) {
            probeConfirmArmed = true;
        }
        if ( !probeCancelArmed && probeState != 1 ) {
            probeCancelArmed = true;
        }

        if ( Serial.available( ) > 0 ) {
            Serial.read( );
            return -2;
        }

        if ( encoderButtonState == HELD ||
             ( probeCancelArmed && probeState == 1 ) ) {
            encoderButtonState = IDLE;
            return -1;
        }

        if ( ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeConfirmArmed && probeState == 2 ) ) {
            encoderButtonState = IDLE;
            globalState.config.gpioPulls[ gpioIdx ] = sel;
            if ( globalState.config.gpioDirection[ gpioIdx ] == 1 ) {
                applyPinConfig( gpioIdx ); // input: pulls take effect now
            } else {
                globalState.markDirty( ); // output: stored for later
            }
            return 0;
        }

        long currentEncoderPosition = encoderPosition;
        long encoderDelta = -( currentEncoderPosition - lastEncoderPosition );
        if ( encoderDelta != 0 ) {
            lastEncoderPosition = currentEncoderPosition;
            encoderAccumulator += accelerator.getAcceleratedDelta( encoderDelta );
            int steps = (int)encoderAccumulator;
            if ( steps != 0 ) {
                encoderAccumulator -= steps;
                sel = ( ( sel + steps ) % 4 + 4 ) % 4;
                bcdDrawFrame( frameLabel, gpioPullNames[ sel ] );
            }
        }
    }

    return -1; // unreachable
}

// A frequency typed on the terminal while a Freq editor is open (Kevin,
// 2026-11-23): "440", "0.5", "44.1k", "1M", then Enter. Any byte used to
// leave the GPIO menus; a number is the exception, because here it can mean
// only one thing. The line shows in place of the value while it is typed,
// nothing reaches the pin before Enter, and once a line has started every
// byte up to its Enter is consumed here whether the line is good or not -
// "khz" left in the port would run k, h and z as main-menu commands.
struct GpioPwmTyped {
    char text[ 12 ];
    uint8_t len;
};
enum {
    PWM_TYPED_NONE = 0, // nothing arrived
    PWM_TYPED_CHANGED,  // the line changed (or was dropped): repaint
    PWM_TYPED_ENTER,    // Enter on a number: *hz is it
    PWM_TYPED_LEAVE,    // not a number: the old "any key leaves", byte consumed
};

static int gpioPwmTypedPoll( GpioPwmTyped& t, float* hz ) {
    int result = PWM_TYPED_NONE;
    while ( Serial.available( ) > 0 ) {
        int c = Serial.read( );
        if ( t.len == 0 ) {
            if ( ( c >= '0' && c <= '9' ) || c == '.' ) {
                t.text[ t.len++ ] = (char)c;
                t.text[ t.len ] = '\0';
                result = PWM_TYPED_CHANGED;
                continue;
            }
            return PWM_TYPED_LEAVE;
        }
        if ( c == '\r' || c == '\n' ) {
            if ( c == '\r' ) {
                // CR LF is one Enter. The LF can trail by a USB packet, and
                // left in the port it is the next screen's "any key".
                unsigned long waitStart = millis( );
                while ( Serial.available( ) == 0 && millis( ) - waitStart < 3 ) {
                }
                if ( Serial.peek( ) == '\n' ) {
                    Serial.read( );
                }
            }
            bool ok = ( pwmFreqParse( t.text, hz ) == 1 );
            t.len = 0;
            t.text[ 0 ] = '\0';
            return ok ? PWM_TYPED_ENTER : PWM_TYPED_CHANGED;
        }
        if ( c == 0x08 || c == 0x7F ) { // backspace; the last one drops the line
            t.text[ --t.len ] = '\0';
            result = PWM_TYPED_CHANGED;
            continue;
        }
        if ( c < 0x20 ) {
            // Esc drops the line and stays. Ctrl-C and the app's own control
            // bytes drop it and leave, as they always did.
            t.len = 0;
            t.text[ 0 ] = '\0';
            return ( c == 0x1B ) ? PWM_TYPED_CHANGED : PWM_TYPED_LEAVE;
        }
        if ( t.len < sizeof( t.text ) - 1 ) {
            t.text[ t.len++ ] = (char)c;
            t.text[ t.len ] = '\0';
            result = PWM_TYPED_CHANGED;
        }
    }
    return result;
}

// What the value row shows: the line being typed, with a cursor, or `live`.
static const char* gpioPwmTypedShown( const GpioPwmTyped& t, const char* live,
                                      char* buf, size_t bufLen ) {
    if ( t.len == 0 ) {
        return live;
    }
    snprintf( buf, bufLen, "%s_", t.text );
    return buf;
}

// Frequency by digits ([clickwheel] pwm_freq_entry = digits; Kevin,
// 2026-11-22): whole hertz, typed with the wheel. A turn picks 0-9 for the
// last digit, a click (probe Connect) keeps it and adds the next, a hold
// (probe Remove) sets the pin to the number on the screen - the text entry's
// gestures (Menus.cpp getActionString). It is the one editor here where a
// hold KEEPS, so the frame says so. Nothing reaches the pin before the hold:
// 4, 44, 441 on the way to 44100 would drag a running pin through the 10 Hz
// slow/fast crossing. A hold on 0 changes nothing, which is the wheel's way
// out; a number past the top of the range lands on the top (clk / 2).
// A number typed on the terminal replaces the digits on the screen until its
// Enter (or the hold) sets it; a turn or a click goes back to the digits.
// ponytail: no backspace and no decimal point on the wheel - a wrong digit
// is a re-entry, and anything below 1 Hz is the scroll editor's or the
// terminal's.
static int gpioPwmFreqDigits( int gpioIdx ) {
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;

    const long kCountsPerDetent = 8; // gpioPwmParamAdjust's
    const int kMaxDigits = 8;        // 62500000
    long lastEncoderPosition = encoderPosition;

    char digits[ kMaxDigits + 1 ] = "0";
    int count = 1;

    bool probeClickArmed = false;
    bool probeHoldArmed = false;

    GpioPwmTyped typed = { "", 0 };
    float typedHz = 0.0f;
    char shown[ 16 ];

    char frameLabel[ 24 ]; // "GPIO 8 Hz  hold=set": inside the 21-char header
    gpioEditorFrameLabel( gpioIdx, "Hz  hold=set", frameLabel,
                          sizeof( frameLabel ) );
    bcdDrawFrame( frameLabel, digits );

    while ( true ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        probing.justReadProbe( true );

        int probeState = probeButton.getButtonState( );
        if ( !probeClickArmed && probeState != 2 ) {
            probeClickArmed = true;
        }
        if ( !probeHoldArmed && probeState != 1 ) {
            probeHoldArmed = true;
        }

        int typedEvent = gpioPwmTypedPoll( typed, &typedHz );
        if ( typedEvent == PWM_TYPED_LEAVE ) {
            return -2; // nothing was applied
        }
        if ( typedEvent == PWM_TYPED_CHANGED ) {
            bcdDrawFrame( frameLabel, gpioPwmTypedShown( typed, digits, shown,
                                                         sizeof( shown ) ) );
        }

        // Hold, or Enter on a typed line: set what the screen shows.
        if ( typedEvent == PWM_TYPED_ENTER || encoderButtonState == HELD ||
             ( probeHoldArmed && probeState == 1 ) ) {
            encoderButtonState = IDLE;
            float hz = typedHz;
            if ( typedEvent != PWM_TYPED_ENTER ) {
                hz = (float)atol( digits );
                if ( typed.len > 0 && pwmFreqParse( typed.text, &hz ) != 1 ) {
                    hz = 0.0f; // a half-typed line is not a number
                }
            }
            if ( hz <= 0.0f ) {
                return -1; // nothing entered: the pin keeps what it had
            }
            if ( !gpioPwmApplyFrequency( gpioIdx, hz ) ) { // clamps to the range
                // No state machine for it. Out, not back to the digits: there
                // is no backspace here, so staying would leave only this
                // number to set again.
                gpioPwmNoPioNotice( gpioIdx, false );
                return -1;
            }
            s_gpioPwmLastFreq = gpioPWMFrequency[ gpioIdx ]; // what landed
            return 0;
        }

        // Click: this digit stays, the next one starts at 0.
        if ( ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeClickArmed && probeState == 2 ) ) {
            encoderButtonState = IDLE;
            lastButtonEncoderState = IDLE;
            probeClickArmed = false; // a NEW press for the next digit
            typed.len = 0; // the wheel takes the screen back
            if ( count < kMaxDigits ) {
                digits[ count++ ] = '0';
                digits[ count ] = '\0';
                bcdDrawFrame( frameLabel, digits );
            }
            // Each digit starts a clean detent away from its neighbours: a
            // part-turn left over from the last one (or the click's own
            // jiggle) must not tip the fresh 0 (gpioPwmEditor's resync).
            lastEncoderPosition = encoderPosition;
            continue;
        }

        long encoderDelta = -( encoderPosition - lastEncoderPosition );
        int detents = (int)( encoderDelta / kCountsPerDetent );
        if ( detents != 0 ) {
            lastEncoderPosition -= (long)detents * kCountsPerDetent;
            typed.len = 0; // the wheel takes the screen back
            int d = digits[ count - 1 ] - '0';
            digits[ count - 1 ] = (char)( '0' + ( ( d + detents ) % 10 + 10 ) % 10 );
            bcdDrawFrame( frameLabel, digits );
        }
    }

    return -1; // unreachable
}

// Live Freq/Duty adjust (the PWM sub-editor's leaf). Every detent lands on
// the pin immediately. Frequency: one detent is one step, and the step is a
// digit of the value picked by how fast the wheel is turning (PwmFreqStep.h -
// a slow detent moves the readout's last place, a spin walks the leading
// digit, so 10 Hz to the top is a few turns and it still lands on round
// numbers). Duty is linear 1% steps on the Slow accelerator. Click keeps the
// value (the setup/set functions already persisted it + markDirty); hold
// restores the entry value through the same crossing-aware apply path. A
// frequency typed on the terminal (gpioPwmTypedPoll) shows in place of the
// value and lands on Enter or the click; a turn drops it.
static int gpioPwmParamAdjust( int gpioIdx, bool isFreq ) {
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;

    EncoderAccelerator accelerator = EncoderAccelerator::Slow( );
    long lastEncoderPosition = encoderPosition;
    float encoderAccumulator = 0.0f;

    // Frequency only. Raw counts per detent on the V5's wheel (the encoder
    // driver's own rotaryDivider default); the remainder stays in
    // lastEncoderPosition so the trip points sit a full detent apart.
    const long kCountsPerDetent = 8;
    int freqGear = 0;
    int freqLastDir = 0;
    unsigned long freqLastStepMs = 0;

    float entryValue =
        isFreq ? gpioPWMFrequency[ gpioIdx ] : gpioPWMDutyCycle[ gpioIdx ];
    float value = entryValue;
    // Every live step re-runs setupPWM, which marks the pin as having a
    // frequency of its own. Only a confirmed Freq is that.
    const uint16_t freqSetAtEntry = s_gpioPwmFreqSet;
    // And every live step is an audition, not a setting (s_gpioPwmLiveEdit):
    // each way out clears it, and whatever the pin is left on - the entry
    // value restored, or the one confirmed - is then settled.
    s_gpioPwmLiveEdit = isFreq;

    bool probeConfirmArmed = false;
    bool probeCancelArmed = false;

    GpioPwmTyped typed = { "", 0 }; // Freq only
    float typedHz = 0.0f;
    char shown[ 16 ];

    char frameLabel[ 20 ];
    gpioEditorFrameLabel( gpioIdx, isFreq ? "Freq" : "Duty", frameLabel,
                          sizeof( frameLabel ) );
    char valueText[ 16 ];
    if ( isFreq ) {
        gpioFormatFrequency( gpioIdx, value, valueText, sizeof( valueText ) );
    } else {
        snprintf( valueText, sizeof( valueText ), "%d%%",
                  (int)( value * 100.0f + 0.5f ) );
    }
    bcdDrawFrame( frameLabel, valueText );

    while ( true ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        probing.justReadProbe( true );

        int probeState = probeButton.getButtonState( );
        if ( !probeConfirmArmed && probeState != 2 ) {
            probeConfirmArmed = true;
        }
        if ( !probeCancelArmed && probeState != 1 ) {
            probeCancelArmed = true;
        }

        // The terminal. For Freq a typed number is taken (see
        // gpioPwmTypedPoll): Enter sets the pin and confirms. Any other byte
        // restores the entry value and propagates the full exit. (PWM is NOT
        // the live counter - bcdAdjust keeps whatever the wheel put on the
        // pins because the pins ARE the value; a frequency the user was only
        // auditioning has no such claim.)
        int typedEvent = PWM_TYPED_NONE;
        if ( isFreq ) {
            typedEvent = gpioPwmTypedPoll( typed, &typedHz );
        } else if ( Serial.available( ) > 0 ) {
            Serial.read( );
            typedEvent = PWM_TYPED_LEAVE;
        }
        if ( typedEvent == PWM_TYPED_LEAVE ) {
            if ( value != entryValue ) {
                if ( isFreq ) {
                    gpioPwmApplyFrequency( gpioIdx, entryValue );
                } else {
                    setPWMDutyCycle( gpioIdx + 1, entryValue );
                }
            }
            s_gpioPwmFreqSet = freqSetAtEntry;
            s_gpioPwmLiveEdit = false;
            gpioPwmHandBackIfMatched( gpioIdx );
            return -2;
        }
        if ( typedEvent == PWM_TYPED_CHANGED ) {
            bcdDrawFrame( frameLabel, gpioPwmTypedShown( typed, valueText, shown,
                                                         sizeof( shown ) ) );
        }

        // Cancel: restore the entry value on the pin (same routed path the
        // live steps used - it may sit across the 10 Hz boundary).
        if ( encoderButtonState == HELD ||
             ( probeCancelArmed && probeState == 1 ) ) {
            encoderButtonState = IDLE;
            if ( value != entryValue ) {
                if ( isFreq ) {
                    gpioPwmApplyFrequency( gpioIdx, entryValue );
                } else {
                    setPWMDutyCycle( gpioIdx + 1, entryValue );
                }
            }
            s_gpioPwmFreqSet = freqSetAtEntry;
            s_gpioPwmLiveEdit = false;
            gpioPwmHandBackIfMatched( gpioIdx );
            return -1;
        }

        // Confirm: the value is already live and persisted - unless a typed
        // line is on the screen, and then THAT is what a confirm sets.
        if ( typedEvent == PWM_TYPED_ENTER ||
             ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeConfirmArmed && probeState == 2 ) ) {
            encoderButtonState = IDLE;
            if ( typedEvent == PWM_TYPED_ENTER ||
                 ( typed.len > 0 && pwmFreqParse( typed.text, &typedHz ) == 1 ) ) {
                if ( !gpioPwmApplyFrequency( gpioIdx, typedHz ) ) { // clamps to the range
                    // No state machine for it: say so and stay, on what the
                    // pin still has.
                    gpioPwmNoPioNotice( gpioIdx, false );
                    typed.len = 0;
                    lastEncoderPosition = encoderPosition;
                    lastButtonEncoderState = IDLE;
                    bcdDrawFrame( frameLabel, valueText );
                    continue;
                }
                value = gpioPWMFrequency[ gpioIdx ]; // what landed
            }
            s_gpioPwmFreqSet = freqSetAtEntry;
            if ( isFreq ) {
                s_gpioPwmFreqSet |= (uint16_t)( 1u << gpioIdx ); // this pin's own now
                s_gpioPwmLastFreq = value; // a never-set pin's PWM starts here
            }
            s_gpioPwmLiveEdit = false;
            gpioPwmHandBackIfMatched( gpioIdx );
            return 0;
        }

        long currentEncoderPosition = encoderPosition;
        long encoderDelta = -( currentEncoderPosition - lastEncoderPosition );
        if ( isFreq ) {
            int detents = (int)( encoderDelta / kCountsPerDetent );
            if ( detents != 0 ) {
                lastEncoderPosition -= (long)detents * kCountsPerDetent;
                if ( typed.len > 0 ) {
                    typed.len = 0; // the wheel takes the screen back
                    bcdDrawFrame( frameLabel, valueText );
                }
                int dir = ( detents > 0 ) ? 1 : -1;
                // Each detent goes to the next frequency the pin can really
                // make (PwmFreqStep.h), from the one on the screen. With the
                // partner on the pair's slice, 10 Hz and up is a state
                // machine's range if this pin has one or could get one right
                // now (asked, not claimed). If it could not, the wheel has
                // the timer's range and the partner's frequency, which is all
                // the slice has for it.
                float theirs = gpioPwmPartnerRequest( gpioIdx );
                bool ownGen = theirs > 0.0f && ( gpioPwmOnPio( gpioIdx ) ||
                                                 gpioPwmPioFind( gpioIdx, false ) );
                int gen = ownGen ? PWM_GEN_PIO : PWM_GEN_SLICE;
                float pinned = ( theirs > 0.0f && !ownGen ) ? theirs : 0.0f;
                uint32_t clkHz = clock_get_hz( clk_sys );
                float shown = gpioPwmRealFrequency( gpioIdx );
                float next = value;
                for ( int i = 0; i < detents * dir; i++ ) {
                    unsigned long now = millis( );
                    freqGear = pwmFreqNextGear( freqGear, dir == freqLastDir,
                                                now - freqLastStepMs );
                    freqLastDir = dir;
                    freqLastStepMs = now;
                    float step = pwmFreqStepFrom( shown, dir, freqGear, clkHz, gen, pinned );
                    if ( step <= 0.0f ) {
                        break; // nowhere further
                    }
                    next = step;
                    shown = pwmFreqActual( next, clkHz, gen );
                }
                if ( next != value && gpioPwmApplyFrequency( gpioIdx, next ) ) {
                    value = gpioPWMFrequency[ gpioIdx ]; // read back what landed
                    gpioFormatFrequency( gpioIdx, value, valueText, sizeof( valueText ) );
                    bcdDrawFrame( frameLabel, valueText );
                } else if ( next != value || ( pinned > 0.0f && dir > 0 ) ) {
                    // Refused for want of a state machine (setupPWM printed
                    // why), or pushed past the partner's frequency with none
                    // to go further on.
                    gpioPwmNoPioNotice( gpioIdx, next == value );
                    lastEncoderPosition = encoderPosition;
                    freqGear = 0;
                    bcdDrawFrame( frameLabel, valueText );
                }
            }
        } else if ( encoderDelta != 0 ) {
            lastEncoderPosition = currentEncoderPosition;
            encoderAccumulator += accelerator.getAcceleratedDelta( encoderDelta );
            int steps = (int)encoderAccumulator;
            if ( steps != 0 ) {
                encoderAccumulator -= steps;
                value += 0.01f * (float)steps;
                if ( value < 0.0f ) {
                    value = 0.0f;
                }
                if ( value > 1.0f ) {
                    value = 1.0f;
                }
                setPWMDutyCycle( gpioIdx + 1, value ); // routes slow/fast itself
                snprintf( valueText, sizeof( valueText ), "%d%%",
                          (int)( value * 100.0f + 0.5f ) );
                bcdDrawFrame( frameLabel, valueText );
            }
        }
    }

    return -1; // unreachable
}

// PWM sub-editor (gpioDef idx 0-7 only - the PWM functions validate
// gpio_pin 1-8). Stage 0: encoder toggles the pending on/off, click
// confirms - off->on runs setupPWM() with the last frequency set from the
// board and the stored duty (it delegates to slow PWM itself below 10 Hz),
// on->off runs stopPWM() (which routes to stopSlowPWM() when
// gpioSlowPWMEnabled is set) and returns. Confirming ON opens stage 1: a
// Freq/Duty picker whose entries drop into the live adjust above - or, for
// Freq with [clickwheel] pwm_freq_entry = digits, the digit entry. The
// picker paints as a choice ("< Freq  10.0 >", gpioChoiceDrawFrame) and the
// adjust as a big value, so it is plain which of the two the wheel is
// doing. A number typed on the terminal while the picker is on Freq opens
// Freq with it. Hold backs out one stage.
static int gpioPwmEditor( int gpioIdx ) {
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;

    EncoderAccelerator accelerator = EncoderAccelerator::Slow( );
    long lastEncoderPosition = encoderPosition;
    float encoderAccumulator = 0.0f;

    bool liveOn = gpioPWMEnabled[ gpioIdx ] || gpioSlowPWMEnabled[ gpioIdx ];
    bool pending = liveOn;

    int stage = 0;  // 0 = on/off toggle, 1 = Freq/Duty picker
    int cursor = 0; // stage 1: 0 = Freq, 1 = Duty

    bool probeConfirmArmed = false;
    bool probeCancelArmed = false;
    // HELD is a re-stamped LEVEL: the hold that cancels the Freq/Duty leaf
    // is still down on the next pass here and would back the picker out
    // too. Disarmed after the leaf returns, re-armed once the button reads
    // IDLE (released).
    bool holdArmed = true;

    char valueText[ 16 ];

    auto drawStage = [ & ]( ) {
        char frameLabel[ 20 ];
        if ( stage == 0 ) {
            gpioEditorFrameLabel( gpioIdx, "PWM", frameLabel,
                                  sizeof( frameLabel ) );
            bcdDrawFrame( frameLabel, pending ? "on" : "off" );
        } else {
            gpioEditorFrameLabel( gpioIdx, "PWM", frameLabel,
                                  sizeof( frameLabel ) );
            if ( cursor == 0 ) {
                gpioFormatFrequency( gpioIdx, gpioPWMFrequency[ gpioIdx ], valueText,
                                     sizeof( valueText ) );
            } else {
                snprintf( valueText, sizeof( valueText ), "%d%%",
                          (int)( gpioPWMDutyCycle[ gpioIdx ] * 100.0f + 0.5f ) );
            }
            gpioChoiceDrawFrame( frameLabel, cursor == 0 ? "Freq" : "Duty",
                                 valueText );
        }
    };
    drawStage( );

    while ( true ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        probing.justReadProbe( true );

        int probeState = probeButton.getButtonState( );
        if ( !probeConfirmArmed && probeState != 2 ) {
            probeConfirmArmed = true;
        }
        if ( !probeCancelArmed && probeState != 1 ) {
            probeCancelArmed = true;
        }
        // Re-arm on the PHYSICAL button, not the consumed enum: core 1
        // re-stamps HELD every ~500us while the button is down, so arming on a
        // stale IDLE lets the hold that cancelled the child immediately close
        // this level too.
        if ( !holdArmed && !isEncoderButtonPhysicallyPressed( ) &&
             encoderButtonState != HELD && encoderButtonState != MEDIUM_HELD &&
             encoderButtonState != LONG_HELD ) {
            holdArmed = true;
        }

        // A number typed while the picker sits on Freq is a frequency: open
        // Freq and let it read the line (the byte stays in the port for it).
        // On Duty a number is just another key - "25" there must not turn
        // into 25 Hz.
        bool typedOpensFreq = false;
        if ( Serial.available( ) > 0 ) {
            int next = Serial.peek( );
            if ( stage == 1 && cursor == 0 &&
                 ( ( next >= '0' && next <= '9' ) || next == '.' ) ) {
                typedOpensFreq = true;
            } else {
                Serial.read( );
                return -2;
            }
        }

        // Hold cancels this editor (-1 from either stage): the carousel
        // treats -1 and 0 identically as stay-in-place, and the click-menu
        // launchers unwind on -1 - so hold means the same thing here as in
        // Dir/Pulls/BCD instead of stranding the user one level up. (The
        // stage-1 hold used to return 0, which the launchers read as
        // "value applied, stay".)
        if ( ( holdArmed && encoderButtonState == HELD ) ||
             ( probeCancelArmed && probeState == 1 ) ) {
            encoderButtonState = IDLE;
            return -1;
        }

        if ( typedOpensFreq ||
             ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeConfirmArmed && probeState == 2 ) ) {
            encoderButtonState = IDLE;
            lastButtonEncoderState = IDLE;
            probeConfirmArmed = false; // a NEW press for the next level
            probeCancelArmed = false;
            if ( stage == 0 ) {
                if ( pending != liveOn ) {
                    if ( pending ) {
                        // The pin's own frequency if it has had one, else the
                        // last one confirmed on the board (10 Hz until there
                        // is one), and the stored duty, with the fallback the
                        // set functions use when the slot carries garbage.
                        // setupPWM picks the generator: a partner already on
                        // the pair's slice at another frequency is not
                        // retuned, this pin gets a state machine.
                        float freq = ( ( s_gpioPwmFreqSet >> gpioIdx ) & 1 )
                                         ? gpioPWMFrequency[ gpioIdx ]
                                         : s_gpioPwmLastFreq;
                        float duty = globalState.config.gpioPwmDutyCycle[ gpioIdx ];
                        if ( duty < 0.0f || duty > 1.0f ) {
                            duty = 0.5f;
                        }
                        const uint16_t freqSetBefore = s_gpioPwmFreqSet;
                        if ( setupPWM( gpioIdx + 1, freq, duty ) != 0 ) {
                            // No state machine free (setupPWM printed why).
                            // The slice can always give it the partner's
                            // frequency, so PWM still comes on - there - and
                            // the panel says what happened.
                            float theirs = gpioPwmPartnerRequest( gpioIdx );
                            if ( theirs > 0.0f ) {
                                setupPWM( gpioIdx + 1, theirs, duty );
                            }
                            gpioPwmNoPioNotice( gpioIdx, false );
                        }
                        s_gpioPwmFreqSet = freqSetBefore; // starting is not choosing
                    } else {
                        stopPWM( gpioIdx + 1 ); // routes to stopSlowPWM if slow
                    }
                    // Read the truth back rather than assuming the apply
                    // stuck (setupPWM can refuse).
                    liveOn = gpioPWMEnabled[ gpioIdx ] ||
                             gpioSlowPWMEnabled[ gpioIdx ];
                    pending = liveOn;
                }
                if ( !liveOn ) {
                    return 0; // off: nothing more to edit
                }
                stage = 1; // on: offer Freq / Duty
            } else {
                int r = ( cursor == 0 &&
                          jumperlessConfig.clickwheel.pwm_freq_entry == 1 )
                            ? gpioPwmFreqDigits( gpioIdx )
                            : gpioPwmParamAdjust( gpioIdx, cursor == 0 );
                if ( r == -2 ) {
                    return -2; // serial byte propagates all the way out
                }
                // Back in the picker: the leaf consumed presses and detents;
                // the hold that may have cancelled it is still a live level.
                encoderButtonState = IDLE;
                lastButtonEncoderState = IDLE;
                holdArmed = false;
            }
            accelerator.reset( );
            encoderAccumulator = 0.0f;
            lastEncoderPosition = encoderPosition;
            drawStage( );
            continue;
        }

        long currentEncoderPosition = encoderPosition;
        long encoderDelta = -( currentEncoderPosition - lastEncoderPosition );
        if ( encoderDelta != 0 ) {
            lastEncoderPosition = currentEncoderPosition;
            encoderAccumulator += accelerator.getAcceleratedDelta( encoderDelta );
            int steps = (int)encoderAccumulator;
            if ( steps != 0 ) {
                encoderAccumulator -= steps;
                if ( stage == 0 ) {
                    pending = !pending; // two options: any detent batch flips
                } else {
                    cursor = 1 - cursor; // Freq <-> Duty
                }
                drawStage( );
            }
        }
    }

    return -1; // unreachable
}

int gpioOptionsCarousel( int gpioIdx ) {
    if ( gpioIdx < 0 || gpioIdx > 9 ) {
        return -1;
    }
    if ( routableGpioAbsent( ) ) {
        return -1;
    }

    // CRITICAL: reset button state so nothing in flight can instantly
    // confirm (VoltageAdjuster::adjust idiom).
    Menus::getInstance( ).inClickMenu = 1;
    g_gpioUiShowsCircuit = true;
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;

    int lastDivider = rotaryDivider;
    rotaryDivider = 3;

    EncoderAccelerator accelerator = EncoderAccelerator::Slow( );
    long lastEncoderPosition = encoderPosition;
    float encoderAccumulator = 0.0f;

    // Items, built up front. PWM is skipped for the UART pins (idx 8/9) -
    // setupPWM/stopPWM validate gpio_pin 1-8 only.
    int items[ 4 ];
    int itemCount = 0;
    items[ itemCount++ ] = GPIO_ITEM_DIRECTION;
    if ( gpioIdx <= 7 ) {
        items[ itemCount++ ] = GPIO_ITEM_PWM;
    }
    items[ itemCount++ ] = GPIO_ITEM_PULLS;
    items[ itemCount++ ] = GPIO_ITEM_BCD;
    int cursor = 0;

    // Level-triggered exits DISARM whenever a sub-editor returns - the
    // hold/remove that cancelled the child is still a live level up here.
    // The probe pair also STARTS disarmed and arms on the first pass that
    // reads the button up: the probe's Remove opens this carousel from the
    // "options?" card (Probing::handleProbeButtonActions), and that press is
    // still down when the loop starts - armed, it closed what it had just
    // opened. The wheel's hold starts armed: its entry is a finished click.
    bool holdExitArmed = true;
    bool probeCancelArmed = false;
    bool probeConfirmArmed = false;

    // The BCD row shows the LIVE pins (gpioCarouselItemState reads
    // bcdReadValue()), so it must repaint when something else moves them -
    // MicroPython, another surface - not just on cursor motion. Same ~10 Hz
    // poll as bcdAdjust's live branch; drawFrame records what the BCD row
    // last showed so the poll only repaints on a real change.
    unsigned long lastLivePoll = millis( );
    int lastBcdLive = -1;
    auto drawFrame = [ & ]( ) {
        gpioCarouselDrawFrame( gpioIdx, items[ cursor ] );
        lastBcdLive = ( globalState.config.bcdPins == 0 ) ? -1
                                                          : bcdReadValue( );
    };

    drawFrame( );

    while ( true ) {
        rotaryEncoderStuff( );
        jOS.serviceInner( );
        // Discard the pad reading but keep the call: it services the probe
        // state machine the raw getButtonState() comparisons below need.
        probing.justReadProbe( true );

        if ( items[ cursor ] == GPIO_ITEM_BCD &&
             millis( ) - lastLivePoll > 100 ) {
            lastLivePoll = millis( );
            int live = ( globalState.config.bcdPins == 0 ) ? -1
                                                           : bcdReadValue( );
            if ( live != lastBcdLive ) {
                drawFrame( );
            }
        }

        int probeState = probeButton.getButtonState( );
        if ( !probeConfirmArmed && probeState != 2 ) {
            probeConfirmArmed = true;
        }
        if ( !probeCancelArmed && probeState != 1 ) {
            probeCancelArmed = true;
        }
        // Re-arm on the PHYSICAL button, not the consumed enum: core 1
        // re-stamps HELD every ~500us while the button is down, so arming on a
        // stale IDLE lets the hold that cancelled the child immediately close
        // this level too.
        if ( !holdExitArmed && !isEncoderButtonPhysicallyPressed( ) &&
             encoderButtonState != HELD && encoderButtonState != MEDIUM_HELD &&
             encoderButtonState != LONG_HELD ) {
            holdExitArmed = true;
        }

        // Exit: hold / raw probe 1 / serial byte (raw pre-swap codes, copied
        // verbatim from VoltageAdjuster::adjust - never invent a swap).
        bool serialExit = ( Serial.available( ) > 0 );
        if ( serialExit ) {
            Serial.read( );
        }
        if ( ( holdExitArmed && encoderButtonState == HELD ) ||
             ( probeCancelArmed && probeState == 1 ) || serialExit ) {
            rotaryDivider = lastDivider;
            encoderButtonState = IDLE;
            requestLedShow( -1 );
            Menus::getInstance( ).inClickMenu = 0;
            g_gpioUiShowsCircuit = false;
            // The modals read the probe button as a LEVEL; the press EVENT the
            // PIO handler latched is still queued and would echo into
            // handleProbeButtonActions as a fresh probe session (gpioAppPicker
            // idiom).
            ProbeButton::getInstance( ).clearButtonState( );
            blockProbeButton = 500;
            blockProbeButtonTimer = millis( );
            return 0;
        }

        // Enter the focused item's sub-editor (click-release / raw probe 2).
        if ( ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeConfirmArmed && probeState == 2 ) ) {
            encoderButtonState = IDLE;
            lastButtonEncoderState = IDLE;

            int r = 0;
            switch ( items[ cursor ] ) {
                case GPIO_ITEM_DIRECTION:
                    r = gpioDirectionEditor( gpioIdx );
                    break;
                case GPIO_ITEM_PWM:
                    r = gpioPwmEditor( gpioIdx );
                    break;
                case GPIO_ITEM_PULLS:
                    r = gpioPullsEditor( gpioIdx );
                    break;
                case GPIO_ITEM_BCD:
                    // Straight into live counting - no range pick first.
                    // With no range configured bcdAdjust() defaults to all
                    // routed pins (THIS pin outward when nothing is routed).
                    r = bcdAdjust( gpioIdx );
                    if ( r >= 0 ) {
                        r = 0; // bcdAdjust returns the counted value
                    }
                    break;
                default:
                    break;
            }

            if ( r == -2 ) {
                // Serial byte inside a sub-editor: full exit, same teardown
                // as the carousel's own exit paths.
                rotaryDivider = lastDivider;
                encoderButtonState = IDLE;
                requestLedShow( -1 );
                Menus::getInstance( ).inClickMenu = 0;
                g_gpioUiShowsCircuit = false;
                return 0;
            }

            // Back at the stay-in-place level: re-assert EVERY modal
            // invariant (the BCD modals restored their caller's divider and
            // cleared inClickMenu on the way out), resync the encoder (a
            // stale delta would jump items), and disarm the level-triggered
            // exits until their levels read clear - the hold or probe-remove
            // that cancelled the child must not cascade up.
            Menus::getInstance( ).inClickMenu = 1;
            g_gpioUiShowsCircuit = true;
            encoderButtonState = IDLE;
            lastButtonEncoderState = IDLE;
            rotaryDivider = 3;
            holdExitArmed = false;
            probeCancelArmed = false;
            probeConfirmArmed = false;
            ProbeButton::getInstance( ).clearButtonState( ); // the press that ended the child stays consumed
            accelerator.reset( );
            encoderAccumulator = 0.0f;
            lastEncoderPosition = encoderPosition;
            drawFrame( );
            continue;
        }

        long currentEncoderPosition = encoderPosition;
        long encoderDelta = -( currentEncoderPosition - lastEncoderPosition );
        if ( encoderDelta != 0 ) {
            lastEncoderPosition = currentEncoderPosition;
            encoderAccumulator += accelerator.getAcceleratedDelta( encoderDelta );
            int steps = (int)encoderAccumulator;
            if ( steps != 0 ) {
                encoderAccumulator -= steps;
                cursor = ( ( cursor + steps ) % itemCount + itemCount ) % itemCount;
                drawFrame( );
            }
        }
    }

    // Should never reach here (VoltageAdjuster tail)
    rotaryDivider = lastDivider;
    Menus::getInstance( ).inClickMenu = 0;
    g_gpioUiShowsCircuit = false;
    return 0;
}

// ============================================================================
// Click-menu apps (Phase 4, CodeDocs/GPIO_plan.md). Two parts-style
// stay-in-menu launchers, name-dispatched by runApp() from the menuTree.h
// "GPIO" children. The picker below is a clone of PartsApp.cpp's
// partsPicker - that one reads PartsApp's file-static s_led/s_title/s_desc
// arrays, so it can't take a caller-supplied list; this one does, plus a
// selectable[] flag for pins something owns (the cursor lands on them so the
// OWNER is named on the line - the plan's "greyed with the owner named",
// now carried entirely by the title text - but a click refuses and stays).
//
// Unlike partsPicker these render on the OLED + serial ONLY. Nothing in the
// GPIO/BCD UI paints the LED matrix, so the breadboard keeps showing the
// circuit.
// ============================================================================

// One picker frame (the partsDrawItem layout minus its LED half): title +
// desc on the OLED, title overwriting one serial line. The LED matrix is
// deliberately left alone so the breadboard keeps showing the circuit - a
// pin something owns is already named on its title line, which is what the
// dim "greyed" LED shade used to say.
static void gpioAppDrawItem( const char* header, const char* title,
                             const char* desc ) {
    if ( oled.oledConnected ) {
        char text[ 96 ];
        snprintf( text, sizeof( text ), "%s\n%s", title, desc ? desc : "" );
        oled.resetMultiLineSmallText( );
        oled.showMultiLineSmallText( text );
    }

    Serial.print( "\r  " );
    Serial.print( header );
    Serial.print( ": " );
    Serial.print( title );
    Serial.print( "                    \r" );
    Serial.flush( );
}

// The Phase 2 sub-editors return -1 on HELD immediately (their caller, the
// carousel, disarms instead of waiting), and the BCD modals' cancel paths do
// the same - so the hold that cancelled a child is still a live, re-stamped
// level when control lands back in a picker loop. Wait it out (the
// partsPicker/partsTapForRow discipline) so it can't cascade another level.
static void gpioAppWaitOutHold( void ) {
    // Wait on the PHYSICAL button, not just the consumed enum. Core 1
    // re-stamps HELD every ~500us while the button is down, so a wait that
    // only watches the enum can return inside a stale-IDLE window and let the
    // parent level immediately re-observe the same hold - backing the user out
    // one extra level (Set Pins landing on the pin list instead of the pin's
    // options, or the BCD app closing outright).
    while ( isEncoderButtonPhysicallyPressed( ) || encoderButtonState == HELD ||
            encoderButtonState == MEDIUM_HELD ||
            encoderButtonState == LONG_HELD ) {
        jOS.serviceInner( );
        rotaryEncoderButtonStuff( );
        delayMicroseconds( 1000 );
    }
    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;
    encoderDirectionState = NONE;
}

// Encoder picker over caller-supplied lines (the partsPicker contract):
// returns the chosen index, -1 on HELD (back one level), -2 on a serial byte
// (exit the app - a byte left unconsumed would land on the single-char
// handler). selectable == nullptr means everything is; a click on a
// non-selectable row is refused and the picker stays. Renders on the OLED +
// serial only - no LED matrix, so the circuit stays visible.
static int gpioAppPicker( const char* levelTag, const char* header, int count,
                          int startIdx, const char* const* titles,
                          const char* const* descs,
                          const uint8_t* selectable ) {
    if ( count <= 0 ) {
        return -1;
    }
    int idx = ( startIdx >= 0 && startIdx < count ) ? startIdx : 0;
    bool needsDraw = true;

    encoderButtonState = IDLE;
    lastButtonEncoderState = IDLE;
    encoderDirectionState = NONE;

    // Probe confirm/cancel, the sub-editor idiom (gpioDirectionEditor): the
    // buttons that just confirmed a Dir edit must not go silently inert one
    // screen up. getButtonState() is a LEVEL - arm each code only once the
    // button reads clear, so the press that ENTERED this picker can't
    // instantly select or back out.
    bool probeConfirmArmed = false;
    bool probeCancelArmed = false;

    Serial.print( "\r\nGPIOPICK level=" );
    Serial.print( levelTag );
    Serial.print( " n=" );
    Serial.println( count );
    Serial.flush( );

    while ( true ) {
        if ( needsDraw ) {
            gpioAppDrawItem( header, titles[ idx ],
                             descs ? descs[ idx ] : nullptr );
            needsDraw = false;
        }

        jOS.serviceInner( );
        rotaryEncoderButtonStuff( );
        // Discard the pad reading but keep the call: it services the probe
        // state machine the raw getButtonState() comparisons below need.
        probing.justReadProbe( true );

        int probeState = probeButton.getButtonState( );
        if ( !probeConfirmArmed && probeState != 2 ) {
            probeConfirmArmed = true;
        }
        if ( !probeCancelArmed && probeState != 1 ) {
            probeCancelArmed = true;
        }

        if ( encoderButtonState == HELD ||
             ( probeCancelArmed && probeState == 1 ) ) {
            // Wait out the hold so the release can't echo into the next
            // level (immediate no-op on the probe-remove path).
            gpioAppWaitOutHold( );
            if ( probeState == 1 ) {
                // The remove press ALSO queued a buttonPress EVENT that no
                // modal loop consumes (they read levels) - left alone it
                // echoes into the reopened menu, whose getButtonPress()
                // read backs out of level 0 instantly. Same clear+block
                // idiom as chooseGPIO's success tail - it exists precisely
                // to stop that echo.
                ProbeButton::getInstance( ).clearButtonState( );
                blockProbeButton = 500;
                blockProbeButtonTimer = millis( );
            }
            return -1;
        }
        if ( Serial.available( ) > 0 ) {
            Serial.read( );
            return -2;
        }
        if ( ( encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED ) ||
             ( probeConfirmArmed && probeState == 2 ) ) {
            encoderButtonState = IDLE;
            probeConfirmArmed = false; // a NEW press for the next level
            if ( selectable != nullptr && !selectable[ idx ] ) {
                // The owner is already named on the line - refuse and stay,
                // but the click must visibly BOUNCE on the board too (serial
                // alone said so before): one distinct frame - the owner
                // line, big - held briefly, then the list repaints. Serviced
                // wait, not delay - the probe/encoder state machines keep
                // running.
                Serial.print( "\r\nGPIOPICK refused row=\"" );
                Serial.print( titles[ idx ] );
                Serial.println( "\" reason=\"in use\"" );
                if ( oled.oledConnected ) {
                    oled.clearPrintShow( titles[ idx ], 2, true, true, true );
                    unsigned long bounceStart = millis( );
                    while ( millis( ) - bounceStart < 300 ) {
                        jOS.serviceInner( );
                        rotaryEncoderButtonStuff( );
                        delayMicroseconds( 1000 );
                    }
                }
                needsDraw = true;
                continue;
            }
            return idx;
        }
        if ( encoderDirectionState == UP ) {
            encoderDirectionState = NONE;
            idx = ( idx + 1 ) % count;
            needsDraw = true;
        } else if ( encoderDirectionState == DOWN ) {
            encoderDirectionState = NONE;
            idx = ( idx - 1 + count ) % count;
            needsDraw = true;
        }
        delayMicroseconds( 1000 );
    }
}

// Level-1 line for one gpioDef index: short LED label + live-state title.
// "3  out HIGH", "5  in  pull-up", "Tx  UART", "2  PWM 1.0k" - or, for a
// pin something owns (routableGpioAvailable false, PWM excepted - the
// editors displace PWM through applyPinConfig), the owner: "7  OLED".
static bool gpioSettingsPinEntry( int idx, char* led, size_t ledLen,
                                  char* title, size_t titleLen ) {
    if ( idx == 8 ) {
        snprintf( led, ledLen, "Tx" );
    } else if ( idx == 9 ) {
        snprintf( led, ledLen, "Rx" );
    } else {
        snprintf( led, ledLen, "%d", idx + 1 );
    }

    const char* owner = nullptr;
    if ( !routableGpioAvailable( idx, &owner ) &&
         !( owner != nullptr && strcmp( owner, "PWM" ) == 0 ) ) {
        snprintf( title, titleLen, "%s  %s", led,
                  owner != nullptr ? owner : "in use" );
        return false; // greyed: shown with the owner named, not selectable
    }

    if ( idx <= 7 && ( gpioPWMEnabled[ idx ] || gpioSlowPWMEnabled[ idx ] ) ) {
        char freqText[ 12 ];
        gpioFormatFrequency( idx, gpioPWMFrequency[ idx ], freqText,
                             sizeof( freqText ) );
        snprintf( title, titleLen, "%s  PWM %s", led, freqText );
    } else if ( idx >= 8 && routableGpioFunction( idx ) == GPIO_FUNC_UART ) {
        // Untouched UART mux (no traffic since boot, or it would be owned
        // above) - assigning it re-muxes to SIO through applyPinConfig().
        snprintf( title, titleLen, "%s  UART", led );
    } else if ( globalState.config.gpioDirection[ idx ] == 0 ) {
        const char* level = ( gpioState[ idx ] == 1 ) ? "HIGH"
                            : ( gpioState[ idx ] == 0 ) ? "LOW"
                                                        : "";
        snprintf( title, titleLen, "%s  out %s", led, level );
    } else {
        static const char* pullLong[ 4 ] = { "pull-down", "pull-up", "float",
                                             "keeper" };
        int pull = globalState.config.gpioPulls[ idx ];
        if ( pull < 0 || pull > 3 ) {
            pull = 2;
        }
        snprintf( title, titleLen, "%s  in  %s", led, pullLong[ pull ] );
    }
    return true;
}

void gpioSettingsLauncher( void ) {
    if ( routableGpioAbsent( ) ) {
        Serial.println( "\r\nGPIO app: no routable GPIO on this board" );
        if ( oled.oledConnected ) {
            oled.clearPrintShow( "no routable\nGPIO", 2, true, true, true );
        }
        delay( 600 );
        return;
    }

    // Own the render mode for the whole session (menus render one item at a
    // time; core 1 suppresses net paint while inClickMenu). RE-assertion:
    // the APPSACTION arm zeroed it via exitMenuModeForAction() before
    // runApp. runPicker's save/restore discipline for the divider.
    Menus::getInstance( ).inClickMenu = 1;
    g_gpioUiShowsCircuit = true;
    int lastDivider = rotaryDivider;
    rotaryDivider = 8;
    // Exit paths that queued a menu reopen skip the teardown's logo: the
    // reopened menu paints "GPIO" one loop pass later, and the jogo flash
    // in the gap read as "exited everything" a beat before the menu
    // appeared. Serial-byte exits (no reopen) keep it.
    bool reopening = false;

    {
        // Entry line buffers - one modal at a time, so statics keep them off
        // the stack (the partsApp s_* precedent).
        static char pinLed[ 10 ][ 4 ];
        static char pinTitle[ 10 ][ 24 ];
        const char* titles[ 10 ];
        const char* descs[ 10 ];
        uint8_t selectable[ 10 ];

        int pinCursor = 0;
        while ( true ) {
            // Rebuilt every pass - the lines show LIVE state and an edit
            // just changed it. (pinLed is scratch for the short name the
            // title line opens with; nothing paints it on its own anymore.)
            for ( int i = 0; i < 10; i++ ) {
                selectable[ i ] = gpioSettingsPinEntry(
                                      i, pinLed[ i ], sizeof( pinLed[ i ] ),
                                      pinTitle[ i ], sizeof( pinTitle[ i ] ) )
                                      ? 1
                                      : 0;
                titles[ i ] = pinTitle[ i ];
                descs[ i ] = selectable[ i ] ? "click = options" : "in use";
            }

            int pick = gpioAppPicker( "pin", "GPIO", 10, pinCursor,
                                      titles, descs, selectable );
            if ( pick == -1 ) {
                // Hold = unwind the WHOLE app and reopen the top-level
                // click menu on its GPIO row (Kevin: "bring us out of the
                // gpio menus all the way to the top level clickwheel menu
                // with GPIO highlighted"). Wait out the live hold first:
                // the menu's own hold-to-back at level 0 is an instant
                // exit, so a still-down button would close the reopened
                // menu on its first pass. (The picker already waited -
                // belt+braces for uniformity with the editor sites below.)
                gpioAppWaitOutHold( );
                Menus::getInstance( ).requestReopenAtTopLevel( "GPIO" );
                reopening = true;
                goto done;
            }
            if ( pick == -2 ) {
                goto done; // serial byte = exit the app, NO reopen
            }
            pinCursor = pick;
            int gpioIdx = pick; // the list is all 10 pins in gpioDef order

            char pinHeader[ 16 ];
            bcdPinLabel( gpioIdx, pinHeader, sizeof( pinHeader ) );

            // Level 2 - per-pin options, the carousel's item set (PWM absent
            // for Tx/Rx - setupPWM/stopPWM validate gpio_pin 1-8 only).
            int optItems[ 4 ];
            int nOpts = 0;
            optItems[ nOpts++ ] = GPIO_ITEM_DIRECTION;
            optItems[ nOpts++ ] = GPIO_ITEM_PULLS;
            if ( gpioIdx <= 7 ) {
                optItems[ nOpts++ ] = GPIO_ITEM_PWM;
            }
            optItems[ nOpts++ ] = GPIO_ITEM_BCD;

            static const char* optLed[ 4 ] = { "Dir", "PWM", "Pull", "BCD" };
            static const char* optDesc[ 4 ] = { "input / output",
                                                "freq / duty",
                                                "up down none keep",
                                                "counter" };
            static char optTitle[ 4 ][ 24 ];
            const char* oTitles[ 4 ];
            const char* oDescs[ 4 ];

            int optCursor = 0;
            while ( true ) {
                // Live state on every line, rebuilt after each edit.
                for ( int i = 0; i < nOpts; i++ ) {
                    int item = optItems[ i ];
                    char stateText[ 16 ];
                    gpioCarouselItemState( gpioIdx, item, stateText,
                                           sizeof( stateText ) );
                    snprintf( optTitle[ i ], sizeof( optTitle[ i ] ),
                              "%s  %s", optLed[ item ], stateText );
                    oTitles[ i ] = optTitle[ i ];
                    oDescs[ i ] = optDesc[ item ];
                }

                int o = gpioAppPicker( "opt", pinHeader, nOpts, optCursor,
                                       oTitles, oDescs, nullptr );
                if ( o == -1 ) {
                    // Hold = full unwind + menu reopen on the GPIO row -
                    // back-one-level is gone by design.
                    gpioAppWaitOutHold( );
                    Menus::getInstance( ).requestReopenAtTopLevel( "GPIO" );
                    reopening = true;
                    goto done;
                }
                if ( o == -2 ) {
                    goto done;
                }
                optCursor = o;

                // The Phase 2 sub-editors were tuned under the carousel's
                // divider 3 (raw encoderPosition deltas); the BCD modals
                // set their own and restore what they find.
                int r = 0;
                switch ( optItems[ o ] ) {
                    case GPIO_ITEM_DIRECTION:
                        rotaryDivider = 3;
                        r = gpioDirectionEditor( gpioIdx );
                        break;
                    case GPIO_ITEM_PULLS:
                        rotaryDivider = 3;
                        r = gpioPullsEditor( gpioIdx );
                        break;
                    case GPIO_ITEM_PWM:
                        rotaryDivider = 3;
                        r = gpioPwmEditor( gpioIdx );
                        break;
                    case GPIO_ITEM_BCD:
                        // Straight into live counting - no range pick first;
                        // with no range configured bcdAdjust() defaults to
                        // all routed pins (THIS pin outward when nothing is
                        // routed).
                        r = bcdAdjust( gpioIdx );
                        if ( r >= 0 ) {
                            r = 0; // bcdAdjust returns the counted value
                        }
                        break;
                    default:
                        break;
                }
                if ( r == -2 ) {
                    goto done; // serial byte inside an editor = exit the app
                }
                if ( r == -1 ) {
                    // Hold/probe-remove cancelled the editor: full unwind +
                    // menu reopen. The editors return -1 with the hold
                    // still physically down - wait it out before handing
                    // the encoder to the reopened menu. The probe-remove
                    // press EVENT is still queued (editors read levels):
                    // consume it or the reopened menu backs out instantly.
                    ProbeButton::getInstance( ).clearButtonState( );
                    blockProbeButton = 500;
                    blockProbeButtonTimer = millis( );
                    gpioAppWaitOutHold( );
                    Menus::getInstance( ).requestReopenAtTopLevel( "GPIO" );
                    reopening = true;
                    goto done;
                }
                // A value applied: return to LEVEL 2 - the stay-in-menu
                // behavior. Re-assert what the children may have cleared
                // (the BCD modals zero inClickMenu and restore the divider
                // on their way out) and wait out a live hold so it can't
                // cascade this level too.
                Menus::getInstance( ).inClickMenu = 1;
                g_gpioUiShowsCircuit = true;
                rotaryDivider = 8;
                gpioAppWaitOutHold( );
            }

            // (Unreachable: the option loop above only leaves via goto done
            // - hold no longer backs out to the pin list.)
        }
    }

done:
    // The parts teardown minus partLabels.clearTransients() (parts-specific)
    // and minus the buffer clear - this app never painted the matrix, so the
    // -1 (clear + netlist) is the whole hand-back.
    // The menu path runs refreshConnections(-1, 0) after runApp returns.
    Menus::getInstance( ).inClickMenu = 0;
    g_gpioUiShowsCircuit = false;
    rotaryDivider = lastDivider;
    requestLedShow( -1 );
    Serial.println( );
    if ( !reopening ) {
        oled.showJogo32h( ); // reopen paths go straight to the menu paint
    }
}

void bcdMenuLauncher( void ) {
    if ( routableGpioAbsent( ) ) {
        Serial.println( "\r\nBCD app: no routable GPIO on this board" );
        if ( oled.oledConnected ) {
            oled.clearPrintShow( "no routable\nGPIO", 2, true, true, true );
        }
        delay( 600 );
        return;
    }

    Menus::getInstance( ).inClickMenu = 1; // re-assert (see gpioSettingsLauncher)
    g_gpioUiShowsCircuit = true;
    int lastDivider = rotaryDivider;
    rotaryDivider = 8;
    bool reopening = false; // see gpioSettingsLauncher - skip the exit logo

    {
        // Two items now: the decimal/BCD-nibble mode is gone - the counter is
        // always plain binary and always reads out in hex ("just 0-F").
        static char itemTitle[ 2 ][ 32 ];
        static const char* itemDesc[ 2 ] = { "turn to count",
                                             "start + width" };
        const char* titles[ 2 ];
        const char* descs[ 2 ];

        int cursor = 0;
        while ( true ) {
            // Live state per line, rebuilt every pass.
            if ( globalState.config.bcdPins == 0 ) {
                snprintf( itemTitle[ 0 ], sizeof( itemTitle[ 0 ] ),
                          "Count  no range" );
                snprintf( itemTitle[ 1 ], sizeof( itemTitle[ 1 ] ),
                          "Range  off" );
            } else {
                // The LIVE pins in hex, not the stored field.
                char valueText[ 16 ];
                bcdFormatValue( bcdReadValue( ), valueText,
                                sizeof( valueText ) );
                snprintf( itemTitle[ 0 ], sizeof( itemTitle[ 0 ] ),
                          "Count  %s", valueText );
                // Compact mask text: contiguous -> "1-4", sparse -> "1,3,T".
                char maskText[ 20 ];
                bcdFormatMask( globalState.config.bcdPins, maskText,
                               sizeof( maskText ) );
                snprintf( itemTitle[ 1 ], sizeof( itemTitle[ 1 ] ),
                          "Range  %s", maskText );
            }
            for ( int i = 0; i < 2; i++ ) {
                titles[ i ] = itemTitle[ i ];
                descs[ i ] = itemDesc[ i ];
            }

            int pick = gpioAppPicker( "bcd", "BCD", 2, cursor, titles,
                                      descs, nullptr );
            if ( pick == -1 ) {
                // Hold = unwind + reopen the top-level menu on the GPIO row
                // (see gpioSettingsLauncher - same gesture, same landing).
                gpioAppWaitOutHold( );
                Menus::getInstance( ).requestReopenAtTopLevel( "GPIO" );
                reopening = true;
                goto done;
            }
            if ( pick == -2 ) {
                break; // serial byte = exit, NO reopen
            }
            cursor = pick;

            int r;
            if ( pick == 0 ) {
                // Count: straight into the live modal. No highlighted pin
                // here; with no range configured bcdAdjust() defaults to
                // every routed claimable pin (lowest claimable run when
                // nothing is routed).
                r = bcdAdjust( -1 );
                if ( r >= 0 ) {
                    r = 0; // bcdAdjust returns the counted value
                }
            } else {
                r = bcdRangeSetup( );
            }
            if ( r == -2 ) {
                goto done; // serial byte = exit the whole app, NO reopen
            }
            if ( r == -1 ) {
                // Hold/probe-remove inside the modal: full unwind + menu
                // reopen. The modals return -1 with the hold still down -
                // wait it out first, and consume the queued press event.
                ProbeButton::getInstance( ).clearButtonState( );
                blockProbeButton = 500;
                blockProbeButtonTimer = millis( );
                gpioAppWaitOutHold( );
                Menus::getInstance( ).requestReopenAtTopLevel( "GPIO" );
                reopening = true;
                goto done;
            }

            // Back at the Count/Range level (stay in menu) - including a
            // -3 refusal (no free pins): the user never asked to leave, so
            // the refusal reads in place instead of teleporting them to the
            // top-level menu. Re-assert what the modals cleared, wait out a
            // live hold.
            Menus::getInstance( ).inClickMenu = 1;
            g_gpioUiShowsCircuit = true;
            rotaryDivider = 8;
            gpioAppWaitOutHold( );
        }
    }

done:
    // Same teardown contract as gpioSettingsLauncher (no buffer clear - this
    // app never painted the matrix).
    Menus::getInstance( ).inClickMenu = 0;
    g_gpioUiShowsCircuit = false;
    rotaryDivider = lastDivider;
    requestLedShow( -1 );
    Serial.println( );
    if ( !reopening ) {
        oled.showJogo32h( ); // reopen paths go straight to the menu paint
    }
}
