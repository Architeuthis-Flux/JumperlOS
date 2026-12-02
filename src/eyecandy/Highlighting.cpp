#include "Highlighting.h"
#include "Adafruit_USBD_CDC.h"
#include "AsyncPassthrough.h"
#include "JumperlOS.h"
#include "Graphics.h"
#include "JumperlessDefines.h"
#include "LEDs.h"
#include "MatrixState.h"
#include "States.h"
#include "NetManager.h"
#include "NetVoltageScan.h"
#include "NetsToChipConnections.h"
#include "Peripherals.h"
#include "ArduinoStuff.h"
#include "Probing.h"
#include "MeasureMode.h"  // For MEASUREMODE_TAKES_PRECEDENCE macro
#include "RotaryEncoder.h"
#include "config.h"
#include "hardware/i2c.h"
#include "hardware/structs/io_bank0.h"
#include "oled.h"
#include "PersistentStuff.h"
#include "Commands.h"
#include "FileParsing.h"
#include "Undo.h"
#include "Menus.h"
#include "ReadingDisplay.h"
#include "PwmFreqStep.h"     // pwmFreqFormat - the PWM card reads like the editor
#include "RoutableGpio.h"    // gpioPWMEnabled / gpioSlowPWMEnabled (the PWM card)
#include "StatsPages.h"      // the scroll's status stops between the last row and the first
#include "PartLabels.h"      // partLabels - the part-highlight overlay channel
#include "PartsApp.h"        // partsShowPartCard - the scroll's part card
#include "PartPlacement.h"   // partPinNode - semantic labels for part-pin nets
#include <Arduino.h>
#include <cmath>

// ---------------------------------------------------------------------------
// Semantic readout names (Kevin's ruling, 2026-08-25: show meaning, not
// numbers). A placed part's pin on the net wins ("SSD1306 SDA"); else a GPIO
// whose RP2350 FUNCSEL really is I2C reports its bus role straight from the
// pin function register (even GPIO = SDA, odd = SCL - the silicon's fixed
// map). Returns false when neither applies - the caller keeps its numeric
// name. userGpioIdx is the gpioDef index (-1 when not a GPIO readout).
// (netHasNode is PartLabels' netContainsNode shape - that one is file-local.)
static bool netHasNode(int netNum, int node) {
    if (netNum <= 0 || netNum >= MAX_NETS) return false;
    if (globalState.connections.nets[netNum].number != netNum) return false;
    for (int n = 0; n < MAX_NODES && globalState.connections.nets[netNum].nodes[n] != 0; n++) {
        if (globalState.connections.nets[netNum].nodes[n] == node) return true;
    }
    return false;
}
static bool netSemanticName(int netNum, int userGpioIdx, char* out, size_t outLen) {
    // Special-function nets (GND, rails, DACs) keep their authoritative
    // names - probing GND must say GND, not the first placed part's power
    // pin (sweep finding). Same predicate partsReassertNetNames uses.
    if (netNum > 0 && netNum < MAX_NETS &&
        globalState.connections.nets[netNum].number == netNum &&
        globalState.connections.nets[netNum].specialFunction <= 0) {
        for (int i = 0; i < globalState.parts.numParts && i < MAX_PARTS; i++) {
            const PartDefinition& p = globalState.parts.parts[i];
            if (!p.placed) continue;
            for (int j = 0; j < p.numPins && j < MAX_PART_PINS; j++) {
                int node = partPinNode(p, p.pins[j]);
                if (node < 1 || node > 60) continue;
                if (!netHasNode(netNum, node)) continue;
                // Truncate the part NAME, never the pin suffix - in a 16-byte
                // caller buffer "SSD1306_2 SDA" must not lose the "SDA"
                // (sweep finding).
                const char* pinName = p.pins[j].name;
                int pinLen = (int)strlen(pinName);
                int nameBudget = (int)outLen - 1 - pinLen - 1;   // NUL + space
                if (nameBudget < 1) nameBudget = 1;
                snprintf(out, outLen, "%.*s %s", nameBudget, p.name, pinName);
                return true;
            }
        }
    }
    if (userGpioIdx >= 0) {
        int rpPin = gpioDef[userGpioIdx][0];
        if (gpio_get_function((uint)rpPin) == GPIO_FUNC_I2C) {
            snprintf(out, outLen, "GPIO %d %s", userGpioIdx + 1,
                     (rpPin & 1) ? "SCL" : "SDA");
            return true;
        }
    }
    return false;
}

// ============================================================================
// Highlighting Class Implementation
// ============================================================================

// Static member initialization
Highlighting& Highlighting::getInstance() {
    static Highlighting inst;
    return inst;
}

Highlighting::Highlighting() {
    // Initialize colors
    highlightedOriginalColor = {0, 0, 0};
    brightenedOriginalColor = {0, 0, 0};
    warningOriginalColor = {0, 0, 0};
}

/**
 * @brief Main service method for highlighting system
 * 
 * This is called each loop iteration and handles:
 * - Encoder-based net highlighting (CRITICAL - must run every loop for smooth UX)
 * - Probe reading integration
 * - Warning timeouts (rate-limited)
 * - Reading change detection (rate-limited)
 * - Measure mode continuous voltage display (when switch in measure position)
 * 
 * OPTIMIZATION: encoder highlighting runs every loop for instant response,
 * but timeout checks and change detection are rate-limited to reduce overhead.
 */
ServiceStatus Highlighting::service() {
    lastStatus = ServiceStatus::IDLE;
    //return lastStatus;

    // ============================================================================
    // CRITICAL PATH: Button press check - MUST happen before encoder highlighting
    // ============================================================================
    // Check for encoder button press on persistent nodes (rails, DACs) FIRST
    // This prevents encoder movements from changing highlighting before voltage adjustment
    if (encoderButtonState == RELEASED && lastButtonEncoderState == PRESSED) {
        if (handleEncoderButtonPress()) {
            // Button press was handled (voltage adjustment, etc.)
            // CRITICAL: Consume ALL encoder state so nothing else processes it
            encoderButtonState = IDLE;
            lastButtonEncoderState = IDLE;
            encoderDirectionState = NONE;  // Also consume any pending direction changes
            lastStatus = ServiceStatus::BLOCKING;
            return lastStatus;
        }
        // If not handled, button press will be processed by other systems (menus, etc.)
    }
    // ============================================================================
    // CRITICAL PATH: Encoder highlighting - MUST run every loop for smooth UX
    // ============================================================================
    int encoderNetHighlighted = encoderNetHighlight();
    
    // NOTE: Measure mode handling has been moved to the MeasureMode service
    // (see MeasureMode.h/cpp) for cleaner separation of concerns
    
    // ============================================================================
    // MEASURE MODE PRECEDENCE CHECK
    // ============================================================================
    // When switch is in measure mode (position 0) and MeasureMode service is active,
    // skip probe highlighting to avoid display conflicts
#if MEASUREMODE_TAKES_PRECEDENCE
    if (switchPosition == 0 && measureModeService.isMeasurementActive()) {
        // MeasureMode is handling display - skip probe highlighting entirely
        return lastStatus;
    }
#endif
    

    // Get probe reading from Probing service (cheap - cached value)
    int probeReading = probing.getLastProbeReading();
    
    // Handle probe-based highlighting (only if probe is touching something)
    if (probeReading > 0) {
        if (highlightNets(probeReading) > 0) {
            firstConnection = probeReading;
            lastStatus = ServiceStatus::BUSY;
        }
    }
    
    // ============================================================================
    // NON-CRITICAL PATH: Timeout checks and change detection
    // Rate-limit these to 25Hz (every 40ms) - no need to check every loop
    // ============================================================================
    static unsigned long lastPeriodicCheckTime = 0;
    unsigned long now = millis();
    if (now - lastPeriodicCheckTime >= 40) {  // 40ms = 25Hz
        lastPeriodicCheckTime = now;
        
        // Handle warning timeouts
        warnNetTimeout(1);
        
        // Check for reading changes
        checkForReadingChanges();

        // A status stop's page stays live until something else paints
        StatsPages::service();
    }
    
    // Track changes for LED updates
    if (lastHighlightedNet != highlightedNet ||
        lastBrightenedNet != brightenedNet ||
        lastWarningNet != warningNet) {
        lastHighlightedNet = highlightedNet;
        lastBrightenedNet = brightenedNet;
        lastWarningNet = warningNet;
        lastStatus = ServiceStatus::BUSY;
    }
    
    return lastStatus;
}

// Backward compatibility - create references to singleton members
rgbColor& highlightedOriginalColor = Highlighting::getInstance().highlightedOriginalColor;
rgbColor& brightenedOriginalColor = Highlighting::getInstance().brightenedOriginalColor;
rgbColor& warningOriginalColor = Highlighting::getInstance().warningOriginalColor;
int& firstConnection = Highlighting::getInstance().firstConnection;
int& showReadingRow = Highlighting::getInstance().showReadingRow;
int& showReadingNet = Highlighting::getInstance().showReadingNet;
int& highlightedRow = Highlighting::getInstance().highlightedRow;
int& lastNodeHighlighted = Highlighting::getInstance().lastNodeHighlighted;
int& highlightedNet = Highlighting::getInstance().highlightedNet;
int& probeConnectHighlight = Highlighting::getInstance().probeConnectHighlight;
int& brightenedNode = Highlighting::getInstance().brightenedNode;
int& brightenedNet = Highlighting::getInstance().brightenedNet;
int& brightenedRail = Highlighting::getInstance().brightenedRail;
int& brightenedAmount = Highlighting::getInstance().brightenedAmount;
int& brightenedNodeAmount = Highlighting::getInstance().brightenedNodeAmount;
int& brightenedNetAmount = Highlighting::getInstance().brightenedNetAmount;
int& warningRow = Highlighting::getInstance().warningRow;
int& warningNet = Highlighting::getInstance().warningNet;
unsigned long& warningTimeout = Highlighting::getInstance().warningTimeout;
unsigned long& warningTimer = Highlighting::getInstance().warningTimer;
unsigned long& highlightTimer = Highlighting::getInstance().highlightTimer;

// ============================================================================
// Existing Functions (now class methods)
// ============================================================================

// ---------------------------------------------------------------------------
// Live-reading change-detection guards.
//
// Every "print only when it changed" latch used by highlightNets() and
// checkForReadingChanges() lives here instead of in function-local statics, so
// resetReadingState() can force the next paint. The case that needs it: a
// Python script exits with the SAME net still selected and UNCHANGED values -
// with the guards untouched, nothing would ever repaint after the handback.
//
// Reset ONLY from resetReadingState(). Never from clearHighlighting(): that
// runs every command cycle (main loop top + printMenu) and resetting here would
// force a repaint each time. Float sentinels are an impossible reading, not
// 0.0 (a live 0.00 V equalled the old sentinel and skipped the first paint) and
// not NaN (fabs(x - NaN) > t is always false, which would skip forever).
// ---------------------------------------------------------------------------
namespace {
constexpr float kNoReading = -1000.0f;

struct LiveReadingGuards {
    // highlightNets(): I Sense pair
    bool          sensePrintInitialized   = false;
    int           lastSenseNetPrinted     = -1;
    float         lastSenseCurrentPrinted = kNoReading;
    float         lastSenseVoltagePrinted = kNoReading;
    unsigned long lastSenseUpdatePrinted  = 0;
    // highlightNets(): UART live view (append-only diff)
    char   prevTx[64] = {0};
    size_t prevTxLen  = 0;
    char   prevRx[64] = {0};
    size_t prevRxLen  = 0;
    // highlightNets(): plain-net "Net N / row X" reprint guard
    int lastPrintedRowNode = -1;
    // checkForReadingChanges()
    float         prevAdcReading      = kNoReading;
    int           prevGpioInputState  = -1;
    int           prevGpioOutputState = -1;
    float         prevPwmFreq         = kNoReading;   // the PWM card's own latch
    float         prevPwmDuty         = kNoReading;
    float         prevDacVoltage      = kNoReading;
    float         prevRailVoltage     = kNoReading;
    int           lastMeasuredNet     = -1;
    unsigned long lastUpdateTime      = 0;
    char   prevUartTx[64] = {0};
    size_t prevUartTxLen  = 0;
    char   prevUartRx[64] = {0};
    size_t prevUartRxLen  = 0;
    float  prevShownCurrent = kNoReading;
    // checkForReadingChanges(): I Sense pair
    float lastCurrentPrinted = kNoReading;
    float lastVoltagePrinted = kNoReading;
    // checkForReadingChanges(): estimated-current / scan trio
    float lastEstCurrentPrinted = kNoReading;
    int   lastEstNetPrinted     = -1;
    char  lastScanVPrinted[16]  = "";

    void reset( ) { *this = LiveReadingGuards( ); }
};
LiveReadingGuards g_readingGuards;
} // namespace

void Highlighting::clearHighlighting( int updateLEDs) {

    // netColors[highlightedNet] = highlightedOriginalColor;
    // netColors[brightenedNet] = brightenedOriginalColor;
    // netColors[warningNet] = warningOriginalColor;
    // Serial.println("clearHighlighting");
    // Serial.flush();
    for ( int i = 4; i < numberOfRowAnimations; i++ ) {
        rowAnimations[ i ].row = -1;
        rowAnimations[ i ].net = -1;
    }
    probeConnectHighlight = -1;
    highlightedNet = -1;
    brightenedNet = -1;
    warningNet = -1;
    warningRow = -1;
    brightenedRail = -1;
    brightenedNode = -1;
    highlightedRow = -1;

    firstConnection = -1;

    // Re-tapping the same net after the highlight cleared must reprint.
    lastPrintedNet = -1;
    // Whatever is on the panel is no longer ours to dedupe against (a menu,
    // toast or script may paint over it), so force the next reading to draw.
    ReadingDisplay::resetLastShown( );
    // The PARTSEL trace belongs to the selection that just ended: blank it so
    // it can't hover over whatever reading comes next. (Content only - the
    // pin keeps its shape, and the next part stop rewrites the row in place.)
    ReadingDisplay::clearLiveStatusLine( );

    // Reset timers
    highlightTimer = 0;
    warningTimeout = 0;
    warningTimer = 0;
   // leds.clear( );

    // The part-highlight overlay rides the same lifecycle: no highlight, no
    // role-color dots (PartLabels re-shows them the next time something on
    // the part is highlighted or tapped).
    partLabels.clearPartHighlight( );

    // Note: No need to call assignNetColors() here - core 2's showNets() recomputes colors every frame
    // Use negative value to force clearBeforeSend, ensuring old highlights are fully cleared
    if (updateLEDs != 0) {
    requestLedShow( updateLEDs );  // Trigger full clear + LED update on core 2
    }
}

// Drop the latches that keep a reading on the panel: the live updater's
// target net and the reprint guards. The highlight TIMEOUT deliberately
// leaves these alone - a reading staying visible after the LEDs fade is the
// feature - so this is the separate, explicit "someone else owns the display
// now" reset, used when handing back from a Python script.
void Highlighting::resetReadingState( ) {
    StatsPages::hide( );   // same contract for a live stats page
    showReadingNet = -1;
    showReadingRow = -1;
    lastPrintedNet = -1;
    g_readingGuards.reset( );   // force the next paint even for an unchanged value
    ReadingDisplay::resetLastShown( );
}

int lastReturnNode = -1;
int scrolledRow = -1;

// Part focus for the mode-1 scroll: a placed part is a first-class stop
// (Kevin's spec, 2026-08-27). Landing on any of its rows highlights the
// WHOLE part (role-color dots + the OLED card with pin assignments and
// cached test data); the next detents walk its pins the way [clickwheel]
// part_walk says (Kevin, 2026-09-03): z (default) goes along this side and
// then across to the far corner of the other side, so the wheel keeps its
// direction on the board; pin_order goes round the part by pin number (the
// DIP convention, which reverses at the ends - "kinda confusing"); off
// walks this side only. Every walk ends with the row scan resuming past the
// part's span on the half it was entered from. Reachable with zero wires:
// the stop check is part geometry, not paths[].
//
// Reversible (Kevin, 2026-09-07: "if I go off a part on one side then scroll
// back on the wheel one position, it should go back to where it was and not
// a different row"). A walk is one fixed line of stops, read forward in the
// direction the scan ENTERED the part and backward against it:
//
//   [row before] <-> whole part <-> entry pin <-> ring... <-> last pin <-> [row after]
//
// so a step back from the entry pin is the whole-part landing again, a step
// back from that backs out to the stop before the part, and a walk left at
// its last pin is PARKED (one per part): the scan coming back the other way
// onto the row it resumed from re-enters the walk at that last pin instead
// of landing on the part afresh. A fresh landing anywhere on the part
// forgets its parked walk - the memory is the most recent walk, not a
// history.
static int8_t scrollPartIdx = -1;      // -1 = not in part focus
static int8_t scrollPartPin = -1;      // -1 = the whole part (the landing)
static int8_t scrollPartEntry = -1;    // pin index on the row the scan landed on: the walk's first pin
static int    scrollPartEntryRow = -1; // that row: the scan resumes past the part's span on ITS half, or backs out from it
static bool   scrollPartEntryUp = true; // the wheel direction the scan was moving when it landed = the walk's FORWARD direction
static int8_t scrollPartRingFwd = 0;   // +1/-1: the way round the ring a forward detent steps (backward steps the other way); 0 = not decided yet
static int8_t scrollPartLeft = -1;     // the part just walked: its rows are not stops for the scan that follows

struct ScrollPartPark {
    bool   valid;
    bool   entryUp;
    int8_t entry;
    int8_t entryRow;
    int8_t ringFwd;
    int8_t exitEdge;   // the row the scan resumed from: coming back onto it re-enters the walk
};
static ScrollPartPark scrollPartParked[ MAX_PARTS ] = {};

static int8_t scrollDetentAcc = 0;     // the detent counter (see scrollDetentStep below)

// Status stops (StatsPages; Kevin, 2026-11-10): where the row ring wraps -
// past the last header pin going up, before row 1 going down - the scroll
// passes a few OLED pages of board status with nothing highlighted. This is
// the scroll's position among them, -1 = on the row ring. scrolledRow keeps
// the ring's end the scroll came in over; leaving sets it to the end the
// scan resumes AT.
static int8_t scrollStatsPage = -1;

static void scrollPartReset( void ) {
    scrollPartIdx = -1;
    scrollPartPin = -1;
    scrollPartEntry = -1;
    scrollPartEntryRow = -1;
    scrollPartEntryUp = true;
    scrollPartRingFwd = 0;
    scrollDetentAcc = 0;
}

// The scan, moving `up`, landed on row `scrolledRow`, owned by part `pi`
// through pin `pj`: a fresh walk, which forgets any parked one.
static void scrollPartLand( int pi, int pj, bool up ) {
    scrollPartReset( );
    scrollPartIdx = (int8_t)pi;
    scrollPartPin = -1;   // the whole-part landing
    scrollPartEntry = (int8_t)pj;
    scrollPartEntryRow = scrolledRow;
    scrollPartEntryUp = up;
    if ( pi >= 0 && pi < MAX_PARTS ) scrollPartParked[ pi ].valid = false;
}

// Every part-removal path calls this (Highlighting.h): the raw indices
// above and PartLabels' highlight slot go stale the moment the parts table
// compacts - the in-loop guard can only see out-of-range or unplaced, not
// a DIFFERENT part shifted into the same slot (audit, 2026-08-27).
extern "C" void highlightingInvalidatePartFocus(void) {
    scrollPartReset( );
    scrollPartLeft = -1;
    for ( int i = 0; i < MAX_PARTS; i++ ) scrollPartParked[ i ].valid = false;
    partLabels.clearPartHighlight();
}

// The part card (partsShowPartCard) paints the OLED without going through
// ReadingDisplay, so the live-reading pipeline's dedupe key AND the one-shot
// reprint guards (lastPrintedNet / lastPrintedRowNode) still describe a
// panel that is no longer there. Without this reset, scrolling back onto a
// wired pin whose reading text hadn't changed early-returned before the
// OLED write and left the previous pin's card up (Kevin's bench, 08:38 -
// "scroll in from one direction sometimes doesn't update").
//
// EXACTLY these three latches, not resetReadingState(): the full reset also
// wipes the live-value dead zones (prevRailVoltage & co), and with a STALE
// highlight still armed (tap Top Rail, then inspect-tap an unwired part
// leg - brightenNet(unwired) leaves highlightedNet parked on the rail) the
// forced first repaint stomped the card ~80ms after it painted (adversarial
// review, 09:12). The one-shot paints in highlightNets gate only on the
// two guards below, so this narrow set is sufficient for the scroll fix.
extern "C" void highlightingNoteExternalOledPaint(void) {
    Highlighting::getInstance().lastPrintedNet = -1;
    g_readingGuards.lastPrintedRowNode = -1;
    ReadingDisplay::resetLastShown();
}

// First placed part with a pin on this row (its pin index in *pinIdx).
static int scrollPartOnRow( int row, int* pinIdx ) {
    if ( row < 1 || row > 60 ) return -1;
    for ( int i = 0; i < globalState.parts.numParts && i < MAX_PARTS; i++ ) {
        const PartDefinition& p = globalState.parts.parts[ i ];
        if ( !p.placed ) continue;
        for ( int j = 0; j < p.numPins && j < MAX_PART_PINS; j++ ) {
            if ( partPinNode( p, p.pins[ j ] ) == row ) {
                if ( pinIdx != nullptr ) *pinIdx = j;
                return i;
            }
        }
    }
    return -1;
}

extern unsigned long persistentHighlightTimeout;   // defined below (line ~870)

// The walk is a ring over the part's pins whose ORDER is the part_walk mode:
//  z / off   - by row: the top side left to right (rows 1..30), then the
//              bottom side left to right (31..60); the step from the top's
//              last pin to the bottom's first is the Z's diagonal, so an UP
//              detent is always "further right on the board"
//  pin_order - by pin number, wrapping from the highest back to the lowest:
//              the way you read a DIP, down one side and back up the other.
//              Unnumbered (offset-placed) pins sort after the numbered ones
//              by row, so an all-offset part walks in row order.
// off walks only the side the part was entered on and never wraps.
enum { PART_WALK_OFF = 0, PART_WALK_Z = 1, PART_WALK_PIN_ORDER = 2 };   // partWalkTable
static int scrollPartWalkMode( void ) {
    return jumperlessConfig.clickwheel.part_walk;
}
static bool scrollPartMember( const PartDefinition& p, int j ) {
    int r = partPinNode( p, p.pins[ j ] );
    if ( r < 1 || r > 60 ) return false;
    if ( scrollPartWalkMode( ) == PART_WALK_OFF && scrollPartEntryRow >= 1 &&
         ( r <= 30 ) != ( scrollPartEntryRow <= 30 ) ) return false;   // this side only
    return true;
}
static int scrollPartRingKey( const PartDefinition& p, int j ) {
    int r = partPinNode( p, p.pins[ j ] );
    if ( scrollPartWalkMode( ) != PART_WALK_PIN_ORDER ) return r;
    int n = p.pins[ j ].pinNumber;
    return ( n > 0 ) ? n : 100 + r;
}
// (key, index) ordering breaks ties; fromIdx < 0 asks for the ring's first
// (dir > 0) / last (dir < 0) pin. -1 when the part has no other member pin,
// or (off) when this side is exhausted - off never wraps.
static int scrollPartRingNext( const PartDefinition& p, int fromIdx, int dir ) {
    int fromKey = ( fromIdx >= 0 ) ? scrollPartRingKey( p, fromIdx ) : 0;
    int best = -1, bestKey = 0;      // the nearest beyond fromIdx in `dir`
    int wrap = -1, wrapKey = 0;      // the ring's far end, for the wrap
    for ( int j = 0; j < p.numPins && j < MAX_PART_PINS; j++ ) {
        if ( j == fromIdx || !scrollPartMember( p, j ) ) continue;
        int k = scrollPartRingKey( p, j );
        bool beyond = ( fromIdx < 0 ) ? false
                    : ( dir > 0 ) ? ( k > fromKey || ( k == fromKey && j > fromIdx ) )
                                  : ( k < fromKey || ( k == fromKey && j < fromIdx ) );
        bool nearer = ( dir > 0 ) ? ( k < bestKey || ( k == bestKey && j < best ) )
                                  : ( k > bestKey || ( k == bestKey && j > best ) );
        if ( beyond && ( best < 0 || nearer ) ) { best = j; bestKey = k; }
        bool farther = ( dir > 0 ) ? ( k < wrapKey || ( k == wrapKey && j < wrap ) )
                                   : ( k > wrapKey || ( k == wrapKey && j > wrap ) );
        if ( wrap < 0 || farther ) { wrap = j; wrapKey = k; }
    }
    if ( best >= 0 || fromIdx < 0 ) return ( best >= 0 ) ? best : wrap;
    return ( scrollPartWalkMode( ) == PART_WALK_OFF ) ? -1 : wrap;
}
static bool scrollPartSameHalf( int r1, int r2 ) {
    return ( r1 <= 30 ) == ( r2 <= 30 );
}
// Which way round the ring the first step from pin `e` goes for a wheel
// turn of `up`: the neighbour that continues the wheel's motion on THIS
// side of the part (higher row for UP); at the edge of a side, the
// neighbour on the OTHER side; at the end of a one-sided part, the way the
// wheel turns.
static int scrollPartPickRingDir( const PartDefinition& p, int e, bool up ) {
    int re = partPinNode( p, p.pins[ e ] );
    for ( int d = +1; d >= -1; d -= 2 ) {
        int n = scrollPartRingNext( p, e, d );
        if ( n < 0 ) continue;
        int r = partPinNode( p, p.pins[ n ] );
        if ( scrollPartSameHalf( r, re ) && ( up ? r > re : r < re ) ) return d;
    }
    for ( int d = +1; d >= -1; d -= 2 ) {
        int n = scrollPartRingNext( p, e, d );
        if ( n >= 0 && !scrollPartSameHalf( partPinNode( p, p.pins[ n ] ), re ) ) return d;
    }
    return up ? +1 : -1;
}
// The part's outermost row on the half of `entryRow` in the travel
// direction - where the row scan resumes from after the walk.
static int scrollPartSpanEdge( const PartDefinition& p, int entryRow, bool up ) {
    int edge = -1;
    for ( int j = 0; j < p.numPins && j < MAX_PART_PINS; j++ ) {
        int r = partPinNode( p, p.pins[ j ] );
        if ( r < 1 || r > 60 || !scrollPartSameHalf( r, entryRow ) ) continue;
        if ( edge < 0 || ( up ? r > edge : r < edge ) ) edge = r;
    }
    return ( edge >= 1 ) ? edge : entryRow;
}
// The way round the ring a FORWARD detent (the entry direction) steps from
// the entry pin: z / off go by row, so forward-UP is the higher row;
// pin_order first continues the wheel's motion on this side, then goes
// round by pin number (scrollPartPickRingDir).
static int scrollPartRingFwdFor( const PartDefinition& p, int entry, bool entryUp ) {
    if ( scrollPartWalkMode( ) == PART_WALK_PIN_ORDER && entry >= 0 ) {
        return scrollPartPickRingDir( p, entry, entryUp );
    }
    return entryUp ? +1 : -1;
}
// The last pin of the walk that starts at `entry` and steps `ringFwd`: the
// pin before the ring wraps back to the entry (or, off, this side's end).
// Needs scrollPartEntryRow set - off's "this side" reads it.
static int scrollPartWalkLast( const PartDefinition& p, int entry, int ringFwd ) {
    int pin = entry;
    for ( int guard = 0; guard < MAX_PART_PINS && pin >= 0; guard++ ) {
        int n = scrollPartRingNext( p, pin, ringFwd );
        if ( n < 0 || n == entry ) break;
        pin = n;
    }
    return pin;
}

// After the rail adjuster (confirmed or cancelled) the re-highlight repaints
// the panel. While the scroll is on a part's pin that is the part card, its
// footer now showing the new voltage - not the rail's live card (Kevin,
// 2026-09-07). true = painted here, the caller skips the live re-highlight.
static bool scrollPartRepaintCard( int net ) {
    if ( net < 1 || net > 3 ) return false;
    if ( scrollPartIdx < 0 || scrollPartIdx >= globalState.parts.numParts || scrollPartPin < 0 ) return false;
    const PartDefinition& p = globalState.parts.parts[ scrollPartIdx ];
    if ( !p.placed || scrollPartPin >= p.numPins || scrollPartPin >= MAX_PART_PINS ) return false;
    partLabels.setPartHighlight( scrollPartIdx, scrollPartPin, persistentHighlightTimeout );
    highlightedNet = net;
    highlightTimer = millis( );
    partsShowPartCard( p, scrollPartPin );
    return true;
}

// Detents per stop. ONE (Kevin, 2026-09-07: "let's use just a single
// encoder click to highlight now") - every detent is a stop, everywhere.
// The counter below is the knob for a slower scroll, tried at two on
// 2026-09-04 and reversed after three days on the wheel: with the constant
// above 1 the scroll moves one stop per that many detents, except inside a
// placed part with more than kScrollFastWalkPins pins, where every detent
// steps a pin (walking a DIP is many detents already), and the steps that
// cross such a part's edge - into the entry row from the stop before, out
// of the last pin to the stop after, and their reverses - cost the full
// count in BOTH directions, so the wheel reads the same number of clicks
// back as forward. UP and DOWN add and subtract, so a wiggle cancels
// itself; no time-based reset. The count is zeroed with the part focus
// (scrollPartReset), which every landing, leave and removal goes through.
// At 1 all of that is inert: a detent is a step.
static const int kScrollDetentsPerStop = 1;
static const int kScrollFastWalkPins = 4;

static int scrollDetentsNeeded( bool up ) {
    if ( scrollPartIdx < 0 || scrollPartIdx >= globalState.parts.numParts ) return kScrollDetentsPerStop;
    const PartDefinition& p = globalState.parts.parts[ scrollPartIdx ];
    if ( p.numPins <= kScrollFastWalkPins ) return kScrollDetentsPerStop;
    bool fwd = ( up == scrollPartEntryUp );
    if ( scrollPartPin < 0 ) return fwd ? 1 : kScrollDetentsPerStop;   // into the entry pin / back out to the row before
    if ( fwd ) {
        int rf = scrollPartRingFwd ? scrollPartRingFwd : scrollPartRingFwdFor( p, scrollPartEntry, scrollPartEntryUp );
        int n = scrollPartRingNext( p, scrollPartPin, rf );
        if ( n < 0 || n == scrollPartEntry ) return kScrollDetentsPerStop;   // the step that leaves
    }
    return 1;
}

// The pending detent's direction (+1 UP, -1 DOWN, 0 none) without consuming it.
static int scrollDetentPeek( void ) {
    if ( encoderDirectionState == UP ) return +1;
    if ( encoderDirectionState == DOWN ) return -1;
    return 0;
}

// Consumes a pending detent - setting NONE is the ack the emitter in
// RotaryEncoder.cpp waits for before it releases the next queued one, so a
// half-step still drains the queue - and says whether it completes a step:
// +1 UP, -1 DOWN, 0 not yet. One rule for every pace: accumulate, step when
// the count reaches `needed`, zero. (A needed of 1 still cancels a pending
// half-step the other way instead of moving - the pace can differ by
// direction at a part's edge.)
static int scrollDetentStep( int needed ) {
    int dir = scrollDetentPeek( );
    if ( dir == 0 ) return 0;
    encoderDirectionState = NONE;
    if ( needed < 1 ) needed = 1;
    scrollDetentAcc = (int8_t)( scrollDetentAcc + dir );
    if ( scrollDetentAcc >= needed ) {
        scrollDetentAcc = 0;
        return +1;
    }
    if ( scrollDetentAcc <= -needed ) {
        scrollDetentAcc = 0;
        return -1;
    }
    return 0;
}

// ---------------------------------------------------------------------------
// GPIO click window (Kevin 2026-08-31). The Phase 2 turn-gate CAPTURED the
// scroller: landing on a GPIO row meant the next detent opened the carousel,
// so you could not scroll past a GPIO net. Now the scroller is never
// captured: ENTERING a GPIO highlight (encoder scroll or probe tap - both
// move brightenedNet) opens a 1 s window in which an encoder CLICK opens the
// options carousel; after the window, clicks fall through to the menu like
// any other row, and turns were always just turns.
static int s_gpioSeenNet = -12345;       // last brightenedNet observed
static int s_gpioWindowNet = -1;         // net whose click window is open
static unsigned long s_gpioWindowAt = 0; // when that highlight landed
// TRUE while a press that STARTED inside the window is still in flight. The
// window is judged at click RELEASE, but a legal click can hold up to
// buttonHoldLength (~500 ms) - so a press begun at 0.7 s that released at
// 1.05 s opened the main menu on a user who did click in time. Latched every
// service pass while PRESSED-inside-window; cleared on consumption, on HELD,
// and whenever the button leaves the press without a release.
static bool s_gpioClickLatched = false;

// gpioDef index of a routable GPIO on this net, or -1 (toggleGPIO net-scan
// idiom; catches input/output/PWM/UART pins regardless of mux).
static int routableGpioOnNet( int net ) {
    if ( net <= 0 ) {
        return -1;
    }
    for ( int i = 0; i < 10; i++ ) {
        if ( gpioNet[ i ] == net ) {
            return i;
        }
    }
    return -1;
}

// gpioDef index of a pin running PWM on this net, or -1. By the PWM flags,
// not the pin mux: below 10 Hz the pin is plain SIO flipped by a timer, and
// read as "an output" its card repainted HIGH / LOW on every flip.
static int pwmGpioOnNet( int net ) {
    if ( net <= 0 ) {
        return -1;
    }
    for ( int i = 0; i < 8; i++ ) {
        if ( gpioNet[ i ] == net &&
             ( gpioPWMEnabled[ i ] || gpioSlowPWMEnabled[ i ] ) ) {
            return i;
        }
    }
    return -1;
}

static bool gpioClickWindowOpen( void ) {
    // No OLED, no window: the carousel renders OLED + serial only, and the
    // hint on the reading card is what makes the click discoverable (the
    // rails' clickAdjustEnabled reasoning) - on an OLED-less board the
    // window would eat the click for an invisible carousel while the board
    // looks completely idle.
    // oled.oledConnected, the member the panel driver actually writes - the
    // file-scope `oledConnected` global is never assigned (every writer in
    // oled.cpp is a member function and binds the member), so the window
    // never opened.
    return oled.oledConnected && s_gpioWindowNet > 0 &&
           brightenedNet == s_gpioWindowNet &&
           ( millis( ) - s_gpioWindowAt ) < 1000;
}

// The click belongs to the carousel when the window is open at RELEASE - or
// when the press STARTED inside it (s_gpioClickLatched) and the highlight
// still sits on the window's net. The net check keeps the invariant the
// handler leans on (routableGpioOnNet(brightenedNet) >= 0): a wheel turn
// mid-press can move the highlight off the armed net.
static bool gpioClickAccepted( void ) {
    return gpioClickWindowOpen( ) ||
           ( s_gpioClickLatched && s_gpioWindowNet > 0 &&
             brightenedNet == s_gpioWindowNet );
}

// ---------------------------------------------------------------------------
// Rail / DAC adjust window (Kevin, 2026-11-10). The click-to-adjust shortcut
// used to stay armed for as long as the highlight persisted (15 s), so a
// click meant for the menu kept landing in the adjuster. It is a window now,
// the GPIO one's shape: for kAdjustWindowMs after a rail or DAC highlight
// LANDS, the card says "adjust?" and a wheel click opens the adjuster; after
// that the hint goes blank and the click opens the menu as if nothing were
// highlighted. The highlight itself persists exactly as it did.
//
// highlightTimer is the landing stamp: every way onto the net writes it (a
// wheel stop, a probe tap, the adjuster's own exit re-highlight - so leaving
// the adjuster arms one fresh window, like the carousel), a held probe keeps
// re-writing it so the countdown starts at LIFT, and clearHighlighting()
// zeroes it.
static const unsigned long kAdjustWindowMs = 5000;
// A press that BEGAN inside the window still adjusts if it releases just
// past it (s_gpioClickLatched's twin; latched and cleared beside it).
static bool s_adjustClickLatched = false;
static bool clickAdjustEnabled( void );   // with the reading helpers below

static bool adjustableNetHighlighted( void ) {
    return clickAdjustEnabled( ) && highlightedNet >= 2 && highlightedNet <= 5;
}
static bool adjustWindowOpen( void ) {
    return adjustableNetHighlighted( ) && highlightTimer != 0 &&
           ( millis( ) - highlightTimer ) < kAdjustWindowMs;
}
static bool adjustClickAccepted( void ) {
    return adjustWindowOpen( ) ||
           ( s_adjustClickLatched && adjustableNetHighlighted( ) );
}

int Highlighting::encoderNetHighlight( int print, int mode, int divider ) {

    int lastDivider = rotaryDivider;
    rotaryDivider = divider;
    int returnNode = -1;

    // Serial.print (" highlightedNet: ");
    // Serial.println(highlightedNet);

    // Serial.print (" brightenedRail: ");
    // Serial.println(brightenedRail);

    // Serial.print (" brightenedNode: ");
    // Serial.println(brightenedNode);

    // Serial.flush();
    // if (inClickMenu == 1)
    //   return -1;
    // rotaryEncoderStuff();
    if ( mode == 0 ) {
        int step = scrollDetentStep( kScrollDetentsPerStop );   // two detents a node, the row scan's pace
        if ( step > 0 ) {
            if ( highlightedNet < 0 ) {
                highlightedNet = -1;
                brightenedNet = -1;
                currentHighlightedNode = 0;
            }
            currentHighlightedNode++;
            if ( highlightedNet >= 0 && highlightedNet < numberOfNets && ( currentHighlightedNode >= MAX_NODES || globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ] <= 0 ) ) {
                currentHighlightedNode = 0;
                highlightedNet++;
                if ( highlightedNet > numberOfNets - 1 ) {
                    highlightedNet = -2;
                    brightenedNet = -2;
                    currentHighlightedNode = 0;
                }
                brightenedNet = highlightedNet;
                if ( highlightedNet >= 0 && highlightedNet < numberOfNets ) {
                    brightenedNode = globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ];
                    if ( highlightedNet != 0 && globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ] != 0 ) {
                        returnNode = globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ];
                    }
                } else {
                    brightenedNode = -1;
                }
                highlightNets( 0, highlightedNet, print );
                // Serial.print("highlightedNet: ");
                // Serial.println(highlightedNet);
                // Serial.flush();
            }
            if ( highlightedNet > numberOfNets - 1 ) {
                highlightedNet = -2;
                brightenedNet = -2;
                currentHighlightedNode = 0;
            }

            brightenedNet = highlightedNet;

            if ( highlightedNet >= 0 && highlightedNet < numberOfNets ) {
                brightenedNode = globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ];
                if ( highlightedNet != 0 && globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ] != 0 ) {
                    returnNode = globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ];
                }
            } else {

                brightenedNode = -1;
            }
            // Serial.print("returnNode: ");
            // Serial.println(returnNode);
            // Serial.flush();
            highlightNets( 0, highlightedNet, print );
            // Serial.print("highlightedNet: ");
            // Serial.println(highlightedNet);
            // Serial.flush();
            // assignNetColors();
            // assignNetColors();

        } else if ( step < 0 ) {
            if ( highlightedNet == 0 ) {

                highlightedNet = numberOfNets - 1;
                brightenedNet = numberOfNets - 1;
            }

            currentHighlightedNode--;

            if ( currentHighlightedNode < 0 ) {
                highlightedNet--;
                if ( highlightedNet < 0 ) {
                    highlightedNet = numberOfNets - 1;
                    brightenedNet = numberOfNets - 1;
                    currentHighlightedNode = 0;
                }
                currentHighlightedNode = MAX_NODES - 1;
                // Every iteration must leave currentHighlightedNode inside
                // [0, MAX_NODES-1] - it is the index the loop test and the
                // reads below it dereference - and the walk needs a bound of
                // its own, since an all-empty net table would cycle forever.
                int rescanLimit = numberOfNets * MAX_NODES;
                while ( rescanLimit-- > 0 && highlightedNet >= 0 && highlightedNet < numberOfNets && globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ] <= 0 ) {
                    currentHighlightedNode--;
                    if ( currentHighlightedNode < 0 ) {
                        highlightedNet--;
                        if ( highlightedNet < 0 ) {
                            highlightedNet = numberOfNets - 1;
                            brightenedNet = numberOfNets - 1;
                            currentHighlightedNode = 0;
                        } else {
                            currentHighlightedNode = MAX_NODES - 1;
                        }
                    }
                }
            }
            brightenedNet = highlightedNet;
            if ( highlightedNet >= 0 && highlightedNet < numberOfNets ) {
                brightenedNode = globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ];
                if ( highlightedNet != 0 && globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ] != 0 ) {
                    returnNode = globalState.connections.nets[ highlightedNet ].nodes[ currentHighlightedNode ];
                }
            } else {
                brightenedNode = -1;
            }
            // Serial.print("returnNode: ");
            // Serial.println(returnNode);
            // Serial.flush();
            highlightNets( 0, highlightedNet, print );
            // Serial.print("highlightedNet: ");
            // Serial.println(highlightedNet);
            // Serial.flush();
            // assignNetColors();
        }
        if ( returnNode != lastNodeHighlighted ) {
            // b.clear();
            // b.printRawRow(0b00000100, lastNodeHighlighted-2, 0x000000, 0x000000);
            // b.printRawRow(0b00000100, lastNodeHighlighted, 0x0000000, 0x000000);

            // b.printRawRow(0b00000100, returnNode-2, 0x0f0f00, 0x000000);
            // b.printRawRow(0b00000100, returnNode, 0x0f0f00, 0x000000);

            lastNodeHighlighted = returnNode;
            // requestLedShow( 2 );
        }
        // rotaryDivider = lastDivider;
        return returnNode;
    } else if ( mode == 1 ) {
        // Initialize scrolledRow if needed (start with breadboard row 1)
        // Valid scroll targets: 1..60 (breadboard), TOP_RAIL, BOTTOM_RAIL, NANO_D0..NANO_RESET_1
        if ( scrolledRow == -1 || !(
                 ( scrolledRow >= 1 && scrolledRow <= 60 ) ||
                 ( scrolledRow == GND ) || ( scrolledRow == TOP_RAIL ) || ( scrolledRow == BOTTOM_RAIL ) ||
                 ( scrolledRow >= NANO_D0 && scrolledRow <= NANO_RESET_1 ) ) ) {
            scrolledRow = 1;
        }
        // Serial.print("                      \rscrolledRow = ");
        // Serial.print(scrolledRow);

        // Helper function to increment scrolledRow across breadboard + rails + nano ranges
        auto incrementRow = []( int& row ) {
            if ( row >= 1 && row < 60 ) {
                row++;
            } else if ( row == 60 ) {
                row = GND; // jump from breadboard to GND
            } else if ( row == GND ) {
                row = TOP_RAIL; // then to rails
            } else if ( row == TOP_RAIL ) {
                row = BOTTOM_RAIL;
            } else if ( row == BOTTOM_RAIL ) {
                row = NANO_D0; // jump from rails to nano header
            } else if ( row >= NANO_D0 && row < NANO_RESET_1 ) {
                row++;
            } else if ( row == NANO_RESET_1 ) {
                row = 1; // wrap around to start
            }
        };

        // Helper function to decrement scrolledRow across breadboard + rails + nano ranges
        auto decrementRow = []( int& row ) {
            if ( row > 1 && row <= 60 ) {
                row--;
            } else if ( row == 1 ) {
                row = NANO_RESET_1; // wrap around to end
            } else if ( row > NANO_D0 && row <= NANO_RESET_1 ) {
                row--;
            } else if ( row == NANO_D0 ) {
                row = BOTTOM_RAIL; // jump from nano to rails
            } else if ( row == BOTTOM_RAIL ) {
                row = TOP_RAIL;
            } else if ( row == TOP_RAIL ) {
                row = GND;
            } else if ( row == GND ) {
                row = 60; // jump from GND to breadboard
            }
        };

        // Land the part focus. pj = -1 is the WHOLE part, pj >= 0 one pin.
        // The part is the important thing (Kevin's spec): the card - name /
        // type / cached test data / pin-row assignments - owns the panel in
        // BOTH states, and highlightedNet stays parked so the live net
        // updater can never repaint "Net N" over it. A focused wired pin
        // still lights its net + row gradient (brightenedNet/Node feed the
        // LEDs directly); an unwired pin's row lights through the overlay.
        auto focusPart = [&]( int pi, int pj ) {
            const PartDefinition& p = globalState.parts.parts[ pi ];
            partLabels.setPartHighlight( pi, pj, persistentHighlightTimeout );
            highlightedNet = -1;
            // a fresh stamp, or a STALE timer from the previous net stop
            // fires the 1.8s clear mid-card (clearHighlighting tears the
            // part focus down with it)
            highlightTimer = millis( );
            int net = -1;
            int row = scrolledRow;
            bool specialNet = false;
            if ( pj < 0 ) {
                brightenedNet = -1;
                brightenedNode = -1;
            } else {
                row = partPinNode( p, p.pins[ pj ] );
                for ( int i = 0; i < numberOfPaths; i++ ) {
                    if ( globalState.connections.paths[ i ].node1 == row ||
                         globalState.connections.paths[ i ].node2 == row ) {
                        net = globalState.connections.paths[ i ].net;
                        break;
                    }
                }
                brightenedNet = ( net > 0 ) ? net : -1;
                brightenedNode = ( net > 0 ) ? row : -1;
                brightenedAmount = 80;
                // A pin wired to anything beyond the breadboard - a GPIO,
                // ADC, DAC, nano pin - hands the panel to the live net
                // display: it knows how to show that thing (GPIO HIGH/LOW
                // with click-to-toggle feedback, ADC volts...) and says the
                // pin's name too (showGpioPinReading). A pin on a RAIL or
                // GND keeps the part card, with the rail and its voltage
                // along the bottom (Kevin, 2026-09-07; the card draws that
                // footer itself) - highlightedNet still carries the rail so
                // the wheel click opens the adjuster as it always did, and
                // the live updater's gate knows to leave the card alone.
                if ( net > 0 && net < MAX_NETS &&
                     globalState.connections.nets[ net ].number == net ) {
                    if ( net >= 4 && net <= 5 ) specialNet = true;
                    // (the rail nets carry their own off-board node - GND,
                    // TOP_RAIL, BOTTOM_RAIL - so the node test below is for
                    // the others only)
                    for ( int n = 0; n < MAX_NODES && !specialNet && net > 3; n++ ) {
                        int nd = globalState.connections.nets[ net ].nodes[ n ];
                        if ( nd == 0 ) break;
                        if ( nd > 60 ) specialNet = true;
                    }
                }
            }
            requestLedShow( -1 );
            if ( print ) {
                // PARTSEL rides the pinned status row and repaints in place -
                // the old raw "\r\n...\n" print scrolled the terminal on
                // every detent AND knocked the reading pin loose, so one pass
                // through a part left a screenful of stale selections behind.
                // Emitted BEFORE the card/reading below: the status paint
                // blanks the reading row, and the reading that belongs to
                // THIS stop repaints right after (a whole-part or unwired-pin
                // stop has none, and its row correctly stays blank).
                char status[ 128 ];
                size_t sl = (size_t)snprintf( status, sizeof( status ), "PARTSEL part=%s row=%d", p.name, row );
                if ( sl >= sizeof( status ) ) sl = sizeof( status ) - 1;
                if ( pj < 0 ) {
                    for ( int j = 0; j < p.numPins && j < MAX_PART_PINS && sl < sizeof( status ) - 1; j++ ) {
                        sl += (size_t)snprintf( status + sl, sizeof( status ) - sl, "%s%s", j ? " " : " pins=", p.pins[ j ].name );
                        if ( sl >= sizeof( status ) ) sl = sizeof( status ) - 1;
                    }
                } else if ( net > 0 ) {
                    snprintf( status + sl, sizeof( status ) - sl, " pin=%s net=%d", p.pins[ pj ].name, net );
                } else {
                    snprintf( status + sl, sizeof( status ) - sl, " pin=%s net=none", p.pins[ pj ].name );
                }
                ReadingDisplay::emitLiveStatusLine( status );
            }
            if ( specialNet ) {
                highlightNets( 0, net, print );   // the live card, part-named
            } else {
                if ( net >= 1 && net <= 3 ) highlightedNet = net;   // rail / GND: the card's footer names it
                partsShowPartCard( p, pj );
            }
        };

        // One detent inside a part, on the fixed line of stops described at
        // the scroll state above. FORWARD (the entry direction): the whole-
        // part landing hands the detent to the entry pin; after that the
        // ring (order per part_walk, see scrollPartRingKey; z / off: the
        // next higher row for an UP entry, so the wheel keeps its direction
        // on the board; pin_order: the way the wheel points on THIS side,
        // then round by pin number) until it would wrap back to the entry
        // pin (or, off, this side is exhausted) - that detent leaves, parks
        // the walk, and the row scan resumes just past the part's span on
        // the half it was entered from. BACKWARD retraces the ring, steps
        // from the entry pin to the whole part, and from the whole part
        // backs out to the stop before the part.
        auto leavePart = [&]( int resumeRow, bool park ) {
            // Its paint goes with it (bench, 2026-08-27 - the dots/row wash
            // lingered 15s after scrolling on). The scan below starts from
            // resumeRow and treats the rows this part still owns as no stop.
            int pi = scrollPartIdx;
            if ( pi >= 0 && pi < MAX_PARTS ) {
                scrollPartParked[ pi ].valid = park;
                if ( park ) {
                    scrollPartParked[ pi ].entryUp = scrollPartEntryUp;
                    scrollPartParked[ pi ].entry = scrollPartEntry;
                    scrollPartParked[ pi ].entryRow = (int8_t)scrollPartEntryRow;
                    scrollPartParked[ pi ].ringFwd = scrollPartRingFwd;
                    scrollPartParked[ pi ].exitEdge = (int8_t)resumeRow;
                }
            }
            scrolledRow = resumeRow;
            scrollPartLeft = (int8_t)pi;
            scrollPartReset( );
            partLabels.clearPartHighlight( );
        };
        auto walkPart = [&]( bool up ) {
            const PartDefinition& p = globalState.parts.parts[ scrollPartIdx ];
            bool fwd = ( up == scrollPartEntryUp );
            int pj = -1;
            if ( scrollPartPin < 0 ) {
                if ( !fwd ) {
                    leavePart( scrollPartEntryRow, false );   // back out the way the scan came in
                    return;
                }
                pj = scrollPartEntry;
                if ( pj < 0 || pj >= p.numPins || pj >= MAX_PART_PINS || !scrollPartMember( p, pj ) ) {
                    pj = scrollPartRingNext( p, -1, +1 );   // no usable entry pin: the lowest number
                    scrollPartEntry = (int8_t)pj;            // ...which is then where a step back returns to the whole part
                }
            } else if ( fwd ) {
                if ( scrollPartRingFwd == 0 ) {
                    scrollPartRingFwd = (int8_t)scrollPartRingFwdFor( p, scrollPartEntry, scrollPartEntryUp );
                }
                int n = scrollPartRingNext( p, scrollPartPin, scrollPartRingFwd );
                if ( n < 0 || n == scrollPartEntry ) {
                    // every pin seen: leave forward, remembering the walk so the
                    // wheel can come back into it at this pin
                    leavePart( scrollPartSpanEdge( p, scrollPartEntryRow, scrollPartEntryUp ), true );
                    return;
                }
                pj = n;
            } else {
                if ( scrollPartPin == scrollPartEntry || scrollPartRingFwd == 0 ) {
                    pj = -1;   // back to the whole part
                } else {
                    pj = scrollPartRingNext( p, scrollPartPin, -scrollPartRingFwd );
                }
            }
            scrollPartPin = (int8_t)pj;
            if ( pj >= 0 ) {
                scrolledRow = partPinNode( p, p.pins[ pj ] );
                focusPart( scrollPartIdx, pj );
            } else {
                scrolledRow = scrollPartEntryRow;
                focusPart( scrollPartIdx, -1 );
            }
            returnNode = scrolledRow;
        };
        // The scan, moving `up`, reached row scrolledRow owned by part pi
        // through pin pj: the whole-part landing - unless this is the row a
        // walk of this part resumed from and the wheel is coming back the
        // other way, which re-enters that walk at its last pin.
        auto arrivePart = [&]( int pi, int pj, bool up ) {
            const PartDefinition& p = globalState.parts.parts[ pi ];
            if ( pi < MAX_PARTS && scrollPartParked[ pi ].valid &&
                 scrollPartParked[ pi ].exitEdge == scrolledRow &&
                 scrollPartParked[ pi ].entryUp != up ) {
                const ScrollPartPark k = scrollPartParked[ pi ];
                scrollPartReset( );
                scrollPartIdx = (int8_t)pi;
                scrollPartEntry = k.entry;
                scrollPartEntryRow = k.entryRow;   // before scrollPartWalkLast: off reads it
                scrollPartEntryUp = k.entryUp;
                scrollPartRingFwd = k.ringFwd;
                scrollPartParked[ pi ].valid = false;
                int last = ( k.entry >= 0 && k.entry < p.numPins && k.entry < MAX_PART_PINS && k.ringFwd != 0 )
                               ? scrollPartWalkLast( p, k.entry, k.ringFwd )
                               : k.entry;
                if ( last >= 0 && last < p.numPins && last < MAX_PART_PINS ) {
                    scrollPartPin = (int8_t)last;
                    scrolledRow = partPinNode( p, p.pins[ last ] );
                    focusPart( pi, last );
                    returnNode = scrolledRow;
                    return;
                }
                scrollPartReset( );   // nothing usable to return to: a fresh landing
            }
            scrollPartLand( pi, pj, up );
            focusPart( pi, -1 );
            returnNode = scrolledRow;
        };

        // A status stop: nothing is highlighted and the panel is page `page`.
        // The last net's live reading is dropped with the highlight - it
        // would repaint over the page, and scrolling back onto that net
        // would then find its card "already shown".
        auto landStats = [&]( int page ) {
            scrollPartReset( );
            scrollPartLeft = -1;
            clearHighlighting( -1 );
            resetReadingState( );
            scrollStatsPage = (int8_t)page;
            if ( print ) StatsPages::show( page );
        };
        // One row along the ring. false = the step crossed the ring's end
        // onto a status stop, and the detent is spent.
        auto advanceRow = [&]( bool up ) -> bool {
            int n = StatsPages::count( );
            if ( n > 0 && scrolledRow == ( up ? NANO_RESET_1 : 1 ) ) {
                landStats( up ? 0 : n - 1 );
                return false;
            }
            if ( up ) incrementRow( scrolledRow );
            else decrementRow( scrolledRow );
            return true;
        };
        // A detent while ON a status stop: the next page, or off the end of
        // them and back onto the ring. true = the row scan takes it from
        // scrolledRow, which is its FIRST candidate (row 1 going up, the
        // last header pin going down) - the scan's own first step is skipped.
        auto stepStats = [&]( bool up ) -> bool {
            int next = scrollStatsPage + ( up ? 1 : -1 );
            if ( next >= 0 && next < StatsPages::count( ) ) {
                landStats( next );
                return false;
            }
            scrollStatsPage = -1;
            StatsPages::hide( );   // the stop the scan finds repaints the panel
            scrolledRow = up ? 1 : NANO_RESET_1;
            return true;
        };

        // A stale part focus (part removed / table rewritten) resets cleanly.
        if ( scrollPartIdx >= 0 &&
             ( scrollPartIdx >= globalState.parts.numParts ||
               !globalState.parts.parts[ scrollPartIdx ].placed ) ) {
            scrollPartReset( );
            partLabels.clearPartHighlight( );
        }

        // GPIO click window (see the block comment above routableGpioOnNet):
        // note when the highlight ENTERS a routable-GPIO net. This runs every
        // service pass, so a brightenedNet change - encoder scroll landing or
        // probe tap - is seen within one loop. A highlight timeout drops
        // brightenedNet and re-arms the next entry; the carousel-exit
        // re-highlight restores the SAME net but resets s_gpioSeenNet on
        // purpose (handleEncoderButtonPress), so leaving the carousel arms
        // ONE fresh window - a quick second click re-enters.
        if ( brightenedNet != s_gpioSeenNet ) {
            s_gpioSeenNet = brightenedNet;
            if ( routableGpioOnNet( brightenedNet ) >= 0 ) {
                s_gpioWindowNet = brightenedNet;
                s_gpioWindowAt = millis( );
            } else {
                s_gpioWindowNet = -1;
            }
        }

        // Probe dwell keeps the window armed: while the tip is ON the
        // window's net, re-stamp the timer so the 1 s countdown effectively
        // starts at probe LIFT (reading the card must not burn the window),
        // and a re-tap of the SAME net re-arms the same way. justReadProbe's
        // duplicate timer re-accepts a held row at least every 500 ms, so
        // the stamps keep coming mid-dwell. Live probe reads only: the
        // carousel-exit re-highlight goes through highlightNets(0, heldNet)
        // and never sets lastProbeReading, so it cannot re-arm here.
        if ( s_gpioWindowNet > 0 && brightenedNet == s_gpioWindowNet &&
             probing.getLastProbeReading( ) > 0 ) {
            s_gpioWindowAt = millis( );
        }

        // Click-window press latch (see s_gpioClickLatched above): remember
        // a press that started inside the window; forget it the moment the
        // button goes anywhere but RELEASED (HELD is a hold, IDLE without a
        // consume means someone else took it).
        if ( encoderButtonState == PRESSED ) {
            if ( gpioClickWindowOpen( ) ) {
                s_gpioClickLatched = true;
            }
            if ( adjustWindowOpen( ) ) {
                s_adjustClickLatched = true;
            }
        } else if ( encoderButtonState != RELEASED ) {
            s_gpioClickLatched = false;
            s_adjustClickLatched = false;
        }

        // Two detents a stop, one inside a big part (scrollDetentStep). The
        // pace depends on the detent's direction (the part's edges cost two
        // both ways) and is read here, after the stale-focus guard above, so
        // a removed part never counts as big-part focus.
        int dir = scrollDetentPeek( );
        int step = ( dir != 0 ) ? scrollDetentStep( scrollDetentsNeeded( dir > 0 ) ) : 0;
        if ( step > 0 ) {
            // Part focus first: every pin of this part before anything else
            // (walkPart above); exhausted, the row scan resumes past it.
            if ( scrollPartIdx >= 0 ) {
                walkPart( true );
            }

            if ( returnNode == -1 &&
                 ( scrollStatsPage >= 0 ? stepStats( true ) : advanceRow( true ) ) ) {
                // Find the next stop: a placed part's row (checked BEFORE the
                // wiring test, so a part with no wires is reachable), else a
                // row with connections, starting from current scrolledRow
                int originalRow = scrolledRow;
                do {
                    int pj = -1;
                    int pi = scrollPartOnRow( scrolledRow, &pj );
                    // a row still owned by the part just walked is no stop at all
                    bool ownedByLeftPart = ( pi >= 0 && pi == scrollPartLeft );
                    if ( pi >= 0 && !ownedByLeftPart ) {
                        arrivePart( pi, pj, true );   // the whole-part landing, or back into a parked walk
                        break;
                    }

                    bool foundConnection = false;
                    int connectedNet = -1;

                    // Check if current scrolledRow has any connections
                    for ( int i = 0; !ownedByLeftPart && i < numberOfPaths; i++ ) {
                        if ( globalState.connections.paths[ i ].node1 == scrolledRow || globalState.connections.paths[ i ].node2 == scrolledRow ) {
                            foundConnection = true;
                            connectedNet = globalState.connections.paths[ i ].net;
                            break;
                        }
                    }
                    // Allow highlighting rails and GND even without explicit paths
                    if ( !foundConnection ) {
                        if ( scrolledRow == GND ) {
                            foundConnection = true;
                            connectedNet = 1;
                        } else if ( scrolledRow == TOP_RAIL ) {
                            foundConnection = true;
                            connectedNet = 2;
                        } else if ( scrolledRow == BOTTOM_RAIL ) {
                            foundConnection = true;
                            connectedNet = 3;
                        }
                    }

                    if ( foundConnection ) {
                        partLabels.clearPartHighlight( );   // a net stop never wears part paint
                        highlightedNet = connectedNet;
                        brightenedNet = connectedNet;
                        brightenedNode = scrolledRow;
                        brightenedAmount = 80; // Set brightness for highlighting
                        requestLedShow( -1 );
                        highlightNets( 0, highlightedNet, print );
                        returnNode = scrolledRow;
                        break;
                    } else if ( !advanceRow( true ) ) {
                        break;   // wrapped onto a status stop
                    }
                } while ( scrolledRow != originalRow ); // prevent infinite loop
                scrollPartLeft = -1;   // the just-walked part's rows were skipped for this one scan
            }

        } else if ( step < 0 ) {
            // Part focus, mirrored: the ring steps back (see walkPart).
            if ( scrollPartIdx >= 0 ) {
                walkPart( false );
            }

            if ( returnNode == -1 &&
                 ( scrollStatsPage >= 0 ? stepStats( false ) : advanceRow( false ) ) ) {
                // Find the next stop (part row first - see the UP branch)
                int originalRow = scrolledRow;
                do {
                    int pj = -1;
                    int pi = scrollPartOnRow( scrolledRow, &pj );
                    // a row still owned by the part just walked is no stop at all
                    bool ownedByLeftPart = ( pi >= 0 && pi == scrollPartLeft );
                    if ( pi >= 0 && !ownedByLeftPart ) {
                        arrivePart( pi, pj, false );   // the whole-part landing, or back into a parked walk
                        break;
                    }

                    bool foundConnection = false;
                    int connectedNet = -1;

                    // Check if current scrolledRow has any connections
                    for ( int i = 0; !ownedByLeftPart && i < numberOfPaths; i++ ) {
                        if ( globalState.connections.paths[ i ].node1 == scrolledRow || globalState.connections.paths[ i ].node2 == scrolledRow ) {
                            foundConnection = true;
                            connectedNet = globalState.connections.paths[ i ].net;
                            break;
                        }
                    }
                    // Allow highlighting rails and GND even without explicit paths
                    if ( !foundConnection ) {
                        if ( scrolledRow == GND ) {
                            foundConnection = true;
                            connectedNet = 1;
                        } else if ( scrolledRow == TOP_RAIL ) {
                            foundConnection = true;
                            connectedNet = 2;
                        } else if ( scrolledRow == BOTTOM_RAIL ) {
                            foundConnection = true;
                            connectedNet = 3;
                        }
                    }

                    if ( foundConnection ) {
                        partLabels.clearPartHighlight( );   // a net stop never wears part paint
                        highlightedNet = connectedNet;
                        brightenedNet = connectedNet;
                        brightenedNode = scrolledRow;
                        brightenedAmount = 80; // Set brightness for highlighting
                        requestLedShow( -1 );
                        highlightNets( 0, highlightedNet, print );
                        returnNode = scrolledRow;
                        break;
                    } else if ( !advanceRow( false ) ) {
                        break;   // wrapped onto a status stop
                    }
                } while ( scrolledRow != originalRow ); // prevent infinite loop
                scrollPartLeft = -1;   // (see the UP branch)
            }
        }

        // Ensure we always return a value for mode == 1
        // if (returnNode == -1) {
        //   returnNode = scrolledRow;
        //   Serial.print("returnNode: ");
        //   Serial.println(returnNode);
        //   Serial.flush();
        // }
        if ( returnNode != lastReturnNode ) {
            lastReturnNode = returnNode;
            // Serial.print("returnNode: ");
            // Serial.println(returnNode);
            // Serial.flush();
        }
        return returnNode;
    }

    // Final return for any other modes
    return returnNode;
}

/// @brief  brighten a net
/// @param node - the node to brighten
/// @param addBrightness - the amount to brighten the net 
/// @return the net that was brightened

int Highlighting::brightenNet( int node, int addBrightness ) {

    if ( node == -1 ) {
        // Don't write to netColors[] directly - let assignNetColors() handle it
        // Just clear the brightened state and trigger LED update
        brightenedNode = -1;
        brightenedNet = 0;
        brightenedRail = -1;
        // Use negative value to force clearBeforeSend, ensuring old highlights are fully cleared
        requestLedShow( -1 );  // Trigger full clear + LED update
        return -1;
    }
    addBrightness = 0;

    for ( int i = 0; i < numberOfPaths; i++ ) {

        if ( node == globalState.connections.paths[ i ].node1 || node == globalState.connections.paths[ i ].node2 && globalState.connections.paths[ i ].duplicate == 0 ) {
            /// if (brightenedNet != i) {
            int netToHighlight = globalState.connections.paths[ i ].net;
            
            // // Skip standard highlighting for current sense nets - they use marching ants only
            // if ( currentSenseState.plusConnected && currentSenseState.minusConnected ) {
            //     if ( netToHighlight == currentSenseState.plusNet || netToHighlight == currentSenseState.minusNet ) {
            //         // Don't set brightenedNet, but allow the highlighting system to track it for OLED/persistence
            //         brightenedNode = node;  // Set for persistence check
            //         highlightedNet = netToHighlight;
            //         highlightedRow = node;
            //         requestLedShow( 1 );  // Trigger LED update to show marching ants
            //         return netToHighlight;
            //     }
            // }
            
            brightenedNet = netToHighlight;
            brightenedNode = node;
            // Serial.print("\n\n\rbrightenedNet: ");
            // Serial.println(brightenedNet);
            // Serial.print("net ");
            // Serial.print(globalState.connections.paths[i].net);
            if ( brightenedNet == 1 ) {// TOP_RAIL
                brightenedRail = 1;
                // lightUpRail(-1, 1, 1, addBrightness);
            } else if ( brightenedNet == 2 ) {// BOTTOM_RAIL
                brightenedRail = 0;
                // lightUpRail(-1, 0, 1, addBrightness);
            } else if ( brightenedNet == 3 ) {// GND
                brightenedRail = 2;
                // lightUpRail(-1, 2, 1, addBrightness);
            } else {
                brightenedRail = -1;
                // lightUpNet(brightenedNet, addBrightness);
            }
            // Serial.print("\n\rbrightenedNet = ");
            // Serial.println(brightenedNet);
            brightenedOriginalColor = netColors[ brightenedNet ];
            // Note: No need to call assignNetColors() here - core 2's showNets() recomputes colors every frame
            requestLedShow( 1 );  // Trigger LED update on core 2
            return brightenedNet;
        }
    }
    switch ( node ) {
    case ( GND ): {
        //  Serial.print("\n\rGND");
        brightenedNode = node;  // Set brightenedNode for button handler
        brightenedNet = 1;
        brightenedRail = 1;
        // lightUpRail(-1, 1, 1, addBrightness);
        return 1;
    }
    case ( TOP_RAIL ): {
        // Serial.print("\n\rTOP_RAIL");
        brightenedNode = node;  // Set brightenedNode for button handler
        brightenedNet = 2;
        brightenedRail = 0;
        // lightUpRail(-1, 0, 1, addBrightness);
        return 2;
    }
    case ( BOTTOM_RAIL ): {
        // Serial.print("\n\rBOTTOM_RAIL");
        brightenedNode = node;  // Set brightenedNode for button handler
        brightenedNet = 3;
        brightenedRail = 2;
        // lightUpRail(-1, 2, 1, addBrightness);
        return 3;
    }
    }

    return -1;
}

/// @brief  mark a net as warning
/// @param -1 to clear warning
/// @return warningNet
int Highlighting::warnNet( int node ) {
    // Serial.print("warnNet node = ");
    // Serial.println(node);
    // Serial.flush();
    if ( node == -1 ) {
        // Don't write to netColors[] directly - let assignNetColors() handle it
        // Just clear the warning state and trigger LED update
        warningNet = -1;
        warningRow = -1;
        // Serial.print("warningNet = ");
        // Serial.println(warningNet);
        // Serial.flush();
        // brightenedRail = -1;
        return -1;
    }
    // addBrightness = 0;
    warningRow = bbPixelToNodesMap[ node ];

    for ( int i = 0; i < numberOfPaths; i++ ) {

        if ( node == globalState.connections.paths[ i ].node1 || node == globalState.connections.paths[ i ].node2 ) {
            /// if (brightenedNet != i) {
            warningNet = globalState.connections.paths[ i ].net;

            // Serial.print("warningNet = ");
            // Serial.println(warningNet);
            // Serial.flush();

            if ( warningNet == 1 ) {
                // brightenedRail = 1;
                // lightUpRail(-1, 1, 1, addBrightness);
            } else if ( warningNet == 2 ) {
                // brightenedRail = 0;
                // lightUpRail(-1, 0, 1, addBrightness);
            } else if ( warningNet == 3 ) {
                // brightenedRail = 2;
                // lightUpRail(-1, 2, 1, addBrightness);
            } else {
                // brightenedRail = -1;
                // lightUpNet(brightenedNet, addBrightness);
            }

            warningOriginalColor = netColors[ warningNet ];
            // Note: No need to call assignNetColors() here - core 2's showNets() recomputes colors every frame
            requestLedShow( 1 );  // Trigger LED update on core 2
            warningTimer = millis( );
            return warningNet;
        }
    }

    return -1;
}

unsigned long lastWarningTimer = 0;
unsigned long lastHighlightTimer = 0;
unsigned long highlightTimeout = 1800;           // 3 seconds timeout for regular nets
unsigned long persistentHighlightTimeout = 15000; // 15 seconds timeout for rails, DACs, GPIO outputs

unsigned long lastFirstConnectionTimer = 0;

void Highlighting::warnNetTimeout( int clearAll ) {
    // Serial.print("warningTimer = ");
    // Serial.println(warningTimer);
    // Serial.print("warningTimeout = ");
    // Serial.println(warningTimeout);
    // Serial.flush();
    if ( lastWarningTimer == 0 ) {
        lastWarningTimer = millis( );
    }

    if ( lastHighlightTimer == 0 ) {
        lastHighlightTimer = millis( );
    }

    // Check for warning timeout
    if ( warningTimer > 0 && millis( ) - warningTimer > warningTimeout ) {
        // warningTimeout = 0;
        // Serial.println("warningTimer timeout");
        if ( clearAll == 1 ) {
            clearHighlighting( );
        } else {
            // netColors[warningNet] = warningOriginalColor;

            warningNet = -1;
            warningRow = -1;
        }
        lastWarningTimer = millis( );
        warningTimer = 0;

        // Note: No need to call assignNetColors() here - core 2's showNets() recomputes colors every frame
        requestLedShow( 1 );  // Trigger LED update on core 2
    } else {
        lastWarningTimer = millis( ) - lastWarningTimer;
        // Serial.print("lastWarningTimer = ");
        // Serial.println(lastWarningTimer);
        // Serial.flush();
        // warningTimer = millis();
    }

    // Check for highlighted net timeout
    // Use persistent node system to determine timeout duration
    unsigned long currentTimeout = highlightTimeout;

    if (shouldPersistHighlight(brightenedNode) || partLabels.partHighlightActive()) {
        // Persistent nodes (rails, DACs, GPIO outputs) get much longer
        // timeout - and so does an active part focus (the whole-part card
        // deserves reading time; its own 15s hold matches this window)
        currentTimeout = persistentHighlightTimeout;
    }

    if (highlightTimer > 0 && millis() - highlightTimer > currentTimeout) {
        clearHighlighting(); // Clear all highlighting when timeout expires
        highlightTimer = 0;
        lastHighlightTimer = millis();
    }
}

// ============================================================================
// Unified highlight display sink
// ============================================================================
// Every net-highlight reading - probe tap, clickwheel scroll, and the ~40ms
// live updater (checkForReadingChanges) - funnels through these two helpers
// so name resolution and the OLED/Serial formats can never drift apart
// between input sources again.

// Display name for a net: ISENSE fixed labels win (the live and one-shot
// paths used to disagree here), then the user's custom name, then the
// net's own name, then "Net N". buf must outlive the returned pointer.
static const char* netDisplayName( int net, char* buf, size_t bufLen ) {
    if ( currentSenseState.plusConnected && currentSenseState.minusConnected ) {
        if ( net == currentSenseState.plusNet )
            return "I Sense +";
        if ( net == currentSenseState.minusNet )
            return "I Sense -";
    }
    const char* name = globalState.display.getNetName( net );
    if ( name != nullptr && name[ 0 ] != '\0' )
        return name;
    name = globalState.connections.nets[ net ].name;
    if ( name != nullptr && name[ 0 ] != '\0' )
        return name;
    snprintf( buf, bufLen, "Net %d", net );
    return buf;
}

// The net's estimated current (net voltage scan) as a display string.
// ALWAYS returns a value ("0.0 mA" when nothing measurable) so voltage-
// bearing displays show both readings at all times. buf outlives the return.
static const char* netCurrentValue( int net, char* buf, size_t len ) {
#if defined(OG_JUMPERLESS)
    // No per-net current on the OG yet (the net voltage scan is a stub there):
    // no field rather than a fake 0.0 mA (Kevin, 2026-09-25).
    (void)net; (void)buf; (void)len;
    return nullptr;
#else
    snprintf( buf, len, "%.1f mA", netCurrent_mA( net ) );
    return buf;
#endif
}

// Scanned voltage for the highlighted node (or the net's dominant-path
// midpoint) as a display string; nullptr when the scanner has no fresh
// sample. This is what lets PLAIN bridge nets - no ADC/DAC/rail attached -
// show a voltage line: the background scan already measured their nodes.
static const char* netScanVoltageValue( int net, char* buf, size_t len ) {
    float v;
    if ( brightenedNode > 0 && brightenedNode < NODE_VOLTAGE_MAX &&
         nodeVoltageValid( brightenedNode ) ) {
        v = nodeVoltage[ brightenedNode ];
    } else if ( net > 0 && net < NET_CURRENT_INFO_COUNT &&
                netCurrentInfo[ net ].valid ) {
        v = netCurrentInfo[ net ].voltage;
    } else {
        return nullptr;
    }
    snprintf( buf, len, "%.2f V", v );
    return buf;
}

// ---------------------------------------------------------------------------
// Routable UART display helpers. The framing string and the scrolling live
// view used to be spelled out inline in six near-identical copies.
// ---------------------------------------------------------------------------

// "9600 8N1"
static const char* uartConfigText( char* buf, size_t len ) {
    char parityChar;
    switch ( USBSer1.paritytype( ) ) {
    case 1: parityChar = 'O'; break;
    case 2: parityChar = 'E'; break;
    case 3: parityChar = 'M'; break;
    case 4: parityChar = 'S'; break;
    default: parityChar = 'N'; break;
    }
    snprintf( buf, len, "%d %d%c%d", USBSer1.baud( ), USBSer1.numbits( ),
              parityChar, USBSer1.stopbits( ) + 1 );  // API: 0 -> 1 stop bit
    return buf;
}

static const char* uartDirectionName( bool tx, bool rx ) {
    if ( tx && rx )
        return "UART Tx/Rx";
    return tx ? "UART Tx" : "UART Rx";
}

// Repaint the scrolling byte view from scratch: header, then whatever Tx/Rx
// we have. This renderer stays as-is - it streams live bytes into the small
// scrolling text buffer, which the fixed rich layout can't express.
static void uartRefreshLiveView( bool tx, bool rx, const char* txSnapshot,
                                 size_t txLen, const char* rxSnapshot,
                                 size_t rxLen ) {
    char cfg[ 24 ];
    char hdr[ 48 ];
    snprintf( hdr, sizeof( hdr ), "%s %s\n", uartDirectionName( tx, rx ),
              uartConfigText( cfg, sizeof( cfg ) ) );
    OLEDOut.clear( );
    OLEDOut.print( hdr );
    if ( txLen > 0 ) {
        OLEDOut.print( "Tx: " );
        OLEDOut.print( txSnapshot );
        OLEDOut.print( "\n" );
    }
    if ( rxLen > 0 ) {
        OLEDOut.print( "Rx: " );
        OLEDOut.print( rxSnapshot );
        OLEDOut.print( "\n" );
    }
}

// Gate for the rail/DAC click-to-adjust shortcut (dacs.rail_click_adjust):
// 0 = off, 1 = only with an OLED connected (the default - the OLED's
// "adjust?" prompt is what makes the click discoverable), 2 = always.
// All three touch points of the feature check this one predicate - the
// persistent highlight, the button-press claim, and the prompt - so an
// OLED-less board on the default setting behaves exactly as before.
static bool clickAdjustEnabled( void ) {
    int flag = jumperlessConfig.clickwheel.rail_click_adjust;
    return flag == 2 || ( flag == 1 && oled.oledConnected );
}

// The prompt for adjustable readings: shown only while a click would
// actually enter the voltage adjuster (adjustWindowOpen). Lapsed, it is
// blanks as wide as the prompt rather than nullptr: ReadingDisplay centers
// the reading when there is no hint, and the card must not jump when the
// window closes.
static const char* adjustHintText( void ) {
    if ( !clickAdjustEnabled( ) ) return nullptr;
    return adjustWindowOpen( ) ? "adjust?" : "       ";
}

// The two always-made supply slots (special nets 2 and 3): the V5's rails,
// DAC-driven and adjustable, or the OG's 5V / 3V3 header pins, fixed. The
// reading line names and values them by slot so the OG never says "Top Rail
// 0.00 V" for its 5V net (2026-09-25).
static const char* supplySlotName( int slot ) {
#if defined(OG_JUMPERLESS)
    return ( slot == 2 ) ? "5V" : "3V3";
#else
    return ( slot == 2 ) ? "Top Rail" : "Bottom Rail";
#endif
}
static float supplySlotVolts( int slot ) {
#if defined(OG_JUMPERLESS)
    return ( slot == 2 ) ? 5.0f : 3.3f;
#else
    return getDacHardwareVoltage( slot );
#endif
}
static const char* supplyAdjustHint( void ) {
#if defined(OG_JUMPERLESS)
    return nullptr; // nothing to adjust on a fixed supply
#else
    return adjustHintText( );
#endif
}

// Highlight readings label themselves with the currently brightened node.
// The rendering itself lives in ReadingDisplay so measure mode, the voltage
// adjuster and the probe cursor draw the exact same way.
static void showNetReadingRaw( const char* name, const char* value,
                               const char* value2 = nullptr,
                               const char* hint = nullptr ) {
    ReadingDisplay::show( name, brightenedNode, value, value2, hint );
}

// "7447 LT" for the placed part pin sitting on `node`. Matched by NODE,
// never first-pin-on-net - a net carries many parts' pins at once and the
// wrong part's name on the panel is worse than none (Kevin's ruling,
// 2026-08-27). The part NAME is what truncates, never the pin suffix.
static bool partPinHeaderForNode( int node, char* out, size_t outLen ) {
    if ( node < 1 || node > 60 ) return false;
    for ( int i = 0; i < globalState.parts.numParts && i < MAX_PARTS; i++ ) {
        const PartDefinition& p = globalState.parts.parts[ i ];
        if ( !p.placed ) continue;
        for ( int j = 0; j < p.numPins && j < MAX_PART_PINS; j++ ) {
            if ( partPinNode( p, p.pins[ j ] ) != node ) continue;
            const char* pn = p.pins[ j ].name;
            int pinLen = (int)strlen( pn );
            int nameBudget = (int)outLen - 1 - pinLen - 1;
            if ( nameBudget < 1 ) nameBudget = 1;
            snprintf( out, outLen, "%.*s %s", nameBudget, p.name, pn );
            return true;
        }
    }
    return false;
}

// The one funnel every net card passes through. When the brightened node is
// a placed part's pin, the card is re-headed with the part identity so the
// part display and the net display are ONE screen (Kevin, 08:38: a wired
// pin's stop showed "the net display we'd show if it wasn't in a part"):
// header "7447 LT" + row, first value row "GND 0.04 V" - source and value
// combined on one small line, the 13:52 "make it smaller" idiom - with the
// second value row and the hint riding through unchanged. Callers that
// compose their OWN part-pin header (showGpioPinReading) paint through
// showNetReadingRaw instead, so a name is never doubled.
static void showNetReading( const char* name, const char* value,
                            const char* value2 = nullptr,
                            const char* hint = nullptr ) {
    char pinName[ 16 ];
    if ( partPinHeaderForNode( brightenedNode, pinName, sizeof( pinName ) ) ) {
        char detail[ 28 ];
        bool haveName = ( name != nullptr && name[ 0 ] != '\0' );
        bool haveValue = ( value != nullptr && value[ 0 ] != '\0' );
        if ( haveName && haveValue )
            snprintf( detail, sizeof( detail ), "%s %s", name, value );
        else
            snprintf( detail, sizeof( detail ), "%s",
                      haveValue ? value : ( haveName ? name : "" ) );
        ReadingDisplay::show( pinName, brightenedNode, detail, value2, hint );
        return;
    }
    showNetReadingRaw( name, value, value2, hint );
}

// A GPIO on a part pin's net shows BOTH identities (Kevin's ask, 2026-08-27):
// "7400 4Y" as the headline with "GPIO 3 out" + HIGH/LOW on the value lines.
// netSemanticName can't name these nets - they are special-function, and its
// authority gate is right for GND/rails - so the part scan runs here without
// it: this is only ever called from inside a GPIO display branch.
//
// One card for a GPIO whatever it is doing - "in", "out" or "PWM" (Kevin,
// 2026-11-23: "they should all act similarly no matter what they're doing"):
// the same header, the same part-pin identity, the same "options?" tag while
// a click would open the options. `value2` is the PWM card's second row.
static void showGpioCard( int netNum, int gpioIdx, const char* mode,
                          const char* stateString, const char* value2 = nullptr ) {
    char gpioLabel[ 16 ];
    snprintf( gpioLabel, sizeof( gpioLabel ), "GPIO %d %s", gpioIdx + 1, mode );
    char pinName[ 16 ] = "";
    // The FOCUSED pin first, matched by node: with two parts on one net -
    // exactly the 7447-driving-a-7seg board - the net walk below names
    // whichever part the table lists first, which may not be the pin under
    // the cursor. The net walk stays as the fallback for highlights that
    // arrive from the GPIO side (header pad, bare wire), where no node
    // matches but the net still deserves its part identity.
    if ( !partPinHeaderForNode( brightenedNode, pinName, sizeof( pinName ) ) &&
         netNum > 0 && netNum < MAX_NETS &&
         globalState.connections.nets[ netNum ].number == netNum ) {
        pinName[ 0 ] = '\0';
        for ( int i = 0; i < globalState.parts.numParts && i < MAX_PARTS; i++ ) {
            const PartDefinition& p = globalState.parts.parts[ i ];
            if ( !p.placed ) continue;
            bool found = false;
            for ( int j = 0; j < p.numPins && j < MAX_PART_PINS; j++ ) {
                int node = partPinNode( p, p.pins[ j ] );
                if ( node < 1 || node > 60 ) continue;
                if ( !netHasNode( netNum, node ) ) continue;
                const char* pn = p.pins[ j ].name;
                int pinLen = (int)strlen( pn );
                int nameBudget = (int)sizeof( pinName ) - 1 - pinLen - 1;
                if ( nameBudget < 1 ) nameBudget = 1;
                snprintf( pinName, sizeof( pinName ), "%.*s %s", nameBudget,
                          p.name, pn );
                found = true;
                break;
            }
            if ( found ) break;
        }
    }
    // Raw paints on purpose: the header is already the part pin (or
    // deliberately not one), and the re-heading funnel would double it.
    // The hint is the click window's ONLY affordance (the rails' "adjust?"
    // idiom): "options?" appears while a click would open the carousel and
    // vanishes when the window lapses - checkForReadingChanges forces a
    // repaint on both transitions.
    const char* hint = gpioClickWindowOpen( ) ? "options?" : nullptr;
    if ( pinName[ 0 ] != '\0' ) {
        // The part pin has the header, so the GPIO's own name takes the
        // first row. With two values (PWM) the first rides beside the name
        // - "GPIO 2  35.0 Hz" - and the short one keeps the tag's row to
        // itself: a long row runs under "options?".
        char first[ 28 ];
        if ( value2 != nullptr ) {
            snprintf( first, sizeof( first ), "GPIO %d  %s", gpioIdx + 1, stateString );
            showNetReadingRaw( pinName, first, value2, hint );
        } else {
            showNetReadingRaw( pinName, gpioLabel, stateString, hint );
        }
    } else {
        char name[ 16 ];
        if ( netSemanticName( netNum, gpioIdx, name, sizeof( name ) ) )
            showNetReadingRaw( name, stateString, value2, hint );   // the I2C "GPIO N SCL" form
        else
            showNetReadingRaw( gpioLabel, stateString, value2, hint );
    }
}

static void showGpioPinReading( int netNum, int gpioIdx, bool isOutput,
                                const char* stateString ) {
    showGpioCard( netNum, gpioIdx, isOutput ? "out" : "in", stateString );
}

// A pin running PWM: "GPIO 1 PWM" over the frequency and the duty cycle, each
// on its own row so both read at a glance (it was one line, "1000 Hz  50%",
// in whatever small cut still fitted). The frequency is the editor's own
// readout with its unit spelled out: "440 Hz", "1.000 kHz", "75.00 MHz" -
// the frequency really on the pin (gpioPwmRealFrequency), not the request.
static void showGpioPwmReading( int netNum, int gpioIdx ) {
    char freq[ 16 ];
    pwmFreqFormat( gpioPwmRealFrequency( gpioIdx ), freq, sizeof( freq ) - 4 );
    size_t n = strlen( freq );
    char prefix = ( n > 0 && ( freq[ n - 1 ] == 'k' || freq[ n - 1 ] == 'M' ) )
                      ? freq[ n - 1 ]
                      : '\0';
    if ( prefix != '\0' ) {
        n--;
    }
    snprintf( freq + n, sizeof( freq ) - n, prefix ? " %cHz" : " Hz", prefix );
    char duty[ 8 ];
    snprintf( duty, sizeof( duty ), "%d%%",
              (int)( gpioPWMDutyCycle[ gpioIdx ] * 100.0f + 0.5f ) );
    showGpioCard( netNum, gpioIdx, "PWM", freq, duty );
}

// The rail/DAC-on-a-part-pin display (Kevin, 12:53: "when we highlight the
// E pin, it's just showing the rail thing, we need the same thing as the
// gpio") is no longer a special case: the showNetReading funnel above
// re-heads EVERY net card - rails, DACs, GND, ADC, plain nets, I sense -
// with the node-matched part pin, so the rail/DAC branches below just call
// it like everyone else.

int Highlighting::highlightNets( int probeReading, int encoderNetHighlighted, int print ) {
    // Serial.print("justReadProbe = ");
    // Serial.println(probeReading);
    // delay(100);

    //  Serial.println("probeReading: ");
    //  Serial.println(probeReading);
    //  Serial.flush();

    int netHighlighted;

    if ( encoderNetHighlighted > 0 ) {

        netHighlighted = encoderNetHighlighted;

    } else {

        netHighlighted = brightenNet( probeReading );
        // A probe tap is a fresh gesture: the part card yields the panel to
        // the tapped net (otherwise the checkForReadingChanges part-focus
        // gate would mute the tap's live readings for the rest of the hold).
        // EXCEPT a tap on the focused part's own pins - the inspect listener
        // owns that display, and racing it here would drop the pin dots.
        if ( netHighlighted > 0 && partLabels.partHighlightActive( ) ) {
            bool onFocusedPart = false;
            int hp = partLabels.partHighlightPart( );
            if ( hp >= 0 && hp < globalState.parts.numParts ) {
                const PartDefinition& fp = globalState.parts.parts[ hp ];
                for ( int j = 0; j < fp.numPins && j < MAX_PART_PINS; j++ ) {
                    if ( partPinNode( fp, fp.pins[ j ] ) == probeReading ) {
                        onFocusedPart = true;
                        break;
                    }
                }
            }
            if ( !onFocusedPart ) partLabels.clearPartHighlight( );
        }
    }

    auto& sensePrintInitialized   = g_readingGuards.sensePrintInitialized;
    auto& lastSenseNetPrinted     = g_readingGuards.lastSenseNetPrinted;
    auto& lastSenseCurrentPrinted = g_readingGuards.lastSenseCurrentPrinted;
    auto& lastSenseVoltagePrinted = g_readingGuards.lastSenseVoltagePrinted;
    auto& lastSenseUpdatePrinted  = g_readingGuards.lastSenseUpdatePrinted;

    // if ( !currentSenseState.plusConnected || !currentSenseState.minusConnected ) {
    //     sensePrintInitialized = false;
    //     lastSenseNetPrinted = -1;
    // }

    if ( netHighlighted > 0 ) {

        highlightedOriginalColor = netColors[ netHighlighted ];
        highlightedNet = netHighlighted;

        // Start the highlight timer
        highlightTimer = millis( );

        // Serial.print("netHighlighted = ");
        // Serial.println(netHighlighted);
        if ( print == 1 ) {
            // No serial pre-clear here: ReadingDisplay clears the line as part
            // of every print, and blanking it for branches that print nothing
            // just threw away the reading still shown on the OLED.
            oled.setTextSize( 1 );
        }
        clearColorOverrides( 1, 1, 0 );
        brightenedRail = -1;
        if ( netHighlighted == 1 ) {
            // GND: rail flag only - the reading falls through to the default
            // branch below so GND prints its scanned V/mA (with the row
            // label) like any plain net. The old name-only "GND" case here
            // was the leftover highlighting path: it flashed a bare "GND"
            // for the ~140ms until checkForReadingChanges' first repaint.
            brightenedRail = 1;
        }
        // The clickwheel scrolls rows WITHIN one net, so the reading
        // branches below reprint on a row change too - the header's node
        // label reads brightenedNode at print time, and a net-only guard
        // left it stale while the brightening moved along the rows.
        auto& lastPrintedRowNode = g_readingGuards.lastPrintedRowNode;
        bool printedRowChanged = ( lastPrintedRowNode != brightenedNode );
        // Snapshot of the reprint gate the default branch's reading branches
        // all test, taken before any of them moves lastPrintedNet - the
        // trailing flush at the end of the switch is out of their scope and
        // has to be gated on the same thing they are.
        bool defaultBranchPrints = ( print == 1 &&
                                     ( lastPrintedNet != netHighlighted || printedRowChanged ) );
        // NOTE: lastPrintedNet is deliberately NOT cleared here anymore.
        // Clearing it every call re-pushed the OLED on every loop while the
        // probe tip was held on a net. Net changes reprint below; value
        // changes are the live updater's job (checkForReadingChanges);
        // clearHighlighting() resets it so a re-tap after timeout reprints.
        switch ( netHighlighted ) {
        case 0:
            break;
        case 2:
            if ( lastPrintedNet != netHighlighted || printedRowChanged ) {
                lastPrintedNet = netHighlighted;
                if ( print == 1 ) {
                    char value[ 28 ];
                    // Hardware truth, not the persisted value: a save=0 write
                    // (the guide's rail restore) moves the rail without
                    // touching globalState.power.
                    snprintf( value, sizeof( value ), "%0.2f V", supplySlotVolts( 2 ) );
                    char curBuf[ 16 ];
                    showNetReading( supplySlotName( 2 ), value, netCurrentValue( netHighlighted, curBuf, sizeof( curBuf ) ), supplyAdjustHint( ) );
                }
            }
            brightenedRail = 0;
            break;
        case 3:
            if ( lastPrintedNet != netHighlighted || printedRowChanged ) {
                lastPrintedNet = netHighlighted;
                if ( print == 1 ) {
                    char value[ 28 ];
                    snprintf( value, sizeof( value ), "%0.2f V", supplySlotVolts( 3 ) );
                    char curBuf[ 16 ];
                    showNetReading( supplySlotName( 3 ), value, netCurrentValue( netHighlighted, curBuf, sizeof( curBuf ) ), supplyAdjustHint( ) );
                }
            }
            brightenedRail = 2;
            break;
        case 4:
            if ( lastPrintedNet != netHighlighted || printedRowChanged ) {

                DACcolorOverride0 = -2;
                DACcolorOverride1 = 0x000000;
                if ( print == 1 ) {
                    char value[ 28 ];
                    snprintf( value, sizeof( value ), "%0.2f V", getDacVoltage( 0 ) );
                    char curBuf[ 16 ];
                    showNetReading( "DAC 0", value, netCurrentValue( netHighlighted, curBuf, sizeof( curBuf ) ), adjustHintText( ) );
                }
                lastPrintedNet = netHighlighted;
            }
            break;
        case 5:
            if ( lastPrintedNet != netHighlighted || printedRowChanged ) {

                DACcolorOverride0 = 0x000000;
                DACcolorOverride1 = -2;
                if ( print == 1 ) {
                    char value[ 28 ];
                    snprintf( value, sizeof( value ), "%0.2f V", getDacVoltage( 1 ) );
                    char curBuf[ 16 ];
                    showNetReading( "DAC 1", value, netCurrentValue( netHighlighted, curBuf, sizeof( curBuf ) ), adjustHintText( ) );
                }
                lastPrintedNet = netHighlighted;
            }
            break;
        default: {

            // Serial.print("  \t ");
            int specialPrint = 0;

            // Detect alternate functions on this net
            bool uartTxOnNet = false;
            bool uartRxOnNet = false;
            bool i2cOnNet = false;
            bool pwmOnNet = false;
            int functionOnNetIndex = -1; // any other function index 0..9
            if ( netHighlighted > 0 ) {
                // gpio indices 8 and 9 correspond to UART TX (pin 0) and RX (pin 1)
                if ( gpioNet[ 8 ] == netHighlighted && routableGpioFunction( 8 ) == GPIO_FUNC_UART ) {
                    uartTxOnNet = true;
                }
                if ( gpioNet[ 9 ] == netHighlighted && routableGpioFunction( 9 ) == GPIO_FUNC_UART ) {
                    uartRxOnNet = true;
                }
                // I2C can be on any pins configured as I2C and tied to this net
                for ( int i = 0; i < 10; i++ ) {
                    if ( gpioNet[ i ] == netHighlighted ) {
                        if ( gpio_get_function( gpioDef[ i ][ 0 ] ) == GPIO_FUNC_I2C ) {
                            i2cOnNet = true;
                            functionOnNetIndex = i;
                            break;
                        } else if ( gpio_get_function( gpioDef[ i ][ 0 ] ) == GPIO_FUNC_PWM ) {
                            pwmOnNet = true;
                            functionOnNetIndex = i;
                            break;
                        } else if ( gpio_get_function( gpioDef[ i ][ 0 ] ) != GPIO_FUNC_SIO ) {
                            functionOnNetIndex = i; // some other function
                        }
                    }
                }
            }

            // A pin running PWM is a PWM pin whichever way it is driven: the
            // slow (timer) kind leaves the mux on SIO and used to fall
            // through to the plain output card.
            {
                int pwmIdx = pwmGpioOnNet( netHighlighted );
                if ( pwmIdx >= 0 && !i2cOnNet ) {
                    pwmOnNet = true;
                    functionOnNetIndex = pwmIdx;
                }
            }

            int adc = anyAdcConnected( netHighlighted );
            int gpioInputNumber = anyGpioInputConnected( netHighlighted );
            int gpioOutputNumber = anyGpioOutputConnected( netHighlighted );

            // Serial.print("adc = ");
            // Serial.println(adc);
            // Serial.print("gpioInputNumber = ");
            // Serial.println(gpioInputNumber);
            // Serial.print("gpioOutputNumber = ");
            // Serial.println(gpioOutputNumber);

            bool currentSenseNetActive =
                currentSenseState.plusConnected && currentSenseState.minusConnected;
            bool isCurrentSenseNet =
                currentSenseNetActive &&
                (netHighlighted == currentSenseState.plusNet ||
                 netHighlighted == currentSenseState.minusNet);

            if ( isCurrentSenseNet ) {

                int showVoltage = 0;
                

                float current = currentSenseState.filteredCurrent_mA;
                float voltage = currentSenseState.busVoltage_V;
                unsigned long updated = currentSenseState.lastUpdatedMs;
                int direction = currentSenseState.currentDirection;

                bool shouldPrint = false;
                if ( !sensePrintInitialized || lastSenseNetPrinted != netHighlighted ||
                     printedRowChanged ) {
                    shouldPrint = true;
                } else if ( fabsf( current - lastSenseCurrentPrinted ) > 0.05f ||
                            fabsf( voltage - lastSenseVoltagePrinted ) > 0.02f ) {
                    shouldPrint = true;
                }

                if ( print == 1 && shouldPrint ) {
                    (void)direction;
                    char nameBuffer[ 16 ];
                    const char* baseName = netDisplayName( netHighlighted, nameBuffer, sizeof( nameBuffer ) );
                    char vBuf[ 16 ];
                    char value[ 16 ];
                    snprintf( vBuf, sizeof( vBuf ), "%.2f V", voltage );
                    snprintf( value, sizeof( value ), "%+.2f mA", current );
                    showNetReading( baseName, vBuf, value );

                    lastSenseCurrentPrinted = current;
                    lastSenseVoltagePrinted = voltage;
                    lastSenseUpdatePrinted = updated;
                    lastSenseNetPrinted = netHighlighted;
                    sensePrintInitialized = true;
                    lastPrintedNet = netHighlighted;
                } else if ( print == 1 ) {
                    lastPrintedNet = netHighlighted;
                }

                specialPrint = 1;

             } else 
            if ( uartTxOnNet || uartRxOnNet ) {

                    // Keep small persistent buffers so we can append only new bytes
                auto& prevTx    = g_readingGuards.prevTx;
                auto& prevTxLen = g_readingGuards.prevTxLen;
                auto& prevRx    = g_readingGuards.prevRx;
                auto& prevRxLen = g_readingGuards.prevRxLen;

                // Snapshot buffers (small)
                char txSnapshot[64];
                char rxSnapshot[64];

                size_t txLen = AsyncPassthrough::getLastUsbToUartSnapshot(txSnapshot, sizeof(txSnapshot));
                size_t rxLen = AsyncPassthrough::getLastUartRxSnapshot(rxSnapshot, sizeof(rxSnapshot));
                // Serial.print("txLen = ");
                // Serial.println(txLen);
                // Serial.print("rxLen = ");
                // Serial.println(rxLen);
                // Serial.print("txSnapshot = ");
                // Serial.println(txSnapshot);
                // Serial.print("rxSnapshot = ");
                // Serial.println(rxSnapshot);
                // Serial.flush();

                // If there's no data at all, fall back to the previous behavior (show UART config)
                bool haveLiveData = (txLen > 0) || (rxLen > 0);

                if ( lastPrintedNet != netHighlighted ) {
                    // first time highlight -> reset previous-tracking
                    prevTxLen = prevRxLen = 0;
                    prevTx[0] = '\0';
                    prevRx[0] = '\0';

                    if ( print == 1 ) {
                        // Encoder-driven highlights show only static UART
                        // info. Callers signal "probe/node" with <= 0
                        // (Probing's connect cursor passes 0; the old
                        // `!= -1` test misclassified it as encoder).
                        bool calledFromEncoder = ( encoderNetHighlighted > 0 );

                        if ( calledFromEncoder || !haveLiveData ) {
                            // No live data OR encoder-driven highlight -> the
                            // static config reads like any other net's display.
                            char cfg[ 24 ];
                            showNetReading( uartDirectionName( uartTxOnNet, uartRxOnNet ),
                                            uartConfigText( cfg, sizeof( cfg ) ) );
                        } else {
                            // Live data available — header only; the bytes are
                            // appended by checkForReadingChanges().
                            uartRefreshLiveView( uartTxOnNet, uartRxOnNet, txSnapshot, 0,
                                                 rxSnapshot, 0 );
                        }
                    }
                    lastPrintedNet = netHighlighted;
                } else {
                    // already highlighted -> if live data, append only the new bytes
                    if ( print == 1 && haveLiveData ) {
                        // TX: append any new suffix
                        if ( txLen > prevTxLen ) {
                            // if the previous content matches the start of the new snapshot, append the remainder
                            if ( prevTxLen == 0 || memcmp(prevTx, txSnapshot, prevTxLen) == 0 ) {
                                OLEDOut.print(&txSnapshot[prevTxLen]);
                            } else {
                                // content diverged or wrapped — full refresh
                                uartRefreshLiveView( uartTxOnNet, uartRxOnNet, txSnapshot,
                                                     txLen, rxSnapshot, rxLen );
                            }
                        } else if ( txLen < prevTxLen ) {
                            // wrapped/shortened -> full refresh
                            uartRefreshLiveView( uartTxOnNet, uartRxOnNet, txSnapshot, txLen,
                                                 rxSnapshot, rxLen );
                        }

                        // RX: same logic
                        if ( rxLen > prevRxLen ) {
                            if ( prevRxLen == 0 || memcmp(prevRx, rxSnapshot, prevRxLen) == 0 ) {
                                OLEDOut.print(&rxSnapshot[prevRxLen]);
                            } else {
                                uartRefreshLiveView( uartTxOnNet, uartRxOnNet, txSnapshot,
                                                     txLen, rxSnapshot, rxLen );
                            }
                        } else if ( rxLen < prevRxLen ) {
                            uartRefreshLiveView( uartTxOnNet, uartRxOnNet, txSnapshot, txLen,
                                                 rxSnapshot, rxLen );
                        }

                        // Update prev buffers (store full snapshot)
                        prevTxLen = txLen > sizeof(prevTx)-1 ? sizeof(prevTx)-1 : txLen;
                        if ( prevTxLen ) { memcpy(prevTx, txSnapshot, prevTxLen); prevTx[prevTxLen] = '\0'; }
                        else prevTx[0] = '\0';

                        prevRxLen = rxLen > sizeof(prevRx)-1 ? sizeof(prevRx)-1 : rxLen;
                        if ( prevRxLen ) { memcpy(prevRx, rxSnapshot, prevRxLen); prevRx[prevRxLen] = '\0'; }
                        else prevRx[0] = '\0';
                    }
                }
                specialPrint = 1;

            } else if ( i2cOnNet ) {

                if ( lastPrintedNet != netHighlighted || printedRowChanged ) {
                    if ( print == 1 ) {
                        // Simple I2C label without scanning
                        const char* line = "I2C";
                        if ( functionOnNetIndex >= 0 ) {
                            int pin = gpioDef[ functionOnNetIndex ][ 0 ];
                            if ( pin == jumperlessConfig.top_oled.sda_pin ) {
                                line = "I2C  SDA";
                            } else if ( pin == jumperlessConfig.top_oled.scl_pin ) {
                                line = "I2C  SCL";
                            }
                        }
                        char value[ 16 ];
                        snprintf( value, sizeof( value ), "%d KHz", i2cSpeed / 1000 );
                        showNetReading( line, value );
                    }
                    lastPrintedNet = netHighlighted;
                }
                specialPrint = 1;

            } else if ( pwmOnNet ) {

                if ( lastPrintedNet != netHighlighted || printedRowChanged ) {
                    // The logo's GPIO pads light for a PWM pin as they do
                    // for an input or an output (a pin below 10 Hz used to
                    // get this from the output branch).
                    GPIOcolorOverride0 = -2;
                    GPIOcolorOverride1 = -2;
                    logoOverrideMap[ 4 ].colorOverride = logoOverrideMap[ 4 ].defaultOverride;
                    logoOverrideMap[ 5 ].colorOverride = logoOverrideMap[ 5 ].defaultOverride;
                    logoOverriden = true;
                    if ( print == 1 ) {
                        showGpioPwmReading( netHighlighted, functionOnNetIndex );
                    }
                    lastPrintedNet = netHighlighted;
                }
                specialPrint = 1;

            } else if ( functionOnNetIndex != -1 ) {

                if ( lastPrintedNet != netHighlighted || printedRowChanged ) {
                    if ( print == 1 ) {
                        // Pin-aware function name lookup
                        gpio_function_t fun = gpio_get_function( gpioDef[ functionOnNetIndex ][ 0 ] );
                        uint gpioPin = gpioDef[ functionOnNetIndex ][ 0 ];

                        int TxRx = 0;
                        if ( fun == GPIO_FUNC_UART ) {
                            if ( gpioPin == 0 ) {
                                TxRx = 1; // UART Tx
                            } else if ( gpioPin == 1 ) {
                                TxRx = 2; // UART Rx
                            }
                        }
                        // Serial.print(AsyncPassthrough::uartReceived[AsyncPassthrough::uartReceivedHead]);
                        // gpio_function_t fun = routableGpioFunction( functionOnNetIndex );
                        // Serial.print( "Function: " );
                        // Serial.print( fun );
                        // Serial.print( " on GPIO " );
                        // Serial.print( gpioDef[ functionOnNetIndex ][ 0 ] );
                        // Serial.print( "   " );
                        // Serial.print( "Function name: " );
                        // Serial.print( gpio_function_name_for_pin( gpioDef[ functionOnNetIndex ][ 0 ], fun ) );
                        // Serial.print("\t" );
                        // Serial.print("functionOnNetIndex: ");
                        // Serial.print(functionOnNetIndex);
                        // Serial.flush( );


                        
                        const char* fname = gpio_function_name_for_pin( gpioPin, fun );
                        showNetReading( fname, "" );
                    }
                    lastPrintedNet = netHighlighted;
                }
                specialPrint = 1;

            } else if ( ( adc != -1 || gpioInputNumber != -1 || gpioOutputNumber != -1 ) ) {

                if ( lastPrintedNet != netHighlighted || printedRowChanged ) {

                    if ( adc != -1 ) {
                        ADCcolorOverride0 = -2;
                        ADCcolorOverride1 = -2;
                        logoOverrideMap[ 0 ].colorOverride = logoOverrideMap[ 0 ].defaultOverride;
                        logoOverrideMap[ 1 ].colorOverride = logoOverrideMap[ 1 ].defaultOverride;
                        logoOverriden = true;
                        if ( print == 1 ) {
                            float adcV = readAdcVoltage( adc, 32 ); // one read, not two
                            char name[ 12 ];
                            char value[ 28 ];
                            snprintf( name, sizeof( name ), "ADC %d", adc );
                            snprintf( value, sizeof( value ), "%0.2f V", adcV );
                            char curBuf[ 16 ];
                            showNetReading( name, value, netCurrentValue( netHighlighted, curBuf, sizeof( curBuf ) ) );
                        }
                        specialPrint = 1;
                    }

                    if ( gpioInputNumber != -1 ) {
                        GPIOcolorOverride0 = -2;
                        GPIOcolorOverride1 = -2;
                        logoOverrideMap[ 4 ].colorOverride = logoOverrideMap[ 4 ].defaultOverride;
                        logoOverrideMap[ 5 ].colorOverride = logoOverrideMap[ 5 ].defaultOverride;
                        logoOverriden = true;
                        if ( print == 1 ) {
                            // Same source the ~40ms live updater reads
                            // (gpioReading[], which encodes 2 = floating) -
                            // the one-shot used gpioReadWithFloating() and
                            // the two could disagree on first show.
                            int gpioInputState = gpioReading[ gpioInputNumber ];
                            const char* stateString =
                                ( gpioInputState == 0 )   ? "LOW"
                                : ( gpioInputState == 1 ) ? "HIGH"
                                : ( gpioInputState == 2 ) ? "FLOAT" // FLOATING overlapped the "options?" tag
                                                          : "?";
                            showGpioPinReading( netHighlighted, gpioInputNumber,
                                                false, stateString );
                        }
                        specialPrint = 1;
                    }

                    if ( gpioOutputNumber != -1 ) {
                        GPIOcolorOverride0 = -2;
                        GPIOcolorOverride1 = -2;
                        logoOverrideMap[ 4 ].colorOverride = logoOverrideMap[ 4 ].defaultOverride;
                        logoOverrideMap[ 5 ].colorOverride = logoOverrideMap[ 5 ].defaultOverride;
                        logoOverriden = true;
                        if ( print == 1 ) {
                            int gpioOutputState = gpio_get_out_level( gpioDef[ gpioOutputNumber ][ 0 ] );
                            showGpioPinReading( netHighlighted, gpioOutputNumber,
                                                true, gpioOutputState ? "HIGH" : "LOW" );
                        }
                        specialPrint = 1;
                    }
                }
            } else {
                if ( netHighlighted > 0 ) {
                    // Reprint on net OR row change (the encoder scrolls
                    // rows within one net), NOT on every pass: this branch
                    // was the only one without a lastPrintedNet guard, so a
                    // held probe tip re-pushed "Net N / row X" every service
                    // loop and stomped the live updater's voltage/current
                    // line whenever the scan current happened to read 0.
                    if ( print == 1 && ( lastPrintedNet != netHighlighted ||
                                         printedRowChanged ) ) {
                        char nameBuffer[ 16 ];
                        char nodePin[ 16 ];
                        const char* baseName;
                        if ( partPinHeaderForNode( brightenedNode, nodePin, sizeof( nodePin ) ) )
                            // showNetReading re-heads with THIS pin - and
                            // netSemanticName's first-pin-on-net walk could
                            // name a DIFFERENT part sharing the net, putting
                            // "7SEG52 S4 0.31 V" under a "7447 D" header
                            baseName = netDisplayName( netHighlighted, nameBuffer, sizeof( nameBuffer ) );
                        else if ( netSemanticName( netHighlighted, -1, nameBuffer, sizeof( nameBuffer ) ) )
                            baseName = nameBuffer;   // a placed part's pin label
                        else
                            baseName = netDisplayName( netHighlighted, nameBuffer, sizeof( nameBuffer ) );

                        // Row shows in the sink's header (right side); the
                        // value lines are the SCANNED node voltage (plain
                        // nets have one too - the background scan measured
                        // it) and the net's estimated current.
                        char vBuf[ 16 ];
                        char curBuf[ 16 ];
                        showNetReading( baseName,
                                        netScanVoltageValue( netHighlighted, vBuf, sizeof( vBuf ) ),
                                        netCurrentValue( netHighlighted, curBuf, sizeof( curBuf ) ) );
                    }
                }
                if ( specialPrint == 0 ) {
                    // Serial.println();
                }
            }
            lastPrintedNet = netHighlighted;
        }
            if ( defaultBranchPrints ) {
                Serial.flush( );
            }
        }
        // One row-label latch for every reading branch above. The UART live
        // stream view deliberately ignores row changes (it has no node
        // label), so a scroll within a UART net just skips the reprint.
        if ( print == 1 ) {
            lastPrintedRowNode = brightenedNode;
        }
    }
    // requestLedShow( 1 );

    // Serial.println("netHighlighted: ");
    // Serial.println(netHighlighted);
    // Serial.flush();

    return netHighlighted;
}

int Highlighting::checkForReadingChanges( void ) {
    // Previous-value latches (see LiveReadingGuards above)
    auto& prevAdcReading      = g_readingGuards.prevAdcReading;
    auto& prevGpioInputState  = g_readingGuards.prevGpioInputState;
    auto& prevGpioOutputState = g_readingGuards.prevGpioOutputState;
    auto& prevDacVoltage      = g_readingGuards.prevDacVoltage;
    auto& prevRailVoltage     = g_readingGuards.prevRailVoltage;
    auto& lastMeasuredNet     = g_readingGuards.lastMeasuredNet;
    auto& lastUpdateTime      = g_readingGuards.lastUpdateTime;

    // GPIO click window hint: the card's "options?" tag rides the reading
    // (showGpioPinReading), so the window's open/close transitions must
    // repaint even though the pin state itself didn't change. Forcing the
    // prev-state latches makes the next pass here (<= 40 ms) repaint;
    // ReadingDisplay's dedupe keys on the hint, so the same reading with a
    // different hint still reaches the panel. Function-local static on
    // purpose - this is a transition edge, not a repaint guard
    // resetReadingState() needs to reach.
    static bool s_prevGpioWindowOpen = false;
    bool gpioWindowOpenNow = gpioClickWindowOpen( );
    if ( gpioWindowOpenNow != s_prevGpioWindowOpen ) {
        s_prevGpioWindowOpen = gpioWindowOpenNow;
        prevGpioInputState = -1;
        prevGpioOutputState = -1;
        g_readingGuards.prevPwmFreq = kNoReading;
    }

    // The adjust window's hint, the same way: "adjust?" leaves the rail /
    // DAC card when the window lapses (and returns when a re-tap reopens
    // it) with the voltage unchanged, so force those branches' next repaint.
    static bool s_prevAdjustWindowOpen = false;
    bool adjustWindowOpenNow = adjustWindowOpen( );
    if ( adjustWindowOpenNow != s_prevAdjustWindowOpen ) {
        s_prevAdjustWindowOpen = adjustWindowOpenNow;
        prevRailVoltage = kNoReading;
        prevDacVoltage = kNoReading;
    }

    // UART live-display state (small persistent buffers, display-only)
    auto& prevUartTx    = g_readingGuards.prevUartTx;
    auto& prevUartTxLen = g_readingGuards.prevUartTxLen;
    auto& prevUartRx    = g_readingGuards.prevUartRx;
    auto& prevUartRxLen = g_readingGuards.prevUartRxLen;

    // Don't update too frequently
    unsigned long currentTime = millis( );
    // NOTE: removed the 50ms early-exit so checkForReadingChanges() evaluates
    // the UART snapshot and other sensors every time it's called by the service loop.

    // While a PART has focus AND the card owns the panel (highlightedNet
    // parked), the live net reading must not repaint "Net N" over it
    // (Kevin's bench, 2026-08-27: the card lasted seconds before a net
    // reading stomped it). A part-pin focus that deliberately handed the
    // panel to a special net - a GPIO pin wants its live HIGH/LOW and the
    // click-to-toggle feedback - sets highlightedNet and passes through.
    // A pin on a rail or GND keeps the card too - its footer names the
    // rail (Kevin, 2026-09-07) - with highlightedNet set so the wheel click
    // still opens the adjuster; the rail's live readout must not repaint
    // over it either.
    if ( partLabels.partHighlightActive( ) && highlightedNet <= 3 ) {
        showReadingNet = -1;
        lastMeasuredNet = -1;
        return -1;
    }

    // Update showReadingNet to track brightenedNet (but don't clear on timeout)
    if ( brightenedNet > 0 ) {
        showReadingNet = brightenedNet;
    }

    // Check if there's a net to show readings for
    if ( showReadingNet <= 0 ) {
        lastMeasuredNet = -1;
        return -1;
    }

    // Estimated current shown alongside voltages (ADC/DAC/rail branches
    // below); tracked so a current change alone also refreshes the display.
    auto& prevShownCurrent = g_readingGuards.prevShownCurrent;

    // Reset stored values if we switched to a different net
    if ( lastMeasuredNet != showReadingNet ) {
        prevAdcReading = kNoReading;
        prevGpioInputState = -1;
        prevGpioOutputState = -1;
        g_readingGuards.prevPwmFreq = kNoReading;
        prevDacVoltage = kNoReading;
        prevRailVoltage = kNoReading;
        prevShownCurrent = kNoReading;

        // Reset UART live-display state when net changes
        prevUartTxLen = 0; prevUartTx[0] = '\0';
        prevUartRxLen = 0; prevUartRx[0] = '\0';

        lastMeasuredNet = showReadingNet;
        lastUpdateTime = currentTime;
        return -1;
    }

    bool displayUpdated = false;
    char valueString[ 30 ];

    // Check for ADC measurements
    int adcChannel = anyAdcConnected( showReadingNet );
    if ( adcChannel != -1 ) {
        float currentAdcReading = readAdcVoltage( adcChannel, 64 );
        float estCurrent = netCurrent_mA( showReadingNet );

        if ( fabs( currentAdcReading - prevAdcReading ) > 0.009 ||
             fabs( estCurrent - prevShownCurrent ) > 0.1f ) {
            prevAdcReading = currentAdcReading;
            prevShownCurrent = estCurrent;

            char name[ 12 ];
            snprintf( name, sizeof( name ), "ADC %d", adcChannel );
            snprintf( valueString, sizeof( valueString ), "%0.2f V", currentAdcReading );
            char curBuf[ 16 ];
            showNetReading( name, valueString, netCurrentValue( showReadingNet, curBuf, sizeof( curBuf ) ) );

            displayUpdated = true;
        }
        showReadingRow = showReadingNet;
    }

    // A pin running PWM owns its card - frequency and duty - whether the
    // hardware slice or the slow timer drives it. Not the in / out card
    // (below 10 Hz that repainted HIGH / LOW on every flip), and not the
    // plain net view, which used to replace the PWM card at the first scan
    // reading that moved.
    int pwmIdx = pwmGpioOnNet( showReadingNet );
    if ( pwmIdx >= 0 ) {
        float f = gpioPWMFrequency[ pwmIdx ];
        float d = gpioPWMDutyCycle[ pwmIdx ];
        if ( f != g_readingGuards.prevPwmFreq || d != g_readingGuards.prevPwmDuty ) {
            g_readingGuards.prevPwmFreq = f;
            g_readingGuards.prevPwmDuty = d;
            showGpioPwmReading( showReadingNet, pwmIdx );
            displayUpdated = true;
        }
        showReadingRow = showReadingNet;
    }

    // Check for GPIO input
    int gpioInputNumber = ( pwmIdx >= 0 ) ? -1 : anyGpioInputConnected( showReadingNet );
    if ( gpioInputNumber != -1 ) {
        int currentGpioInputState = gpioReading[ gpioInputNumber ];

        // Update if state changed
        if ( currentGpioInputState != prevGpioInputState ) {
            prevGpioInputState = currentGpioInputState;

            const char* stateString =
                ( currentGpioInputState == 0 )   ? "LOW"
                : ( currentGpioInputState == 1 ) ? "HIGH"
                : ( currentGpioInputState == 2 ) ? "FLOAT"
                                                 : "?";
            showGpioPinReading( showReadingNet, gpioInputNumber, false, stateString );

            displayUpdated = true;
        }
        showReadingRow = showReadingNet;
    }

    // Check for GPIO output
    int gpioOutputNumber = ( pwmIdx >= 0 ) ? -1 : anyGpioOutputConnected( showReadingNet );
    if ( gpioOutputNumber != -1 ) {
        int currentGpioOutputState = gpio_get_out_level( gpioDef[ gpioOutputNumber ][ 0 ] );

        // Update if state changed
        if ( currentGpioOutputState != prevGpioOutputState ) {
            prevGpioOutputState = currentGpioOutputState;

            showGpioPinReading( showReadingNet, gpioOutputNumber, true,
                                currentGpioOutputState ? "HIGH" : "LOW" );

            displayUpdated = true;
        }
        showReadingRow = showReadingNet;
    }

    // --- UART live display: update OLED while this net stays highlighted ---
    // Top level on purpose: this used to be nested inside the GPIO-output
    // branch, so a pure UART net (whose pins are FUNC_UART, not SIO outputs)
    // never got its live Tx/Rx stream here.
    bool uartTxOnNet = false;
    bool uartRxOnNet = false;
    {
        if ( showReadingNet > 0 ) {
            if ( gpioNet[ 8 ] == showReadingNet && routableGpioFunction( 8 ) == GPIO_FUNC_UART ) uartTxOnNet = true;
            if ( gpioNet[ 9 ] == showReadingNet && routableGpioFunction( 9 ) == GPIO_FUNC_UART ) uartRxOnNet = true;
        }

        if ( uartTxOnNet || uartRxOnNet ) {
            // Ensure a static header exists for this highlighted net (printed once)
            if ( lastPrintedNet != showReadingNet ) {
                // Stays on the plain renderer: the scrolling byte view below
                // writes into the small-text buffer right after this.
                char cfg[ 24 ];
                char oledHeader[ 48 ];
                snprintf( oledHeader, sizeof( oledHeader ), "%s\n%s",
                          uartDirectionName( uartTxOnNet, uartRxOnNet ),
                          uartConfigText( cfg, sizeof( cfg ) ) );
                oled.clear();
                oled.clearPrintShow(oledHeader, 2, true, true, true);
                lastPrintedNet = showReadingNet;
            }

            // Always poll snapshots and append any newly-arrived bytes, then consume them
            char txSnapshot[64];
            char rxSnapshot[64];
            size_t txLen = AsyncPassthrough::getLastUsbToUartSnapshot(txSnapshot, sizeof(txSnapshot));
            size_t rxLen = AsyncPassthrough::getLastUartRxSnapshot(rxSnapshot, sizeof(rxSnapshot));

            if ( txLen > 0 ) {
                OLEDOut.print("Tx: ");
                OLEDOut.print(txSnapshot);
                AsyncPassthrough::clearLastUsbToUartSnapshot();
                displayUpdated = true;
            }
            if ( rxLen > 0 ) {
                OLEDOut.print("Rx: ");
                OLEDOut.print(rxSnapshot);
                AsyncPassthrough::clearLastUartRxSnapshot();
                displayUpdated = true;
            }

            showReadingRow = showReadingNet;
        }
    }

    // Check for DAC connections (nets 4 and 5)
    if ( showReadingNet == 4 || showReadingNet == 5 ) {
        int dacNum = showReadingNet - 4;
        float currentDacVoltage = getDacVoltage( dacNum );
        float estCurrent = netCurrent_mA( showReadingNet );

        // Check if change is significant (>0.05V dead zone / >0.1mA)
        if ( fabs( currentDacVoltage - prevDacVoltage ) > 0.05 ||
             fabs( estCurrent - prevShownCurrent ) > 0.1f ) {
            prevDacVoltage = currentDacVoltage;
            prevShownCurrent = estCurrent;

            char name[ 12 ];
            snprintf( name, sizeof( name ), "DAC %d", dacNum );
            snprintf( valueString, sizeof( valueString ), "%0.2f V", currentDacVoltage );
            char curBuf[ 16 ];
            showNetReading( name, valueString, netCurrentValue( showReadingNet, curBuf, sizeof( curBuf ) ), adjustHintText( ) );

            displayUpdated = true;
        }
        showReadingRow = showReadingNet;
    }

    // Check for rail connections (nets 2, 3)
    if ( showReadingNet == 2 || showReadingNet == 3 ) {
        bool top = ( showReadingNet == 2 );
        // Hardware truth (see the rail readout above): a save=0 rail write
        // moves the pin without touching globalState.power.
        float currentRailVoltage = supplySlotVolts( top ? 2 : 3 );
        float estCurrent = netCurrent_mA( showReadingNet );

        // Check if change is significant (>0.05V dead zone / >0.1mA)
        if ( fabs( currentRailVoltage - prevRailVoltage ) > 0.05 ||
             fabs( estCurrent - prevShownCurrent ) > 0.1f ) {
            prevRailVoltage = currentRailVoltage;
            prevShownCurrent = estCurrent;

            snprintf( valueString, sizeof( valueString ), "%0.2f V", currentRailVoltage );
            char curBuf[ 16 ];
            showNetReading( supplySlotName( top ? 2 : 3 ), valueString, netCurrentValue( showReadingNet, curBuf, sizeof( curBuf ) ), supplyAdjustHint( ) );

            displayUpdated = true;
        }
        showReadingRow = showReadingNet;
    }

    // Check for current sense nets
    if ( showReadingNet > 0 && currentSenseState.plusConnected && currentSenseState.minusConnected ) {
        if ( showReadingNet == currentSenseState.plusNet || showReadingNet == currentSenseState.minusNet ) {
            float current = currentSenseState.filteredCurrent_mA;
            float voltage = currentSenseState.busVoltage_V;

            // Serial.print("current: ");
            // Serial.print(current);
            // Serial.print(" mA");
            // Serial.flush();

            // Serial.print("voltage: ");
            // Serial.print(voltage);
            // Serial.print(" V");
            // Serial.flush();
            
            // Always update current sense display (no dead zone, it changes frequently)
            auto& lastCurrentPrinted = g_readingGuards.lastCurrentPrinted;
            auto& lastVoltagePrinted = g_readingGuards.lastVoltagePrinted;
            
            // Update if current changed by more than 0.05mA or voltage by more than 0.02V
            if (( fabs( current - lastCurrentPrinted ) > 0.05 || fabs( voltage - lastVoltagePrinted ) > 0.1)  && millis() - lastUpdateTime > 15) {
                lastCurrentPrinted = current;
                lastVoltagePrinted = voltage;

                char nameBuffer[ 16 ];
                const char* baseName = netDisplayName( showReadingNet, nameBuffer, sizeof( nameBuffer ) );
                char vBuf[ 16 ];
                snprintf( vBuf, sizeof( vBuf ), "%.2f V", voltage );
                snprintf( valueString, sizeof( valueString ), "%+.2f mA", current );
                showNetReading( baseName, vBuf, valueString );

                displayUpdated = true;
            }
            showReadingRow = showReadingNet;
        }
    }

    // Estimated scan readings, for nets with NO display type of their own.
    // ADC/DAC/rail nets show "V + mA" in their branches above; GPIO and
    // UART nets own their state/stream displays. Without these exclusions
    // this generic fallback fired between their refreshes and stomped them
    // with the plain net view (seen live: "GPIO 3 out / high" replaced by
    // "Net 15 / 3.27 V / 0.0 mA" half a second after highlighting).
    bool hasOwnDisplay =
        ( adcChannel != -1 ) ||
        ( gpioInputNumber != -1 ) ||
        ( gpioOutputNumber != -1 ) ||
        ( pwmIdx >= 0 ) ||
        uartTxOnNet || uartRxOnNet ||
        ( showReadingNet >= 2 && showReadingNet <= 5 ); // rails + DACs
    if ( !displayUpdated && !hasOwnDisplay &&
         showReadingNet > 0 && showReadingNet < MAX_NETS ) {
        bool isIsenseNet =
            currentSenseState.plusConnected && currentSenseState.minusConnected &&
            ( showReadingNet == currentSenseState.plusNet ||
              showReadingNet == currentSenseState.minusNet );
        if ( !isIsenseNet ) {
            float estCurrent_mA = netCurrent_mA( showReadingNet );
            char vBuf[ 16 ];
            const char* scanV = netScanVoltageValue( showReadingNet, vBuf, sizeof( vBuf ) );
            auto& lastEstCurrentPrinted = g_readingGuards.lastEstCurrentPrinted;
            auto& lastEstNetPrinted     = g_readingGuards.lastEstNetPrinted;
            auto& lastScanVPrinted      = g_readingGuards.lastScanVPrinted;
            bool changed = ( lastEstNetPrinted != showReadingNet ) ||
                           ( fabs( estCurrent_mA - lastEstCurrentPrinted ) > 0.1f ) ||
                           ( strcmp( scanV ? scanV : "", lastScanVPrinted ) != 0 );
            if ( changed && millis( ) - lastUpdateTime > 100 ) {
                lastEstCurrentPrinted = estCurrent_mA;
                lastEstNetPrinted = showReadingNet;
                snprintf( lastScanVPrinted, sizeof( lastScanVPrinted ), "%s",
                          scanV ? scanV : "" );

                char nameBuffer[ 16 ];
                const char* baseName = netDisplayName( showReadingNet, nameBuffer, sizeof( nameBuffer ) );
                snprintf( valueString, sizeof( valueString ), "%.1f mA", estCurrent_mA );
#if defined(OG_JUMPERLESS)
                showNetReading( baseName, scanV, nullptr ); // no per-net current on the OG yet (the scan is a stub): no field, not a fake 0.0
#else
                showNetReading( baseName, scanV, valueString );
#endif

                displayUpdated = true;
                showReadingRow = showReadingNet;
            }
        }
    }

    if ( displayUpdated ) {
        lastUpdateTime = currentTime;
        return 1; // Indicates display was updated
    }

    return -1; // No updates
}

// ============================================================================
// Persistent Node Highlighting and Button Actions
// ============================================================================

/**
 * @brief Static callback for rail voltage updates
 */
static void railVoltageCallback(float value, bool isLive, void* context) {
    int rail = (int)(intptr_t)context;  // 0=both, 1=top, 2=bottom
    
    if (isLive) {
        // Live update - set the hardware AND update globalState
        switch (rail) {
            case 0: // Both rails
                setTopRail(value, 1, 0);  // save=1, saveEEPROM=0
                setBotRail(value, 1, 0);
                globalState.power.topRail = value;
                globalState.power.bottomRail = value;
                break;
            case 1: // Top rail
                setTopRail(value, 1, 0);
                globalState.power.topRail = value;
                break;
            case 2: // Bottom rail
                setBotRail(value, 1, 0);
                globalState.power.bottomRail = value;
                break;
        }
    } else {
        // Preview only - update globalState for LED display but DON'T set hardware
        // The LEDs read from globalState.power, so updating it will show preview
        switch (rail) {
            case 0: // Both rails
                globalState.power.topRail = value;
                globalState.power.bottomRail = value;
                break;
            case 1: // Top rail
                globalState.power.topRail = value;
                break;
            case 2: // Bottom rail
                globalState.power.bottomRail = value;
                break;
        }
        // Force LED update to show preview
        lightUpRail(-1, -1, 1, LEDbrightnessRail);
    }
}

/**
 * @brief Static callback for DAC voltage updates
 */
static void dacVoltageCallback(float value, bool isLive, void* context) {
    int dac = (int)(intptr_t)context;  // 0=DAC0, 1=DAC1
    
    if (isLive) {
        // Live update - set the hardware AND update globalState.
        // checkProbePower=true: this is a USER write, exactly like MicroPython
        // dac_set() - if it parks the probe feed's DAC outside the feed's
        // window the feed relocates NOW (claim latch + nudge), and a turn back
        // inside releases it. With false the DAC moved but the feed sat on it
        // until the next unrelated rebuild.
        if (dac == 0) {
            setDac0voltage(value, 1, 0, true);  // save=1, saveEEPROM=0
            globalState.power.dac0 = value;
        } else {
            setDac1voltage(value, 1, 0, true);
            globalState.power.dac1 = value;
        }
    } else {
        // Preview only - update globalState for LED display but DON'T set
        // hardware. The feed's viability reads this state, so a preview
        // outside the window WOULD relocate the feed if a rebuild ran now -
        // none does: the adjuster loop only services CRITICAL work, and both
        // exits below (cancel restores, confirm writes) leave state and
        // hardware agreeing again before any rebuild can look. (The only
        // residual vector is a MicroPython script rebuilding mid-adjust.)
        if (dac == 0) {
            globalState.power.dac0 = value;
        } else {
            globalState.power.dac1 = value;
        }
        // Force LED update to show preview (DACs are nets 4 and 5)
        lightUpNet(dac == 0 ? 4 : 5, -1, 1, LEDbrightnessSpecial, 0);
    }
}

/**
 * @brief Check if a node should persist in highlighting (not timeout)
 * 
 * Persistent nodes include:
 * - Rails (GND, TOP_RAIL, BOTTOM_RAIL)
 * - DACs (DAC0, DAC1)
 * - GPIO outputs
 * - Current sense nets (when active)
 * 
 * @param node The node to check
 * @return true if node should persist, false otherwise
 */
bool Highlighting::shouldPersistHighlight(int node) {
    // Rails and DACs persist while the click-to-adjust shortcut is armed:
    // the long persistent timeout is what gives the user time to read the
    // "adjust?" prompt and click. Gated so boards without the shortcut
    // keep the short highlight timeout they always had.
    // NET-based on purpose (2 = Top Rail, 3 = Bottom Rail, 4/5 = DACs -
    // MatrixState's fixed special nets): brightenedNode is whatever node
    // the probe last touched and clears to -1 on lift, so keying rails on
    // node == TOP_RAIL made the click register only when the tap happened
    // to land on the rail pad itself - Kevin's "works half the time".
    if (clickAdjustEnabled()) {
        if (highlightedNet >= 2 && highlightedNet <= 5) {
            return true;
        }
    }

    // GPIO outputs persist
    if (highlightedNet > 0 && anyGpioOutputConnected(highlightedNet) != -1) {
        return true;
    }
    
    // Current sense nets persist when active
    // if (highlightedNet > 0 && currentSenseState.plusConnected && currentSenseState.minusConnected) {
    //     if (highlightedNet == currentSenseState.plusNet || highlightedNet == currentSenseState.minusNet) {
    //         return true;
    //     }
    // }
    
    return false;
}

/**
 * @brief Check if Highlighting wants to handle the current button press
 * 
 * This is called by higher-priority services (like Menus) to check if they
 * should defer button handling to the Highlighting system for voltage adjustment.
 * 
 * @return true if button press should be handled by voltage adjustment, false otherwise
 */
bool Highlighting::wantsToHandleButtonPress(void) {
    // GPIO click window - the click belongs to the options carousel, not the
    // menu (see handleEncoderButtonPress). Checked before the gates below:
    // GPIO inputs/UART pins don't persist-highlight, and part-pin stops park
    // highlightedNet at -1 while brightenedNet still holds the net. The
    // latch half accepts a click that STARTED inside the window and
    // released just past it.
    if (gpioClickAccepted()) {
        return true;
    }

    // Only want to handle if a net is highlighted
    if (highlightedNet <= 0) {
        return false;
    }
    
    // Only handle persistent nodes that can be adjusted
    if (!shouldPersistHighlight(brightenedNode)) {
        return false;
    }
    
    // GND is persistent but not adjustable
    if (brightenedNode == GND) {
        return false;
    }
    
    // Rails and DACs are adjustable - by NET (see shouldPersistHighlight's
    // note; GND is net 1 and never matches) - and only inside the adjust
    // window (adjustWindowOpen): past it the highlight is still up, but the
    // click is the menu's, as if nothing were highlighted.
    if (adjustClickAccepted()) {
        return true;
    }
    
    // GPIO outputs - for now, don't handle (let menu open)
    // Future: could return true here if we want to toggle GPIO on button press
    
    return false;
}

// The GPIO click window is open right now - the time the pin's card carries
// its "options?" tag. The probe's Remove button asks this
// (Probing::handleProbeButtonActions): a press inside the window opens the
// options, the wheel click's twin for the hand already holding the probe
// (Kevin, 2026-11-22). The window alone, not the wheel's press latch - a
// probe press is an edge, there is no press-in-flight to honour.
bool Highlighting::gpioOptionsOffered( void ) {
    return gpioClickWindowOpen( );
}

// What a press inside the GPIO click window does, whichever button made it:
// the highlighted pin's options carousel, or - for a pin something else
// owns - a toast naming the owner. The caller has decided the press belongs
// to the window and has consumed it.
void Highlighting::openGpioOptions( void ) {
    int gpioIdx = routableGpioOnNet( brightenedNet );
    if ( gpioIdx < 0 ) {
        return;
    }
    const char* owner = nullptr;
    if ( !routableGpioAvailable( gpioIdx, &owner ) &&
         strcmp( owner, "PWM" ) != 0 ) {
        // An owned pin explains itself instead of opening a dead editor
        // (PWM excepted - the carousel manages PWM itself).
        char pinName[ 8 ];
        if ( gpioIdx == 8 ) {
            snprintf( pinName, sizeof( pinName ), "Tx" );
        } else if ( gpioIdx == 9 ) {
            snprintf( pinName, sizeof( pinName ), "Rx" );
        } else {
            snprintf( pinName, sizeof( pinName ), "GPIO %d", gpioIdx + 1 );
        }
        char toast[ 24 ];
        snprintf( toast, sizeof( toast ), "%s\n%s", pinName, owner );
        oled.clearPrintShow( toast, 2, 1200 );
        Serial.print( "\r\n" );
        Serial.print( pinName );
        Serial.print( " is held by " );
        Serial.println( owner );
        return;
    }
    // Latch the highlight identity BEFORE the modal - the highlight
    // timeout can fire inside its serviceInner() loop and zero
    // brightenedNet/Node; re-highlight on exit (the adjustDACVoltage
    // idiom).
    int heldNet = brightenedNet;
    int heldNode = brightenedNode;
    gpioOptionsCarousel( gpioIdx );
    clearHighlighting( );
    brightenedNet = heldNet;
    brightenedNode = heldNode;
    highlightNets( 0, heldNet, 1 );
    requestLedShow( 1 );
    // Re-arm ONE fresh window on the restored net: without this the
    // restore left NO quick way back in (set Direction, exit, want
    // Pulls too = scroll off and back, or dig through the menu).
    // The seen-net sentinel makes the next service pass treat the
    // restore as an entry - a quick second click re-enters, turns
    // still just scroll, and a click after the window falls through
    // to the menu as designed. Shows its "options?" hint like any
    // other window.
    s_gpioSeenNet = -12345;
}

/**
 * @brief Handle encoder button press when a persistent node is highlighted
 *
 * Launches appropriate adjustment UI for:
 * - Rails -> voltage adjustment
 * - DACs -> voltage adjustment
 * - GPIO -> (future: toggle output)
 * 
 * @return 1 if button press was handled, 0 if not
 */
int Highlighting::handleEncoderButtonPress(void) {
    // GPIO click window (Kevin 2026-08-31): a click within 1 s of ENTERING a
    // GPIO highlight opens the options carousel - the scroller itself is
    // never captured, turns always keep scrolling. Before the persistence
    // gates below for the same reasons as wantsToHandleButtonPress.
    if ( gpioClickAccepted( ) ) {
        s_gpioClickLatched = false; // this press is consumed either way
        openGpioOptions( );
        return 1; // consumed either way - the menu must not open on this press
    }

    // Only handle if something is highlighted (check net, not node which can be 0 or negative)
    if (highlightedNet <= 0) {
        return 0;
    }
    
    // Check if this is a persistent node
    if (!shouldPersistHighlight(brightenedNode)) {
        return 0;
    }
    
    // The adjust window: wantsToHandleButtonPress asks this same question,
    // so the menu and this handler never both claim - or both drop - a press.
    if (highlightedNet >= 2 && highlightedNet <= 5) {
        if (!adjustClickAccepted()) {
            return 0;   // lapsed: the menu's click
        }
        s_adjustClickLatched = false;   // this press is consumed
    }

    // Handle rails - by NET, matching wantsToHandleButtonPress (net 1 =
    // GND is not adjustable and never claimed; brightenedNode is too
    // volatile to key on - see shouldPersistHighlight's note).
    if (highlightedNet == 2) {
        adjustRailVoltage(1);
        return 1;
    }

    if (highlightedNet == 3) {
        adjustRailVoltage(2);
        return 1;
    }

    // Handle DACs
    if (highlightedNet == 4) {
        adjustDACVoltage(0);
        return 1;
    }
    
    if (highlightedNet == 5) {
        adjustDACVoltage(1);
        return 1;
    }
    
    // GPIO outputs - for now, just indicate we handled it
    // Future: could toggle output here
    if (anyGpioOutputConnected(highlightedNet) != -1) {
        // For now, don't do anything but consume the button press
        // This prevents menu from opening when clicking on GPIO outputs
        return 0;  // Return 0 so menu can still open for GPIO
    }
    
    return 0;
}

/**
 * @brief Launch voltage adjustment UI for a rail
 * 
 * @param rail Which rail to adjust (0=both, 1=top, 2=bottom)
 */
void Highlighting::adjustRailVoltage(int rail) {
    // Save original values for cancellation
    float origTopRail = globalState.power.topRail;
    float origBottomRail = globalState.power.bottomRail;
    
    // Prepare configuration
    VoltageAdjustConfig config;
    config.minVoltage = -8.0;
    config.maxVoltage = 8.0;
    config.enableSnap = false;
    config.liveUpdateInRange = true;
    config.liveUpdateMin = 0.0;
    config.liveUpdateMax = 5.0;
    
    // Set initial value and label based on which rail.
    //
    // RULING (wave 2, task 7 §8.4 / concern 4): seed from HARDWARE TRUTH
    // (getDacHardwareVoltage(2|3) -> railHwVolts[]), not globalState.power.
    // The two diverge whenever a guide quit before its power_on restored the
    // user's rails with save=0 - the rails physically carry the restored
    // voltage while the saved state still reads 0 V. Seeding from the saved
    // state made the adjuster open at 0 V and, because liveUpdateInRange
    // writes as you turn, the FIRST detent yanked a live 3.3 V rail down to
    // near zero. Opening at what the rail is actually doing is the only
    // non-surprising behaviour.
    //
    // This is a write site, not a readout, and that is deliberate here: an
    // explicit adjust-confirm IS a deliberate write - the user is looking at
    // the rail and choosing its value - so persisting the hardware truth they
    // just confirmed is exactly right, and the divergence heals as a result.
    // (Cancel still writes nothing; the callback restores the entry value.)
    switch (rail) {
        case 0: // Both rails
            config.initialValue = (getDacHardwareVoltage(2) + getDacHardwareVoltage(3)) / 2.0;
            config.label = "Rails";
            break;
        case 1: // Top rail
            config.initialValue = getDacHardwareVoltage(2);
            config.label = "Top Rail";
            break;
        case 2: // Bottom rail
            config.initialValue = getDacHardwareVoltage(3);
            config.label = "Bot Rail";
            break;
    }
    
    // Set callback and context
    config.callback = railVoltageCallback;
    config.context = (void*)(intptr_t)rail;
    
    // Run the adjuster
    AdjustResult result = VoltageAdjuster::adjust(config);
    
    if (result == AdjustResult::CONFIRMED) {
        // Commit the confirmed value to HARDWARE as a user write (mirrors
        // adjustDACVoltage): a value outside the 0..5 V live band was
        // preview-only while scrolling, so without this the state and the
        // file said e.g. 7 V while the rail still carried the last live value.
        {
            float v = config.initialValue; // the adjuster stores the confirmed value here
            if (rail == 0 || rail == 1) {
                setTopRail(v, 1, 0);
                globalState.power.topRail = v;
            }
            if (rail == 0 || rail == 2) {
                setBotRail(v, 1, 0);
                globalState.power.bottomRail = v;
            }
        }
        // User confirmed - save voltages to persistent storage
        saveVoltages(globalState.power.topRail, globalState.power.bottomRail,
                     globalState.power.dac0, globalState.power.dac1);
        
        // Re-highlight the rail to show updated voltage. clearHighlighting()
        // zeroes highlightedNet/brightenedNode, so the identity has to be
        // latched across it or the re-highlight highlights nothing. On a
        // part's pin the panel is the part card (scrollPartRepaintCard).
        int heldNet = highlightedNet;
        int heldNode = brightenedNode;
        clearHighlighting();
        brightenedNet = heldNet;
        brightenedNode = heldNode;
        if (!scrollPartRepaintCard(heldNet)) highlightNets(0, heldNet, 1);
    } else {
        // User cancelled - restore original values in globalState
        globalState.power.topRail = origTopRail;
        globalState.power.bottomRail = origBottomRail;
        
        // Hardware was already restored by VoltageAdjuster callback
        // Re-highlight to refresh display (the part card on a part's pin)
        int heldNet = highlightedNet;
        int heldNode = brightenedNode;
        clearHighlighting();
        brightenedNet = heldNet;
        brightenedNode = heldNode;
        if (!scrollPartRepaintCard(heldNet)) highlightNets(0, heldNet, 1);
    }
    
    requestLedShow( 1 );
}

/**
 * @brief Launch voltage adjustment UI for a DAC
 * 
 * @param dac Which DAC to adjust (0=DAC0, 1=DAC1)
 */
void Highlighting::adjustDACVoltage(int dac) {
    // Save original values for cancellation
    float origDac0 = globalState.power.dac0;
    float origDac1 = globalState.power.dac1;
    
    // Prepare configuration
    VoltageAdjustConfig config;
    config.minVoltage = -8.0;
    config.maxVoltage = 8.0;
    config.enableSnap = false;
    config.liveUpdateInRange = true;
    config.liveUpdateMin = 0.0;
    config.liveUpdateMax = 5.0;
    
    // Set initial value and label based on which DAC
    config.initialValue = (dac == 0) ? globalState.power.dac0 : globalState.power.dac1;
    config.label = (dac == 0) ? "DAC 0" : "DAC 1";
    
    // Set callback and context
    config.callback = dacVoltageCallback;
    config.context = (void*)(intptr_t)dac;
    
    // Run the adjuster
    AdjustResult result = VoltageAdjuster::adjust(config);
    
    if (result == AdjustResult::CONFIRMED) {
        // Commit the confirmed value to HARDWARE as a user write. Values
        // outside the live-update band (0..5 V) were preview-only while
        // scrolling - state said 7 V, the chip still held the last live
        // value - and the adjuster's own confirm-path write is commented out,
        // so without this the DAC never moved and the feed's viability judged
        // a voltage that wasn't there. In-band values re-write the same word
        // and the driver skips the I2C.
        if (dac == 0) setDac0voltage(config.initialValue, 1, 0, true);
        else          setDac1voltage(config.initialValue, 1, 0, true);
        // User confirmed - save voltages to persistent storage
        saveVoltages(globalState.power.topRail, globalState.power.bottomRail,
                     globalState.power.dac0, globalState.power.dac1);
        
        // Re-highlight the DAC to show updated voltage. clearHighlighting()
        // zeroes highlightedNet/brightenedNode, so the identity has to be
        // latched across it or the re-highlight highlights nothing.
        int heldNet = highlightedNet;
        int heldNode = brightenedNode;
        clearHighlighting();
        brightenedNet = heldNet;
        brightenedNode = heldNode;
        highlightNets(0, heldNet, 1);
    } else {
        // User cancelled - restore the ORIGINAL value in state AND hardware.
        // (The long-press cancel in VoltageAdjuster does not call the
        // callback, so the chip is still at the last live value.) State goes
        // back by assignment (no dirty mark, no undo entry for a no-op);
        // the hardware write is save=0 but still a USER write, so the claim
        // latch / feed follow the restored voltage too.
        globalState.power.dac0 = origDac0;
        globalState.power.dac1 = origDac1;
        if (dac == 0) setDac0voltage(origDac0, 0, 0, true);
        else          setDac1voltage(origDac1, 0, 0, true);
        
        // Re-highlight to refresh display
        int heldNet = highlightedNet;
        int heldNode = brightenedNode;
        clearHighlighting();
        brightenedNet = heldNet;
        brightenedNode = heldNode;
        highlightNets(0, heldNet, 1);
    }
    
    requestLedShow( 1 );
}

// ============================================================================
// NOTE: Measure Mode Implementation has been moved to MeasureMode.cpp
// ============================================================================
// The measure mode functionality is now handled by the MeasureMode service,
// which provides:
// - Ephemeral connections (never saved to YAML)
// - Node validation (ignores special function pads)
// - Optional oscilloscope display
// - Extensible measurement types for future expansion
// See MeasureMode.h and MeasureMode.cpp for the implementation.