// SPDX-License-Identifier: MIT
//
// Host check for the V5 router (src/routing/NetsToChipConnections.cpp) and
// RouteSafety: routes seeded random netlists and prints one hash per netlist
// over EVERY field of EVERY entry of the path table. No hardware, no PlatformIO:
//
//   cd JumperlOS && test/test_routing_v5/run.sh
//
// run.sh builds this twice - path fields stored as int, and as the int16_t the
// firmware ships (pathInt, MatrixState.h) - and requires the two outputs to be
// byte-identical. That is the proof that narrowing the path table changed how
// it is stored and nothing about what the router decides. It is also a
// determinism check for any later change that must not alter routing: run it
// before and after and diff.
//
// The scaffolding below (globals, firmware stubs, netlist builder) is the OG
// harness's, test/test_routing_og/fuzz_routing_og.cpp, and uses its stubs/.
//
//   paths_dump [iters seed maxBridges rowBias stackPaths]    (default 3000 1 12 60 2)
#include <Arduino.h>
#include <EEPROM.h>
#include "JumperlessDefines.h"
#include "config.h"
#include "MatrixState.h"
#include "States.h"
#include "NetManager.h"
#include "NetsToChipConnections.h"
#include "boards/board.h"
#include "FakeGpio.h"
#include "Peripherals.h"
#include "Graphics.h"
#include "InfraPaths.h"
#include "RouteSafety.h"
#include "CH446Q.h"

#include <vector>
#include <map>
#include <set>
#include <string>
#include <algorithm>
#include <ctype.h>

bool g_quiet = true;
static const bool g_hideWidth = getenv("HIDE_WIDTH") != nullptr;  // run.sh: keep the two builds' output comparable
Stream Serial;
Stream Jerial;
EEPROMClass EEPROM;
JumperlessState globalState;
struct config jumperlessConfig;
int8_t nodeToNetIndex[256];
int newBridgeLength = 0;
int numberOfShownNets = 0;
int gpioNet[50];
uint8_t gpioReading[50];
uint32_t gpioReadingColors[50];
int showADCreadings[8];
const int gpioDef[10][3] = {{20, RP_GPIO_1, 0}, {21, RP_GPIO_2, 1}, {22, RP_GPIO_3, 2}, {23, RP_GPIO_4, 3},
                            {24, RP_GPIO_5, 4}, {25, RP_GPIO_6, 5}, {26, RP_GPIO_7, 6}, {27, RP_GPIO_8, 7},
                            {0, RP_UART_TX, 8}, {1, RP_UART_RX, 9}};
FakeGpioOutput fakeGpioOutputs[MAX_FAKE_GP_OUT];
FakeGpioInput fakeGpioInputs[MAX_FAKE_GP_IN];
int fakeGpioInputAdcChannel = -1;

// The V5 nano table the firmware ships on both boards (MatrixState.cpp).
struct nanoStatus nano = {
    {" D0", " D1", " D2", " D3", " D4", " D5", " D6", " D7", " D8", " D9", "D10", "D11", "D12", "D13", "RST", "REF", " A0", " A1", " A2", " A3", " A4", " A5", " A6", " A7"},
    {NANO_D0, NANO_D1, NANO_D2, NANO_D3, NANO_D4, NANO_D5, NANO_D6, NANO_D7, NANO_D8, NANO_D9, NANO_D10, NANO_D11, NANO_D12, NANO_D13, NANO_RESET, NANO_AREF, NANO_A0, NANO_A1, NANO_A2, NANO_A3, NANO_A4, NANO_A5, NANO_A6, NANO_A7},
    {1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
    {CHIP_J, CHIP_I, CHIP_J, CHIP_I, CHIP_J, CHIP_I, CHIP_J, CHIP_I, CHIP_J, CHIP_I, CHIP_J, CHIP_I, CHIP_J, CHIP_I, CHIP_I, CHIP_K, CHIP_I, CHIP_J, CHIP_I, CHIP_J, CHIP_I, CHIP_J, CHIP_I, CHIP_J},
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, 1, -1, 3, -1, 5, -1, 7, -1, 9, -1, 8, -1, 10, 11, -1, 0, -1, 2, -1, 4, -1, 6, -1},
    {-1, 0, -1, 0, -1, 0, -1, 0, -1, 0, -1, 0, -1, 0, 0, -1, 0, -1, 0, -1, 0, -1, 0, -1},
    {0, -1, 2, -1, 4, -1, 6, -1, 8, -1, 9, -1, 10, -1, -1, 11, -1, 1, -1, 3, -1, 5, -1, 7},
    {0, -1, 0, -1, 0, -1, 0, -1, 0, -1, 0, -1, 0, 0, -1, 0, -1, 0, -1, 0, -1, 0, -1, 0},
    {-1, -1, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, -1, -1, -1, 0, 1, 2, 3, -1, -1, -1, -1},
    {-1, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1, -1, -1, 0, 0, 0, 0, -1, -1, -1, -1},
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 12, 13, -1, -1},
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 0, 0, -1, -1},
    {0},
};

// ---- firmware functions the router calls that live elsewhere -----------------
void updateLiveCrossbarDisplay(void) {}
chipXYBitfield lastChipXY[12];
int ch446q_timeout_count = 0;
void sendXYrawUnchecked(int, int, int, int, unsigned long) {}
extern int numberOfUnconnectablePaths;
void changeTerminalColor(int, bool, Stream*) {}
void assignTermColor(int) {}
bool infraIsBridge(int, int) { return false; }
bool connectionAllowed(int, int) { return true; }
const char* definesToChar(int d, int) {
    static char buf[16];
    snprintf(buf, sizeof buf, "%d", d);
    return buf;
}
int printNodeOrName(int node, int, int, Stream* s) { s->print(node); return 1; }
void printBridgeArray(Stream*) {}
void initChipStatus(void) {}

static const netStruct kSpecialNets[] = {
    {127, "Empty Net", {EMPTY_NET}, {{}}, EMPTY_NET, {EMPTY_NET, EMPTY_NET, EMPTY_NET, EMPTY_NET, EMPTY_NET, EMPTY_NET, EMPTY_NET}, 0},
    {1, "GND", {GND}, {{}}, GND, {BOTTOM_RAIL, TOP_RAIL, DAC1}, 1},
    {2, "Top Rail", {TOP_RAIL}, {{}}, TOP_RAIL, {GND, BOTTOM_RAIL, DAC0, DAC1}, 1},
    {3, "Bottom Rail", {BOTTOM_RAIL}, {{}}, BOTTOM_RAIL, {GND, TOP_RAIL, DAC0, DAC1}, 1},
    {4, "DAC 0", {DAC0}, {{}}, DAC0, {TOP_RAIL, BOTTOM_RAIL, DAC1}, 1},
    {5, "DAC 1", {DAC1}, {{}}, DAC1, {GND, TOP_RAIL, BOTTOM_RAIL, DAC0}, 1},
};

// Mirrors MatrixState.cpp initNets(): special nets, chip status from the board.
void initNets(void) {
    for (int i = 0; i < 6; i++) {
        globalState.connections.nets[i] = kSpecialNets[i];
        globalState.connections.nets[i].priority = 1;
    }
    const auto& b = board::currentBoard();
    for (int c = 0; c < 12; c++) {
        auto& cs = globalState.connections.chipStates[c];
        cs.chipNumber = c;
        cs.chipChar = 'A' + c;
        cs.uncommittedHops = 0;
        for (int x = 0; x < 16; x++) { cs.xStatus[x] = -1; cs.xMap[x] = b.xMap[c][x]; }
        for (int y = 0; y < 8; y++) { cs.yStatus[y] = -1; cs.yMap[y] = b.yMap[c][y]; }
    }
    initRouteSafety();
    for (int i = 6; i < MAX_NETS; i++) {
        globalState.connections.nets[i] = {0, " ", {}, {{}}, 0, {}, 0, false, {0, 0, 0}, 0, 0, false};
        globalState.connections.nets[i].priority = 1;
        globalState.connections.nets[i].termColor = 15;
    }
}

// ---- netlist builder (what NetManager would produce) ---------------------------
struct Bridge { int a, b; };

static bool isSupplyLike(int n) {
    return n == GND || n == SUPPLY_5V || n == SUPPLY_3V3 || n == DAC0 || n == DAC1;
}

// Returns false if the bridge set is not a legal netlist (two supplies in one net).
static bool buildNetlist(const std::vector<Bridge>& bridges) {
    std::map<int, int> parent;
    auto find = [&](int n) { while (parent.count(n) && parent[n] != n) n = parent[n]; return n; };
    for (auto& br : bridges) {
        if (!parent.count(br.a)) parent[br.a] = br.a;
        if (!parent.count(br.b)) parent[br.b] = br.b;
        int ra = find(br.a), rb = find(br.b);
        if (ra != rb) parent[ra] = rb;
    }
    // group nodes by root
    std::map<int, std::vector<int>> groups;
    for (auto& kv : parent) groups[find(kv.first)].push_back(kv.first);
    // assign net numbers
    std::map<int, int> rootNet;
    int nextNet = 6;
    for (auto& g : groups) {
        int supplies = 0, net = -1;
        for (int n : g.second) {
            if (isSupplyLike(n)) supplies++;
            if (n == GND) net = 1;
            else if (n == DAC0) net = 4;
            else if (n == DAC1) net = 5;
        }
        if (supplies > 1) return false;
        if (net < 0) net = nextNet++;
        if (net >= MAX_NETS - 2) return false;
        rootNet[g.first] = net;
    }
    memset(nodeToNetIndex, -1, sizeof nodeToNetIndex);
    for (auto& g : groups) {
        int net = rootNet[g.first];
        netStruct& ns = globalState.connections.nets[net];
        ns.number = net;
        ns.name = "net";
        int ni = 0;
        // special nets already carry their anchor node
        if (net >= 6) { for (int k = 0; k < MAX_NODES; k++) ns.nodes[k] = 0; }
        else { ni = 1; }
        for (int n : g.second) {
            bool dup = false;
            for (int k = 0; k < ni; k++) if (ns.nodes[k] == n) dup = true;
            if (!dup && ni < MAX_NODES) ns.nodes[ni++] = n;
            nodeToNetIndex[n] = net;
        }
        int bi = 0;
        for (int k = 0; k < MAX_NODES; k++) { ns.bridges[k][0] = 0; ns.bridges[k][1] = 0; }
        for (auto& br : bridges) {
            if (find(br.a) != g.first) continue;
            if (bi < MAX_NODES) { ns.bridges[bi][0] = br.a; ns.bridges[bi][1] = br.b; bi++; }
        }
    }
    globalState.connections.numBridges = 0;
    for (auto& br : bridges) {
        int i = globalState.connections.numBridges++;
        globalState.connections.bridges[i][0] = br.a;
        globalState.connections.bridges[i][1] = br.b;
        globalState.connections.bridges[i][2] = -1;
    }
    return true;
}

// ---- V5-only names the router reads that the shared stubs do not carry --------
// (declared in v5_stubs.h, which run.sh force-includes into every file)
// The validator matches lanes by their crossbar names; this is the firmware's
// own table, cut out of src/routing/MatrixState.cpp by run.sh so it cannot drift.
#include "connection_names_x.inc"
int infraProbePowerSource(void) { return -1; }   // no probe feed on the host
CurrentSenseOverlayStateStub currentSenseOverlayState;

// ---- the dump ------------------------------------------------------------------
static uint32_t g_h;
static inline void mix(long v) { for (int i = 0; i < 4; i++) { g_h ^= (uint32_t)(v >> (8 * i)) & 0xFFu; g_h *= 16777619u; } }

static uint32_t hashPathTable() {
    g_h = 2166136261u;
    mix(numberOfPaths);
    mix(globalState.connections.numPaths);
    for (int i = 0; i < MAX_BRIDGES; i++) {
        const pathStruct& p = globalState.connections.paths[i];
        mix(p.node1); mix(p.node2); mix(p.net);
        for (int k = 0; k < 4; k++) mix(p.chip[k]);
        for (int k = 0; k < 6; k++) { mix(p.x[k]); mix(p.y[k]); }
        for (int a = 0; a < 3; a++) for (int c = 0; c < 3; c++) mix(p.candidates[a][c]);
        mix(p.altPathNeeded); mix((int)p.pathType);
        for (int k = 0; k < 3; k++) mix((int)p.nodeType[k]);
        mix(p.sameChip); mix(p.skip); mix(p.duplicate);
    }
    for (int c = 0; c < 12; c++) {
        const auto& cs = globalState.connections.chipStates[c];
        for (int x = 0; x < 16; x++) mix(cs.xStatus[x]);
        for (int y = 0; y < 8; y++) mix(cs.yStatus[y]);
    }
    return g_h;
}

static const int kNodePool[] = {
    GND, TOP_RAIL, BOTTOM_RAIL, SUPPLY_5V, SUPPLY_3V3, DAC0, DAC1, ADC0, ADC1, ADC2, ADC3, ADC4,
    ISENSE_PLUS, ISENSE_MINUS, RP_UART_TX, RP_UART_RX,
    RP_GPIO_1, RP_GPIO_2, RP_GPIO_3, RP_GPIO_4, RP_GPIO_5, RP_GPIO_6, RP_GPIO_7, RP_GPIO_8,
    NANO_D0, NANO_D1, NANO_D2, NANO_D3, NANO_D4, NANO_D5, NANO_D6, NANO_D7, NANO_D8, NANO_D9, NANO_D10, NANO_D11, NANO_D12, NANO_D13,
    NANO_A0, NANO_A1, NANO_A2, NANO_A3, NANO_A4, NANO_A5, NANO_A6, NANO_A7, NANO_RESET, NANO_AREF,
};

int main(int argc, char** argv) {
    int iters      = argc > 1 ? atoi(argv[1]) : 3000;
    unsigned seed  = argc > 2 ? (unsigned)atoi(argv[2]) : 1;
    int maxBridges = argc > 3 ? atoi(argv[3]) : 12;
    int rowBias    = argc > 4 ? atoi(argv[4]) : 60;
    int stack      = argc > 5 ? atoi(argv[5]) : 2;
    jumperlessConfig.routing.stack_paths = stack;
    jumperlessConfig.routing.stack_rails = stack ? stack + 1 : 0;
    for (int i = 0; i < 50; i++) gpioNet[i] = -1;
    srand(seed);
    printf("board %s, %d netlists, seed %u, <=%d bridges, rows %d%%, stack %d, sizeof(pathInt)=%d sizeof(pathStruct)=%d\n",
           board::currentBoard().name, iters, seed, maxBridges, rowBias, stack,
           g_hideWidth ? 0 : (int)sizeof(pathInt), g_hideWidth ? 0 : (int)sizeof(pathStruct));
    uint32_t all = 2166136261u;
    long legal = 0, paths = 0, skipped = 0;
    for (int it = 0; it < iters; it++) {
        int n = 1 + rand() % maxBridges;
        std::vector<Bridge> bridges;
        for (int i = 0; i < n; i++) {
            int a = (rand() % 100 < rowBias) ? 1 + rand() % 60 : kNodePool[rand() % (sizeof kNodePool / sizeof kNodePool[0])];
            int b = (rand() % 100 < rowBias) ? 1 + rand() % 60 : kNodePool[rand() % (sizeof kNodePool / sizeof kNodePool[0])];
            if (a != b) bridges.push_back({a, b});
        }
        clearAllNTCC();
        if (!buildNetlist(bridges)) continue;
        bridgesToPaths();
        uint32_t h = hashPathTable();
        legal++; paths += numberOfPaths;
        for (int i = 0; i < numberOfPaths; i++) skipped += globalState.connections.paths[i].skip ? 1 : 0;
        printf("%d %d %08x\n", it, (int)numberOfPaths, h);
        all = (all ^ h) * 16777619u;
    }
    printf("%ld legal netlists, %ld paths, %ld skipped, table hash %08x\n", legal, paths, skipped, all);
    return 0;
}
