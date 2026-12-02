// SPDX-License-Identifier: MIT

#include "NetManager.h"
//#include "FileParsing.h"
#include "ArduinoStuff.h"
#include "JumperlessDefines.h"
#include "boards/board.h"
#include <string.h>
#include <math.h>
#include "MatrixState.h"
#include "States.h"
#include "NetsToChipConnections.h"
#include "Peripherals.h"
#include "SafeString.h"
#include <Arduino.h>
#include <EEPROM.h>
#include "LEDs.h"
#include "Graphics.h"
#include "Probing.h"
//#include "SerialWrapper.h"
#include "Highlighting.h"
#include "FakeGpio.h"

///#define Serial SerialWrap

// OPTIMIZATION: Node→net lookup index for O(1) access
// Static array avoids heap allocation during dual-core execution (XIP safety)
int8_t nodeToNetIndex[256];

// Build node→net index after nets are regenerated.
//
// Walks the nets array by CONTENT, not by numberOfNets: this runs at the end
// of getNodesToConnect(), and at that point numberOfNets is still the 0 that
// clearAllNTCC() left - sortPathsByNet() (inside bridgesToPaths, which runs
// after) is what counts the nets. Until 2026-09-03 the loop below therefore
// ran zero times after every rebuild and the index read -1 for every node:
// RouteSafety's net-label short check never labelled a wire, the scanner's
// shared-K-row tap fallback never fired, and LEDs.cpp's bridge-colour lookup
// by index never matched. A slot whose number is 0 (unused) or -1 (cleared)
// is skipped; slot 0 is the Empty Net (number 127, node EMPTY_NET) and gets
// index 0, which every consumer already treats as "no net".
void buildNodeToNetIndex() {
    // Clear index (-1 = node not in any net)
    memset(nodeToNetIndex, -1, sizeof(nodeToNetIndex));
    
    // Build index from current nets
    for (int i = 0; i < MAX_NETS; i++) {
        if (globalState.connections.nets[i].number <= 0) {
            continue;
        }
        for (int n = 0; n < MAX_NODES && globalState.connections.nets[i].nodes[n] != 0; n++) {
            int node = globalState.connections.nets[i].nodes[n];
            if (node >= 0 && node < 256) {
                nodeToNetIndex[node] = i;
            }
        }
    }
}

// Helper: Get effective display color for a net (checks DisplayState custom colors first)
static rgbColor getEffectiveNetColor(int netNum) {
    rgbColor color;
    uint32_t rawColor;
    char colorName[32];
    
    // Check for custom color in DisplayState first
    if (globalState.display.getNetColor(netNum, color, rawColor, colorName)) {
        return color;
    }
    
    // Fall back to computed netColors
    extern rgbColor netColors[];
    return netColors[netNum];
}

// Helper: Get effective color name for a net (padded to 10 chars)
static const char* getEffectiveNetColorName(int netNum) {
    static char colorNameBuf[32];
    rgbColor color;
    uint32_t rawColor;
    
    const char* name = nullptr;
    
    // Check for custom color in DisplayState first
    if (globalState.display.getNetColor(netNum, color, rawColor, colorNameBuf)) {
        name = colorNameBuf;
    } else {
        // Fall back to computed netColors
        extern rgbColor netColors[];
        name = colorToName(netColors[netNum], 10);  // colorToName already pads to 10
        return name;  // Already padded
    }
    
    // Pad custom color name to 10 chars
    static char paddedBuf[16];
    int len = strlen(colorNameBuf);
    strncpy(paddedBuf, colorNameBuf, 10);
    for (int i = len; i < 10; i++) {
        paddedBuf[i] = ' ';
    }
    paddedBuf[10] = '\0';
    return paddedBuf;
}

// Define a struct that holds both the long and short strings as well as the defined value
// struct DefineInfo {
//     const char* shortName;
//     const char* longName;
//     int defineValue;
// };

// Create an array of these structs for all special defines
const DefineInfo specialDefines[] = {
    {"GND",      "GND",         GND},           // 100
    {"TOP_R",    "TOP_RAIL",    TOP_RAIL},      // 101
    {"BOT_R",    "BOTTOM_RAIL", BOTTOM_RAIL},   // 102
    {"3V3",      "SUPPLY_3V3",  SUPPLY_3V3},    // 103
    {"TOP_GND",  "TOP_GND",     TOP_RAIL_GND},  // 104
    {"5V",       "SUPPLY_5V",   SUPPLY_5V},     // 105
    {"DAC_0",    "DAC0",        DAC0},          // 106
    {"DAC_1",    "DAC1",        DAC1},          // 107
    {"I_POS",    "ISENSE_PLUS", ISENSE_PLUS},   // 108
    {"I_NEG",    "ISENSE_MINUS",ISENSE_MINUS},  // 109
    {"ADC_0",    "ADC0",        ADC0},          // 110
    {"ADC_1",    "ADC1",        ADC1},          // 111
    {"ADC_2",    "ADC2",        ADC2},          // 112
    {"ADC_3",    "ADC3",        ADC3},          // 113
    {"ADC_4",    "ADC4",        ADC4},          // 114
    {"ADC_7",    "ADC7",        ADC7},          // 115
    {"UART_Tx",  "RP_UART_Tx",  RP_UART_TX},    // 116
    {"UART_Rx",  "RP_UART_Rx",  RP_UART_RX},    // 117
    {"GP_18",    "RP_GPIO_18",  RP_GPIO_18},    // 118
    {"GP_19",    "RP_GPIO_19",  RP_GPIO_19},    // 119
    {"8V_P",     "8V_POS",      SUPPLY_8V_P},   // 120
    {"8V_N",     "8V_NEG",      SUPPLY_8V_N},   // 121
    {"NONE",     "NONE",        122},          // 122
    {"NONE",     "NONE",        123},          // 123
    {"NONE",     "NONE",        124},          // 124
    {"NONE",     "NONE",        125},          // 125
    {"BOT_GND",  "BOTTOM_GND",  BOTTOM_RAIL_GND}, // 126
    {"EMPTY",    "EMPTY_NET",   EMPTY_NET},     // 127
    {"LOGO_T",   "LOGO_TOP",    LOGO_PAD_TOP},  // 142
    {"LOGO_B",   "LOGO_BOTTOM", LOGO_PAD_BOTTOM}, // 143
    {"GPIO_PAD", "GPIO_PAD",    GPIO_PAD},      // 144
    {"DAC_PAD",  "DAC_PAD",     DAC_PAD},       // 145
    {"ADC_PAD",  "ADC_PAD",     ADC_PAD},       // 146
    {"BLDG_TOP", "BUILDING_TOP", BUILDING_PAD_TOP}, // 147
    {"BLDG_BOT", "BUILDING_BOT", BUILDING_PAD_BOTTOM}, // 148
    {"GP_1",     "RP_GPIO_1",   RP_GPIO_1},     // 131
    {"GP_2",     "RP_GPIO_2",   RP_GPIO_2},     // 132
    {"GP_3",     "RP_GPIO_3",   RP_GPIO_3},     // 133
    {"GP_4",     "RP_GPIO_4",   RP_GPIO_4},     // 134
    {"GP_5",     "RP_GPIO_5",   RP_GPIO_5},     // 135
    {"GP_6",     "RP_GPIO_6",   RP_GPIO_6},     // 136
    {"GP_7",     "RP_GPIO_7",   RP_GPIO_7},     // 137
    {"GP_8",     "RP_GPIO_8",   RP_GPIO_8},     // 138
    {"BUF_IN",   "BUFFER_IN",   ROUTABLE_BUFFER_IN}, // 139
    {"BUF_OUT",  "BUFFER_OUT",  ROUTABLE_BUFFER_OUT}, // 140
    {"FGPO0",    "FAKE_GP_OUT_0", FAKE_GPIO_1},   // 150
    {"FGPO1",    "FAKE_GP_OUT_1", FAKE_GPIO_2},   // 151
    {"FGPO2",    "FAKE_GP_OUT_2", FAKE_GPIO_3},   // 152
    {"FGPO3",    "FAKE_GP_OUT_3", FAKE_GPIO_4},   // 153
    {"FGPO4",    "FAKE_GP_OUT_4", FAKE_GPIO_5},   // 154
    {"FGPO5",    "FAKE_GP_OUT_5", FAKE_GPIO_6},   // 155
    {"FGPO6",    "FAKE_GP_OUT_6", FAKE_GPIO_7},   // 156
    {"FGPO7",    "FAKE_GP_OUT_7", FAKE_GPIO_8},   // 157
    {"FGPI0",    "FAKE_GP_IN_0", FAKE_GPIO_9},    // 158
    {"FGPI1",    "FAKE_GP_IN_1", FAKE_GPIO_10},   // 159
    {"FGPI2",    "FAKE_GP_IN_2", FAKE_GPIO_11},   // 160
    {"FGPI3",    "FAKE_GP_IN_3", FAKE_GPIO_12},   // 161
    {"FGPI4",    "FAKE_GP_IN_4", FAKE_GPIO_13},   // 162
    {"FGPI5",    "FAKE_GP_IN_5", FAKE_GPIO_14},   // 163
    {"FGPI6",    "FAKE_GP_IN_6", FAKE_GPIO_15},   // 164
    {"FGPI7",    "FAKE_GP_IN_7", FAKE_GPIO_16},   // 165
    {"FGPI8",    "FAKE_GP_IN_8", FAKE_GPIO_17},   // 166
    {"FGPI9",    "FAKE_GP_IN_9", FAKE_GPIO_18},   // 167
    {"FGPI10",   "FAKE_GP_IN_10", FAKE_GPIO_19},  // 168
    {"FGPI11",   "FAKE_GP_IN_11", FAKE_GPIO_20},  // 169
    {"FGPI12",   "FAKE_GP_IN_12", FAKE_GPIO_21},  // 170
    {"FGPI13",   "FAKE_GP_IN_13", FAKE_GPIO_22},  // 171
    {"FGPI14",   "FAKE_GP_IN_14", FAKE_GPIO_23},  // 172
    {"FGPI15",   "FAKE_GP_IN_15", FAKE_GPIO_24},  // 173
    {"FGPI16",   "FAKE_GP_IN_16", FAKE_GPIO_25},  // 174
    {"FGPI17",   "FAKE_GP_IN_17", FAKE_GPIO_26},  // 175
    {"FGPI18",   "FAKE_GP_IN_18", FAKE_GPIO_27},  // 176
    {"FGPI19",   "FAKE_GP_IN_19", FAKE_GPIO_28},  // 177
    {"FGPI20",   "FAKE_GP_IN_20", FAKE_GPIO_29},  // 178
    {"FGPI21",   "FAKE_GP_IN_21", FAKE_GPIO_30},  // 179
    {"FGPI22",   "FAKE_GP_IN_22", FAKE_GPIO_31},  // 180
    {"FGPI23",   "FAKE_GP_IN_23", FAKE_GPIO_32}   // 181
  };

// Similarly, create an array for Nano defines
const DefineInfo nanoDefines[] = {
    {"VIN",      "NANO_VIN",    NANO_VIN},      // 69
    {"D0",       "NANO_D0",     NANO_D0},       // 70
    {"D1",       "NANO_D1",     NANO_D1},       // 71
    {"D2",       "NANO_D2",     NANO_D2},       // 72
    {"D3",       "NANO_D3",     NANO_D3},       // 73
    {"D4",       "NANO_D4",     NANO_D4},       // 74
    {"D5",       "NANO_D5",     NANO_D5},       // 75
    {"D6",       "NANO_D6",     NANO_D6},       // 76
    {"D7",       "NANO_D7",     NANO_D7},       // 77
    {"D8",       "NANO_D8",     NANO_D8},       // 78
    {"D9",       "NANO_D9",     NANO_D9},       // 79
    {"D10",      "NANO_D10",    NANO_D10},      // 80
    {"D11",      "NANO_D11",    NANO_D11},      // 81
    {"D12",      "NANO_D12",    NANO_D12},      // 82
    {"D13",      "NANO_D13",    NANO_D13},      // 83
    {"RST",      "NANO_RESET",  NANO_RESET},    // 84
    {"AREF",     "NANO_AREF",   NANO_AREF},     // 85
    {"A0",       "NANO_A0",     NANO_A0},       // 86
    {"A1",       "NANO_A1",     NANO_A1},       // 87
    {"A2",       "NANO_A2",     NANO_A2},       // 88
    {"A3",       "NANO_A3",     NANO_A3},       // 89
    {"A4",       "NANO_A4",     NANO_A4},       // 90
    {"A5",       "NANO_A5",     NANO_A5},       // 91
    {"A6",       "NANO_A6",     NANO_A6},       // 92
    {"A7",       "NANO_A7",     NANO_A7},       // 93
    {"RST0",     "NANO_RST0",   NANO_RESET_0},  // 94
    {"RST1",     "NANO_RST1",   NANO_RESET_1},  // 95
    {"N_GND1",   "NANO_N_GND1", NANO_GND_1},    // 96
    {"N_GND0",   "NANO_N_GND0", NANO_GND_0},    // 97
    {"NANO_3V3", "NANO_3V3",    NANO_3V3},      // 98
    {"NANO_5V",  "NANO_5V",     NANO_5V}        // 99
  };

int16_t newNode1 = -1;
int16_t newNode2 = -1;

int foundNode1Net =
0; // netNumbers where that node is, a node can only be in 1 net (except
// current sense, we'll deal with that separately)
int foundNode2Net =
0; // netNumbers where that node is, a node can only be in 1 net (except
// current sense, we'll deal with that separately)

static const char* CURRENT_SENSE_PLUS_NAME = "I Sense +";
static const char* CURRENT_SENSE_MINUS_NAME = "I Sense -";

int foundNode1inSpecialNet = foundNode1Net;
int foundNode2inSpecialNet = foundNode2Net;

// struct pathStruct globalState.connections.paths[MAX_BRIDGES]; // node1, node2, net, chip[3], x[3],
// y[3]
int newBridge[MAX_BRIDGES][3]; // node1, node2, net
int newBridgeLength = 0;
int newBridgeIndex = 0;
unsigned long timeToNM;

// Source of truth is config.txt; readSettingsFromConfig() syncs debugNM at boot.
// (debugNMtime is a runtime-only timing flag toggled via the all-on/all-off menu.)
bool debugNM = false;
bool debugNMtime = false;

/// @brief Load bridges from globalState instead of from file
/// This is the new way to populate connections - directly from the state system
void loadBridgesFromState() {
  newBridgeLength = globalState.connections.numBridges;
  newBridgeIndex = 0;
  
  // Copy bridges from globalState to newBridge array for processing
  for (int i = 0; i < newBridgeLength && i < MAX_BRIDGES; i++) {
    newBridge[i][0] = globalState.connections.bridges[i][0];  // node1
    newBridge[i][1] = globalState.connections.bridges[i][1];  // node2
    newBridge[i][2] = 0;  // net (will be assigned by searchExistingNets)
  }
  
  if (debugNM) {
    Serial.print("Loaded ");
    Serial.print(newBridgeLength);
    Serial.println(" bridges from globalState");
  }
}

/// @brief INCREMENTAL: Load only NEW bridges starting from startIndex
/// This avoids reprocessing all existing bridges
void loadBridgesFromStateIncremental(int startIndex) {
  newBridgeLength = globalState.connections.numBridges;
  newBridgeIndex = startIndex;  // Start from previous count
  
  // Only copy NEW bridges (from startIndex onward)
  for (int i = startIndex; i < newBridgeLength && i < MAX_BRIDGES; i++) {
    newBridge[i][0] = globalState.connections.bridges[i][0];  // node1
    newBridge[i][1] = globalState.connections.bridges[i][1];  // node2
    newBridge[i][2] = 0;  // net (will be assigned by searchExistingNets)
  }
  
  if (debugNM) {
    Serial.print("Loaded ");
    Serial.print(newBridgeLength - startIndex);
    Serial.print(" NEW bridges (");
    Serial.print(startIndex);
    Serial.print(" -> ");
    Serial.print(newBridgeLength);
    Serial.println(")");
  }
}

void getNodesToConnect() // read in the nodes you'd like to connect
  {

  timeToNM = millis();

  if (debugNM)
    Serial.println("\n\n\rconnecting nodes into nets\n\r");

  for (int i = 0; i < newBridgeLength; i++) {
    // Read from newBridge array (populated from globalState or file)
    newNode1 = newBridge[i][0];
    newNode2 = newBridge[i][1];

    if (debugNM)
      printNodeOrName(newNode1);
    if (debugNM)
      Serial.print("-");
    if (debugNM)
      printNodeOrName(newNode2);
    if (debugNM)
      Serial.print("\n\r");

    if (newNode1 <= 0 || newNode2 <= 0) {
      globalState.connections.paths[i].net = -1;
      } else {
      searchExistingNets(newNode1, newNode2);
      }
    // printBridgeArray();

    newBridgeIndex++; // don't increment this until after the search because
    // we're gonna use it as an index to store the nets
// if (i < 7)
// {
    if (debugNM)
      // listSpecialNets();
      // }

      if (debugNM) {
        // listNets();
        }
    }
  if (debugNM)
    Serial.println("done");

  // OPTIMIZATION: Build node→net index after nets are regenerated
  // This enables O(1) lookups for display operations
  buildNodeToNetIndex();

  //  sortPathsByNet();
  }

/// @brief INCREMENTAL: Process only NEW bridges starting from startIndex
/// This extends existing nets without reprocessing everything
void getNodesToConnectIncremental(int startIndex) {
  timeToNM = millis();

  if (debugNM) {
    Serial.print("INCREMENTAL getNodesToConnect from index ");
    Serial.println(startIndex);
  }

  // CRITICAL: Start from startIndex, not 0
  for (int i = startIndex; i < newBridgeLength; i++) {
    // Read from newBridge array (populated from globalState or file)
    newNode1 = newBridge[i][0];
    newNode2 = newBridge[i][1];

    if (debugNM) {
      Serial.print("Processing NEW bridge [");
      Serial.print(i);
      Serial.print("]: ");
      printNodeOrName(newNode1);
      Serial.print("-");
      printNodeOrName(newNode2);
      Serial.print("\n\r");
    }

    if (newNode1 <= 0 || newNode2 <= 0) {
      globalState.connections.paths[i].net = -1;
    } else {
      // This will either add to existing net or create new net
      searchExistingNets(newNode1, newNode2);
    }

    newBridgeIndex++; 
  }
  
  if (debugNM) {
    Serial.print("Incremental processing complete. Processed ");
    Serial.print(newBridgeLength - startIndex);
    Serial.println(" new bridges.");
  }
  
  // OPTIMIZATION: Rebuild node→net index after incremental changes
  buildNodeToNetIndex();
}

int searchExistingNets(
    int node1,
    int node2) // search through existing nets for all nodes that match either
  // one of the new nodes (so it will be added to that net)
  {

  foundNode1Net = 0;
  foundNode2Net = 0;

  foundNode1inSpecialNet = node1;
  foundNode2inSpecialNet = node2;

  for (int i = 1; i < MAX_NETS; i++) {
    if (globalState.connections.nets[i].number <= 0) // stops searching if it gets to an unallocated net
      {
      break;
      }

    for (int j = 0; j < MAX_NODES; j++) {
      if (globalState.connections.nets[i].nodes[j] <= 0) {
        break;
        }

      if (globalState.connections.nets[i].nodes[j] == node1) {
        if (i > 7) {
          if (debugNM)
            Serial.print("found Node ");
          if (debugNM)
            printNodeOrName(node1);
          if (debugNM)
            Serial.print(" in Net ");
          if (debugNM)
            Serial.println(i);
          }

        if (globalState.connections.nets[i].specialFunction > 0) {
          foundNode1Net = i;
          foundNode1inSpecialNet = i;
          } else {
          foundNode1Net = i;
          }
        }
      if (globalState.connections.nets[i].nodes[j] == node2) {
        if (i > 7) {
          if (debugNM)
            Serial.print("found Node ");
          if (debugNM)
            printNodeOrName(node2);
          if (debugNM)
            Serial.print(" in Net ");
          if (debugNM)
            Serial.println(i);
          }

        if (globalState.connections.nets[i].specialFunction > 0) {
          foundNode2Net = i;
          foundNode2inSpecialNet = i;
          } else {
          foundNode2Net = i;
          }
        }
      }
    }

  if (foundNode1Net == foundNode2Net &&
      foundNode1Net >
          0) // if both nodes are in the same net, still add the bridge
    {

    addNodeToNet(foundNode1Net,
                 node1); // note that they both connect to node1's net
    addNodeToNet(foundNode1Net, node2);
    addBridgeToNet(foundNode1Net, node1, node2);
    globalState.connections.paths[newBridgeIndex].net = foundNode1Net;
    return 1;
    } else if ((foundNode1Net > 0 && foundNode2Net > 0) &&
               (foundNode1Net != foundNode2Net)) // if both nodes are in different
      // nets, combine them
      {
      if (foundNode1Net > 5 || foundNode2Net > 5) {
        combineNets(foundNode1Net, foundNode2Net);
        }
      return 2;
      } else if (foundNode1Net > 0 && node2 > 0) // if node1 is in a net and node2
        // is not, add node2 to node1's net
        {
        if (checkDoNotIntersectsByNode(foundNode1Net, node2) == 1) {
          if (debugNM)
            Serial.print("adding Node ");
          if (debugNM)
            printNodeOrName(node2);
          if (debugNM)
            Serial.print(" to Net ");
          if (debugNM)
            Serial.println(foundNode1Net);

          addNodeToNet(foundNode1Net, node2);
          addBridgeToNet(foundNode1Net, node1, node2);
          globalState.connections.paths[newBridgeIndex].net = foundNode1Net;
          } else {
          createNewNet();
          }

        return 3;
        } else if (foundNode2Net > 0 && node1 > 0) // if node2 is in a net and node1
          // is not, add node1 to node2's net
          {
          if (checkDoNotIntersectsByNode(foundNode2Net, node1) == 1) {
            if (debugNM)
              Serial.print("adding Node ");
            if (debugNM)
              printNodeOrName(node1);
            if (debugNM)
              Serial.print(" to Net ");
            if (debugNM)
              Serial.println(foundNode2Net);

            addNodeToNet(foundNode2Net, node1);
            addBridgeToNet(foundNode2Net, node1, node2);
            globalState.connections.paths[newBridgeIndex].net = foundNode2Net;
            } else {
            createNewNet();
            }
          return 4;
          }

        else {

    createNewNet(); // if neither node is in a net, create a new one

    return 0;
    }
  }

void combineNets(int foundNode1Net, int foundNode2Net) {
  // Serial.println("combineNets");
  // Serial.println(foundNode1Net);
  // Serial.println(foundNode2Net); ///still need to fix this


  if (checkDoNotIntersectsByNet(foundNode1Net, foundNode2Net) == 1) {
    int swap = 0;
    if ((foundNode2Net <= 5 && foundNode1Net <= 5)) {

      for (int i = 0; i < MAX_DNI; i++) {
        for (int j = 0; j < MAX_DNI; j++) {
          if ((globalState.connections.nets[foundNode1Net].doNotIntersectNodes[i] == foundNode1Net ||
               globalState.connections.nets[foundNode2Net].doNotIntersectNodes[j] == foundNode2Net)) {//&&
            //(globalState.connections.nets[foundNode1Net].doNotIntersectNodes[i] != -1 &&
            // globalState.connections.nets[foundNode2Net].doNotIntersectNodes[j] != -1)) {

            if (debugNM)
              Serial.print(
                  "can't combine Speeeeeeeecial Nets\n\r"); // maybe have it add a
            // bridge between them if
            // it's allowed?

            globalState.connections.paths[newBridgeIndex].net = -1;
            return;
            }
          }
        }
      addNodeToNet(foundNode1Net, newNode2);
      addNodeToNet(foundNode2Net, newNode1);
      addBridgeToNet(foundNode1Net, newNode1, newNode2);
      addBridgeToNet(foundNode2Net, newNode1, newNode2);

      if (debugNM)
        Serial.print(
            "can't combine Specccccccial Nets\n\r"); // maybe have it add a bridge
      // between them if it's allowed?

      globalState.connections.paths[newBridgeIndex].net = -1;
      } else {

      if (foundNode2Net <= 5) {
        swap = foundNode1Net;
        foundNode1Net = foundNode2Net;
        foundNode2Net = swap;
        }
      addNodeToNet(foundNode1Net, newNode1);
      addNodeToNet(foundNode1Net, newNode2);
      addBridgeToNet(foundNode1Net, newNode1, newNode2);
      globalState.connections.paths[newBridgeIndex].net = foundNode1Net;
      if (debugNM)
        Serial.print("combining Nets ");
      if (debugNM)
        Serial.print(foundNode1Net);
      if (debugNM)
        Serial.print(" and ");
      if (debugNM)
        Serial.println(foundNode2Net);

      for (int i = 0; i < MAX_NODES; i++) {
        if (globalState.connections.nets[foundNode2Net].nodes[i] == 0) {
          break;
          }

        addNodeToNet(foundNode1Net, globalState.connections.nets[foundNode2Net].nodes[i]);
        }

      for (int i = 0; i < MAX_NODES; i++) {   // the per-net table is
        // bridges[MAX_NODES][2] - reading to MAX_BRIDGES walked past it and
        // a full table's specialFunction=-1 read as a live bridge (sweep)
        if (globalState.connections.nets[foundNode2Net].bridges[i][0] == 0) {
          break;
          }

        addBridgeToNet(foundNode1Net, globalState.connections.nets[foundNode2Net].bridges[i][0],
                       globalState.connections.nets[foundNode2Net].bridges[i][1]);
        }
      for (int i = 0; i < MAX_DNI; i++) {
        if (globalState.connections.nets[foundNode2Net].doNotIntersectNodes[i] == 0) {
          break;
          }

        addNodeToNet(foundNode1Net, globalState.connections.nets[foundNode2Net].doNotIntersectNodes[i]);
        }
      for (int i = 0; i < newBridgeIndex;
           i++) // update the newBridge array to reflect the new net number
        {
        if (globalState.connections.paths[i].net == foundNode2Net) {
          if (debugNM)
            Serial.print("updating globalState.connections.paths[");
          if (debugNM)
            Serial.print(i);
          if (debugNM)
            Serial.print("].net from ");
          if (debugNM)
            Serial.print(globalState.connections.paths[i].net);
          if (debugNM)
            Serial.print(" to ");
          if (debugNM)
            Serial.println(foundNode1Net);

          globalState.connections.paths[i].net = foundNode1Net;
          }
        }
      if (debugNM)
        printBridgeArray();

      deleteNet(foundNode2Net);
      }
    }
  }

/// @brief checks if a bridge exists between two nodes
/// @param node1 
/// @param node2 can be -1 if you only want to check if node1 exists in at all
/// @return 1 if the bridge exists, 0 if it doesn't
int checkIfBridgeExistsLocal(int node1, int node2) {

  for (int i = 1; i < MAX_NETS; i++) {
    // Serial.print("checking net = ");
    // Serial.println(i);
    if (globalState.connections.nets[i].number <= 0) {
      break;
      }
    for (int j = 0; j < MAX_NODES; j++) {
      if (globalState.connections.nets[i].nodes[j] <= 0) {
        break;
        }
      if (globalState.connections.nets[i].nodes[j] == node1) {
        if (node2 == -1) {
          // Serial.print("found node1 in net ");
          // Serial.println(i);
          return 1;
          }
        for (int k = 0; k < MAX_NODES; k++) {
          if (globalState.connections.nets[i].nodes[k] == node2) {
            // Serial.print("found node2 in net ");
            // Serial.println(i);
            return 1;
            }

          }
        }
      }
    }
  return 0;
  }

void deleteNet(int netNumber) // make sure to check special function nets and
// clear connections to it
  {
  shiftNets(netNumber);
  }

int shiftNets(
    int deletedNet) // why in the ever-loving fuck does this work? there's no
  // recursion but somehow it moves all the nets
  {
  int lastNet;

  for (int i = MAX_NETS - 2; i > 0; i--) {
    if (globalState.connections.nets[i].number != 0) {
      lastNet = i;
      // if(debugNM) Serial.print("last net = ");
      // if(debugNM) Serial.println(lastNet);
      break;
      }
    }
  if (debugNM)
    Serial.print("deleted Net ");
  if (debugNM)
    Serial.println(deletedNet);

  // DisplayState custom names/colors are reconciled via reconcileAfterRebuild()
  // after nets are rebuilt from bridges in refreshConnections()

  for (int i = deletedNet; i < lastNet; i++) {
    globalState.connections.nets[i] = globalState.connections.nets[i + 1];
    globalState.connections.nets[i].name = netNameConstants[i];
    globalState.connections.nets[i].number = i;
    }
  // gpioNet[] records NET NUMBERS (populateSpecialFunctions): renumber them
  // with the shift, or a routable GPIO keeps pointing at a net that is now
  // someone else's. Sentinels (-1/-2/-3) are left alone.
  for (int g = 0; g < 10; g++) {
    if (gpioNet[g] == deletedNet) {
      gpioNet[g] = -1;
      } else if (gpioNet[g] > deletedNet && gpioNet[g] <= lastNet) {
      gpioNet[g]--;
      }
    }

  globalState.connections.nets[lastNet].number = 0;
  globalState.connections.nets[lastNet].name = netNameConstants[lastNet];
  globalState.connections.nets[lastNet].visible = 0;
  globalState.connections.nets[lastNet].specialFunction = -1;

  for (int i = 0; i < MAX_DNI; i++) {   // was 6 of the 8 entries (sweep)
    // globalState.connections.nets[lastNet].intersections[i] = 0;
    globalState.connections.nets[lastNet].doNotIntersectNodes[i] = 0;
    }
  for (int j = 0; j < MAX_NODES; j++) {
    if (globalState.connections.nets[lastNet].nodes[j] == 0) {
      break;
      }

    globalState.connections.nets[lastNet].nodes[j] = 0;
    }

  for (int j = 0; j < MAX_NODES; j++) {   // table is [MAX_NODES][2] (sweep)
    if (globalState.connections.nets[lastNet].bridges[j][0] == 0) {
      break;
      }

    globalState.connections.nets[lastNet].bridges[j][0] = 0;
    globalState.connections.nets[lastNet].bridges[j][1] = 0;
    }
  return lastNet;
  }

int findNodeInNet(int node) {
  // Serial.println("findNodeInNet");
  // Serial.print("node = ");
  //   Serial.println(node);
  for (int i = 1; i < MAX_NETS; i++) {

    for (int j = 0; j < MAX_NODES; j++) {
      if (globalState.connections.nets[i].nodes[j] == -1) {
        // continue; 
        break;
        }

      if (globalState.connections.nets[i].nodes[j] == node) {
        // Serial.print("found node ");
        // Serial.print(node);
        // Serial.print(" in net ");
        // Serial.println(globalState.connections.nets[i].number);
        return globalState.connections.nets[i].number;
        }
      }
    }
  // The GPIO / ADC fallbacks exist because those nodes can own a net without
  // appearing in nets[].nodes[] (populateSpecialFunctions records the net in
  // gpioNet[], and rebuildShownReadings walks PATHS for the ADCs - see the
  // comment at Peripherals.cpp's "We can't use nodeToNetIndex" ). Both arrays
  // hold NET NUMBERS, indexed by peripheral - every other reader in the tree
  // compares them against a net. They used to be compared against the NODE
  // being looked up, which is a different kind of number entirely:
  //
  //   - the intended lookup could never hit. RP_GPIO_1 is node 131 and ADC0
  //     is 110, while MAX_NETS is 60, so gpioNet[i] == node was unreachable
  //     for every real peripheral node.
  //   - what DID hit was a collision. Ask about breadboard row 6 while
  //     RP_GPIO_1 happens to sit on net 6 and this returned net 6 - a net row
  //     6 has nothing to do with. Bench, 2026-08-28: five nets on Kevin's
  //     board were named after unconnected 7447 legs that way
  //     (7SEG52's row-57 segment came back "7447_RBI"), and the same false
  //     hit tells PartLabels an unwired pin is wired.
  //
  // Keyed by node now, so the fallback answers the question it was written
  // for and stays silent otherwise.
  static const int gpioFallbackNodes[10] = {
    RP_GPIO_1, RP_GPIO_2, RP_GPIO_3, RP_GPIO_4, RP_GPIO_5,
    RP_GPIO_6, RP_GPIO_7, RP_GPIO_8, RP_UART_TX, RP_UART_RX,
    };
  for (int i = 0; i < 10; i++) {
    if (node == gpioFallbackNodes[i] && gpioNet[i] > 0) return gpioNet[i];
    }

  // showADCreadings[] is sized 8 but only 0-4 are ever written (ADC0-ADC4);
  // 0 means "not on a net".
  static const int adcFallbackNodes[5] = { ADC0, ADC1, ADC2, ADC3, ADC4 };
  for (int i = 0; i < 5; i++) {
    if (node == adcFallbackNodes[i] && showADCreadings[i] > 0)
      return showADCreadings[i];
    }

  return -1;
  }

void createNewNet() // add those nodes to a new net
  {
  int newNetNumber = findFirstUnusedNetIndex();
  if (newNetNumber < 0 || newNetNumber >= MAX_NETS - 2) {
    Serial.println("all nets used - connection not added (too many nets)");
    globalState.connections.paths[newBridgeIndex].net = -1;
    return;
  }
  globalState.connections.nets[newNetNumber].number = newNetNumber;

  // Always use default name - custom names are looked up from DisplayState by net number
  globalState.connections.nets[newNetNumber].name = netNameConstants[newNetNumber];

  globalState.connections.nets[newNetNumber].specialFunction = -1;

  addNodeToNet(newNetNumber, newNode1);

  addNodeToNet(newNetNumber, newNode2);

  addBridgeToNet(newNetNumber, newNode1, newNode2);

  globalState.connections.paths[newBridgeIndex].net = newNetNumber;
  }

void addBridgeToNet(uint16_t netToAddBridge, int16_t node1,
                    int16_t node2) // just add those nodes to the net
  {
  int newBridgeIndex = findFirstUnusedBridgeIndex(netToAddBridge);
  if (newBridgeIndex < 0 || newBridgeIndex >= MAX_NODES) {
    Serial.print("net ");
    Serial.print(netToAddBridge);
    Serial.println(" bridge table full - connection listed but not tracked per-net");
    return;
  }
  globalState.connections.nets[netToAddBridge].bridges[newBridgeIndex][0] = node1;
  globalState.connections.nets[netToAddBridge].bridges[newBridgeIndex][1] = node2;
  }

void populateSpecialFunctions(int net, int node) {
  int foundGPIO = 0;
  // Serial.println("populating special functions\n\r");
  // Serial.print("node = ");
  //   Serial.println(node);
  // for (int i = 0; i < 10; i++) {
  //   if (gpioNet[i] != -2) {
  //     gpioNet[i] = -1;
  //     }
  //   }

  switch (node) {
    case RP_GPIO_1:
      if (gpioNet[0] != -2) {
        gpioNet[0] = net;
        foundGPIO = 1;
        }
      break;
    case RP_GPIO_2:
      if (gpioNet[1] != -2) {
        gpioNet[1] = net;
        foundGPIO = 1;
        }
      break;
    case RP_GPIO_3:
      if (gpioNet[2] != -2) {
        gpioNet[2] = net;
        foundGPIO = 1;
        }
      break;
    case RP_GPIO_4:
      if (gpioNet[3] != -2) {
        gpioNet[3] = net;
        foundGPIO = 1;
        }
      break;
    case RP_GPIO_5:
      if (gpioNet[4] != -2) {
        gpioNet[4] = net;
        foundGPIO = 1;
        }
      break;
    case RP_GPIO_6:
      if (gpioNet[5] != -2) {
        gpioNet[5] = net;
        foundGPIO = 1;
        }
      break;
    case RP_GPIO_7:
      if (gpioNet[6] != -2) {
        gpioNet[6] = net;
        foundGPIO = 1;
        }
      break;
    case RP_GPIO_8:
      if (gpioNet[7] != -2) {
        gpioNet[7] = net;
        foundGPIO = 1;
        }
      break;
    case RP_UART_TX:
      if (gpioNet[8] != -2) {
        gpioNet[8] = net;
        foundGPIO = 1;
        }
      break;
    case RP_UART_RX:
      if (gpioNet[9] != -2) {
        gpioNet[9] = net;
        foundGPIO = 1;
        }
      break;

    }
  if (foundGPIO == 1) {
    //     for (int i = 0; i < 8; i++)
    //     {
    // // Serial.print("gpioNet[");
    // // Serial.print(i);
    // // Serial.print("] = ");
    // // Serial.println(gpioNet[i]);

    //     }
    }
  }

static void updateCurrentSenseNetName(int netNumber) {
  if (netNumber <= 0 || netNumber >= MAX_NETS) {
    return;
  }

  netStruct& net = globalState.connections.nets[netNumber];
  bool hasPlus = false;
  bool hasMinus = false;

  for (int i = 0; i < MAX_NODES; i++) {
    int16_t node = net.nodes[i];
    if (node == 0) {
      break;
    }
    if (node == ISENSE_PLUS) {
      hasPlus = true;
    } else if (node == ISENSE_MINUS) {
      hasMinus = true;
    }
  }

  if (hasPlus && !hasMinus) {
    net.name = CURRENT_SENSE_PLUS_NAME;
    return;
  }

  if (hasMinus && !hasPlus) {
    net.name = CURRENT_SENSE_MINUS_NAME;
    return;
  }

  if (!hasPlus && !hasMinus && net.name != nullptr) {
    if (strcmp(net.name, CURRENT_SENSE_PLUS_NAME) == 0 ||
        strcmp(net.name, CURRENT_SENSE_MINUS_NAME) == 0) {
      net.name = netNameConstants[netNumber];
    }
  }
}

void addNodeToNet(int netToAddNode, int node) {
  int newNodeIndex = findFirstUnusedNodeIndex(
      netToAddNode); // using a function lets us add more error checking later
  // and maybe shift the nodes down so they're left justified
  populateSpecialFunctions(netToAddNode, node);
  for (int i = 0; i < MAX_NODES; i++) {
    if (globalState.connections.nets[netToAddNode].nodes[i] == 0) {
      break;
      }

    if (globalState.connections.nets[netToAddNode].nodes[i] == node) {
      if (debugNM)
        Serial.print("Node ");
      if (debugNM)
        printNodeOrName(node);
      if (debugNM)
        Serial.print(" is already in Net ");
      if (debugNM)
        Serial.print(netToAddNode);
      if (debugNM)
        Serial.print(", still adding to net\n\r");
      return;
      // break;
      }
    }

  if (newNodeIndex < 0 || newNodeIndex >= MAX_NODES) {
    if (debugNM) {
      Serial.print("net ");
      Serial.print(netToAddNode);
      Serial.println(" is full - node not added (too many rows in one net)");
    }
    return;
  }
  globalState.connections.nets[netToAddNode].nodes[newNodeIndex] = node;
  updateCurrentSenseNetName(netToAddNode);
  }

int findFirstUnusedNetIndex() // search for a free globalState.connections.nets[]
  {
  // MAX_NETS-2 (FAKE_GPIO_TDM_NET) and MAX_NETS-1 (EPHEMERAL_PATH_NET) are
  // sentinels the router rewrites paths onto - never hand them to a real net.
  for (int i = 0; i < MAX_NETS - 2; i++) {
    if (globalState.connections.nets[i].nodes[0] <= 0) {
      if (debugNM)
        Serial.print("found unused Net ");
      if (debugNM)
        Serial.println(i);

      return i;
      break;
      }
    }
  return 0x7f;
  }

int findFirstUnusedBridgeIndex(int netNumber) {
  // The per-net table is bridges[MAX_NODES][2] - scanning to MAX_BRIDGES
  // (72/128) read PAST it, and the 0x7f fallback wrote even further: on a
  // 25+-bridge GND bus the overflow landed in the net's DNI safety list and
  // marched into the neighbor net's name pointer on every rebuild (sweep
  // finding, high). Full table = refuse, never write out of bounds.
  for (int i = 0; i < MAX_NODES; i++) {
    if (globalState.connections.nets[netNumber].bridges[i][0] == 0) {
      // if(debugNM) Serial.print("found unused bridge ");
      // if(debugNM) Serial.println(i);

      return i;
      break;
      }
    }
  return 0x7f;
  }

int findFirstUnusedNodeIndex(int netNumber) // search for a free globalState.connections.nets[]
  {
  for (int i = 0; i < MAX_NODES; i++) {
    if (globalState.connections.nets[netNumber].nodes[i] == 0) {
      // if(debugNM) Serial.printf("found unused node index globalState.connections.nets[%d].
      // node[%d]\n\r", netNumber, i);
      //  if(debugNM) Serial.println(i);

      return i;
      break;
      }
    }
  return 0x7f;
  }

/// @brief checks if a connection is allowed by checking doNotIntersect rules
/// @param netToCheck1 the first net
/// @param netToCheck2 the second net
/// @return true if the connection is allowed, false otherwise
int checkDoNotIntersectsByNet(int netToCheck1, int netToCheck2) // If you're searching DNIs by net, there
// won't be any valid ways to make a new
// net with both nodes, so its skipped
  {

  for (int i = 0; i < MAX_DNI; i++) {
    if (globalState.connections.nets[netToCheck1].doNotIntersectNodes[i] == 0) {
      break;
      }

    for (int j = 0; j < MAX_NODES;
         j++) {

      if (debugNM) Serial.print
      (globalState.connections.nets[netToCheck1].doNotIntersectNodes[i]);
      if (debugNM) Serial.print("-");
      if (debugNM) Serial.println(globalState.connections.nets[netToCheck2].nodes[j]);

      if (globalState.connections.nets[netToCheck2].nodes[j] == 0) {
        break;
        }

      if (globalState.connections.nets[netToCheck1].doNotIntersectNodes[i] ==
          globalState.connections.nets[netToCheck2].nodes[j]) {
        if (debugNM)
          Serial.print("Net ");
        if (debugNM)
          printNodeOrName(netToCheck2);
        if (debugNM)
          Serial.print(" can't be combined with Net ");
        if (debugNM)
          Serial.print(netToCheck1);
        if (debugNM)
          Serial.print(" due to Do Not Intersect rules, skipping\n\r");
        globalState.connections.paths[newBridgeIndex].skip = true;
        globalState.connections.paths[newBridgeIndex].net = -1;
        return 0;
        }
      }
    // if(debugNM) Serial.println (" ");
    }

  for (int i = 0; i < MAX_DNI; i++) {
    if (globalState.connections.nets[netToCheck2].doNotIntersectNodes[i] == 0) {
      break;
      }

    for (int j = 0; j < MAX_NODES; j++) {
      if (globalState.connections.nets[netToCheck1].nodes[j] == 0) {
        break;
        }

      if (globalState.connections.nets[netToCheck2].doNotIntersectNodes[i] ==
          globalState.connections.nets[netToCheck1].nodes[j]) {
        if (debugNM)
          Serial.print("Net ");
        printNodeOrName(netToCheck2);
        if (debugNM)
          Serial.print(" can't be combined with Net ");
        if (debugNM)
          Serial.print(netToCheck1);
        if (debugNM)
          Serial.print(" due to Do Not Intersect rules, skipping\n\r");
        globalState.connections.paths[newBridgeIndex].net = -1;
        return 0;
        }
      }
    }

  return 1; // return 1 if it's ok to connect these nets
  }

/// @brief checks if a connection is allowed by checking doNotIntersect rules
/// @param netToCheck the net to check
/// @param nodeToCheck the node to check
/// @return true if the connection is allowed, false otherwise
int checkDoNotIntersectsByNode(
    int netToCheck,
    int nodeToCheck) // make sure none of the nodes on the net violate
  // doNotIntersect rules, exit and warn
  {

  for (int i = 0; i < MAX_DNI; i++) {
    if (globalState.connections.nets[netToCheck].doNotIntersectNodes[i] == 0) {
      break;
      }

    if (globalState.connections.nets[netToCheck].doNotIntersectNodes[i] == nodeToCheck) {
      if (debugNM)
        Serial.print("Node ");
      if (debugNM)
        printNodeOrName(nodeToCheck);
      if (debugNM)
        Serial.print(" is not allowed on Net ");
      if (debugNM)
        Serial.print(netToCheck);
      if (debugNM)
        Serial.print(
            " due to Do Not Intersect rules, a new net will be created\n\r");
      return 0;
      }
    }

  return 1; // return 1 if it's ok to connect these nets
  }
int floatingTermColors[10] = { 203, 215, 221, 192, 117, 75, 176,213, 180, 147 };

int railTermColors[5] = { 48, 197, 199, 222, 116 };


/// @brief 256-colour index for a net's terminal text. A net whose LED colour
/// was never assigned (packed RGB 0 - the probe feed BUF_IN -> GP_x, or any
/// net assignNetColors skipped) used to map to index 0 = black, invisible on
/// a dark terminal; those print grey instead (Kevin, 2026-09-02).
int netTermColorIndex(int netIndex) {
  uint32_t rgb = packRgb(netColors[netIndex]);
  if (rgb == 0) {
    return 244; // xterm grey50
  }
  return colorToVT100(rgb);
}

void assignTermColor(int startIndex) {
#ifdef TERM_COLOR_NETS


  for (int i = (startIndex < 1 ? 1 : startIndex); i < 6; i++) {
    globalState.connections.nets[i].termColor = railTermColors[i - 1];
    // changeTerminalColor(globalState.connections.nets[i].termColor);
    // Serial.print("globalState.connections.nets[");
    // Serial.print(i);
    // Serial.print("].termColor = ");
    // Serial.println(globalState.connections.nets[i].termColor);
    // changeTerminalColor();
    }

  for (int i = startIndex; i < numberOfNets; i++) {
    if (globalState.connections.nets[i].nodes[0] > 0) {
      globalState.connections.nets[i].termColor = netTermColorIndex(i);
      }
    // changeTerminalColor(globalState.connections.nets[i].termColor);
    // Serial.print("globalState.connections.nets[");
    // Serial.print(i);
    // Serial.print("].termColor = ");
    // Serial.println(globalState.connections.nets[i].termColor);
    // changeTerminalColor();
    }
#endif

  }




// Is the host still DRAINING this port? Adafruit CDC write() spins forever
// while the port is open and its TX FIFO stays full, so a burst into a host
// that stopped reading (a choked terminal renderer) hangs core 0 on the first
// write. Flush first: TinyUSB holds a partial packet in the FIFO until
// something flushes it, so bytes already queued (the "netlist" header) count
// against the floor for as long as we wait. The floor is one bulk packet,
// not the old 120 - the OG's TX FIFO is 128 (custom_tusb_config.h), and 120
// free was only ever true with it empty, so 'n' printed nothing there
// (Kevin, 2026-09-10). A wedged host sits at ~0 either way.
static bool hostDraining(Stream* stream, unsigned long waitMs) {
  const int kDrainFloor = 64;
  stream->flush();
  unsigned long t0 = millis();
  while (stream->availableForWrite() < kDrainFloor && millis() - t0 < waitMs) {
    delay(5);
  }
  return stream->availableForWrite() >= kDrainFloor;
}

/// @brief list all nets
/// @param liveUpdate 0 = no live update, 1 = live update
void listNets(int liveUpdate, Stream *stream)
  {
  // stream->print("liveUpdate: ");
  // stream->println(liveUpdate);
  int boldNode = highlightedRow;
  int boldNet = highlightedNet;

  int lastGPIO[10];
  float lastADC[8];
  float lastFakeGpioVoltage[MAX_FAKE_GP_IN];  // Track fake GPIO input voltages for live update
  for (int i = 0; i < 10; i++) {
    lastGPIO[i] = gpioReading[i];
    }
  for (int i = 0; i < 8; i++) {
    lastADC[i] = adcReadings[i];
    }
  for (int i = 0; i < MAX_FAKE_GP_IN; i++) {
    if (fakeGpioInputs[i].active && fakeGpioInputs[i].tdmSlot >= 0 && fakeGpioInputs[i].tdmSlot < TDM_MAX_CHANNELS) {
      lastFakeGpioVoltage[i] = tdmInputs.channels[fakeGpioInputs[i].tdmSlot].lastVoltage;
    } else {
      lastFakeGpioVoltage[i] = 0.0f;
    }
  }

    int showFakeGPIO = 0;

  if (liveUpdate < 0) {
    liveUpdate = 0;
    } else if (liveUpdate >= 0 && stream != &USBSer3) {
      liveUpdate = 1;
      }

    // stream->print("liveUpdate: ");
    // stream->println(liveUpdate);

    ///0 = none, 1 = adc, 2 = gpio input, 3 = gpio output, 4 = uart tx, 5 = uart rx, 6 = fake gpio input
    int netsShowingSpecial[MAX_NETS];
    int netsFakeGpioSlot[MAX_NETS];  // Track fake GPIO slot for type 6
    // int netsShowingSpecialIndex = 0;
    int showVoltage = 0;
    int showGPIO = 0;
    for (int i = 0; i <= numberOfNets; i++) {
      netsShowingSpecial[i] = 0;
      netsFakeGpioSlot[i] = -1;
      }
    // First scan all nets to check for ADC and GPIO nodes
    for (int i = 6; i <= numberOfNets; i++) {
      if (globalState.connections.nets[i].nodes[0] <= 0) continue; // Skip empty nets

      for (int j = 0; j < MAX_NODES; j++) {
        if (globalState.connections.nets[i].nodes[j] <= 0) break; // End of nodes for this net

        // Check for ADC nodes (ADC0-ADC7)
        // Values from JumperlessDefines.h: ADC0(110), ADC1(111), ADC2(112), ADC3(113), ADC4(114), ADC7(115)
        if ((globalState.connections.nets[i].nodes[j] >= ADC0 && globalState.connections.nets[i].nodes[j] <= ADC4) ||
            globalState.connections.nets[i].nodes[j] == ADC7 ) {
          // stream->print("adc  ");
          // stream->println(globalState.connections.nets[i].nodes[j]);
          showVoltage = 1;
          netsShowingSpecial[i] = 1;
          }

        if (globalState.connections.nets[i].nodes[j] >= FAKE_GP_IN_0 && globalState.connections.nets[i].nodes[j] <= FAKE_GP_IN_31) {
          // Fake GPIO input - use type 6 and track the slot
          showVoltage = 1;
          showFakeGPIO = 1;
          netsShowingSpecial[i] = 6;  // New type for fake GPIO inputs
          netsFakeGpioSlot[i] = globalState.connections.nets[i].nodes[j] - FAKE_GP_IN_0;
          }

        // Check for GPIO nodes (RP_GPIO_1-RP_GPIO_8)
        // Values from JumperlessDefines.h: RP_GPIO_1(131)-RP_GPIO_4(134), RP_GPIO_5(135)-RP_GPIO_8(138)
        if ((globalState.connections.nets[i].nodes[j] >= RP_GPIO_1 && globalState.connections.nets[i].nodes[j] <= RP_GPIO_4) ||
            (globalState.connections.nets[i].nodes[j] >= RP_GPIO_5 && globalState.connections.nets[i].nodes[j] <= RP_GPIO_8)) {
          // stream->print("gpio");
          // stream->println(globalState.connections.nets[i].nodes[j]);
          showGPIO = 1;
          if (gpioState[globalState.connections.nets[i].nodes[j] - RP_GPIO_1] == 0) {
            netsShowingSpecial[i] = 3;
            } else {
            netsShowingSpecial[i] = 2;
            }
          }

        // Check for UART pins which are also GPIO pins
        if (globalState.connections.nets[i].nodes[j] == RP_UART_TX) {
          showGPIO = 1;
          netsShowingSpecial[i] = 4;
          }
        if (globalState.connections.nets[i].nodes[j] == RP_UART_RX) {
          showGPIO = 1;
          netsShowingSpecial[i] = 5;
          }

        // Early exit if we found both types
        // if (showVoltage && showGPIO) break;
        }

      // Early exit from outer loop if we found both types
      // if (showVoltage && showGPIO) break;
      }
    int maxNodes = 0;
    int maxChars = 0;

    for (int i = 6; i < numberOfNets; i++) {
      if (globalState.connections.nets[i].nodes[0] > 0) {
        int nodeCount = 0;
        int charCount = 0;
        // Count all nodes in this net
        for (int j = 0; j < MAX_NODES; j++) {
          if (globalState.connections.nets[i].nodes[j] > 0) {
            nodeCount++;
            // Calculate characters for this node using definesToChar
            if (j > 0) {
              charCount += 1; // Add 1 for comma
              }

            // Get character length based on node value
            if (globalState.connections.nets[i].nodes[j] >= 100) {
              charCount += strlen(definesToChar(globalState.connections.nets[i].nodes[j], 0)); // Short form
              } else if (globalState.connections.nets[i].nodes[j] >= NANO_D0) {
                charCount += strlen(definesToChar(globalState.connections.nets[i].nodes[j], 0)); // Short form
                } else {
                // For numeric nodes, calculate digits
                int node = globalState.connections.nets[i].nodes[j];
                if (node == 0) charCount += 1;
                else {
                  int digits = 0;
                  while (node > 0) {
                    digits++;
                    node /= 10;
                    }
                  charCount += digits;
                  }
                }
            } else {
            // Once we hit a zero, we've reached the end of nodes for this net
            break;
            }
          }
        // Update maxNodes if this net has more nodes
        if (nodeCount > maxNodes) {
          maxNodes = nodeCount;
          }
        // Update maxChars if this net has more characters
        if (charCount > maxChars) {
          maxChars = charCount;
          }
        }
      }

    // stream->print("maxNodes: ");
    // stream->println(maxNodes);
    // stream->print("maxChars: ");
    // stream->println(maxChars);
    // stream->print("showVoltage: ");
    // stream->println(showVoltage);
    // stream->print("showGPIO: ");
    // stream->println(showGPIO);



    int lineCount = 0;

    // if (liveUpdate == 1) {
    //   stream->println("\tlive update mode");
    //   stream->println("\t  (send any character to exit)");
    //   lineCount+=2;
    //   }

    // Never start a listing into a wedged port (hostDraining above).
    // Draining hosts pass this in a USB frame or two.
    if (!hostDraining(stream, 500)) return;

    stream->print("\n\rIndex\tName\t\tVoltage\t    Nodes\t\n\r");

    // live-update reprint holdoff - a floating GPIO input flips its reading
    // constantly, and reprinting the whole colored listing on every flip
    // flooded the app terminal until its renderer choked (bench, 2026-08-27)
    unsigned long lastReprintMs = millis();

    do {



      int tabs = 0;

      int showingSpecial = 0;

      for (int i = 1; i < numberOfNets; i++) {

        int floatingTermColor = -1;

        if (i == 6) {
          stream->printf("\033[0m");
          stream->print("\n\rIndex\tName\t\tColor\t    Nodes");

          lineCount += 2;

          if (showGPIO == 1 && showVoltage == 1) {
            for (int i = 0; i < maxChars; i++) {
              stream->print(" ");
              }
            stream->print("ADC / GPIO");
            }

          else if (showVoltage == 1) {
            for (int i = 0; i < maxChars; i++) {
              stream->print(" ");
              }
            stream->print(" Voltage");
            }


          else if (showGPIO == 1) {
            for (int i = 0; i < maxChars; i++) {
              stream->print(" ");
              }
            stream->print(" GPIO");
            }

          stream->println(" ");
          lineCount += 1;
          }
        for (int j = 0; j < 10; j++) {
          if (gpioNet[j] == i) {
            floatingTermColor = floatingTermColors[j];
            stream->printf("\033[38;5;%dm", floatingTermColors[j]);
            break;
            }
          }

        if (floatingTermColor == -1 && i >= 6) {
        stream->printf("\033[38;5;%dm", netTermColorIndex(i));
          } else if (floatingTermColor == -1 && i < 6) {
            stream->printf("\033[38;5;%dm", railTermColors[i - 1]);
            }

          if (globalState.connections.nets[i].number == 0 ||
              globalState.connections.nets[i].nodes[0] ==
                  -1) // stops searching if it gets to an unallocated net
            {
            // stream->print("Done listing nets");
            break;
            }

          int gpioOrAdcNumber = 0;

          if (netsShowingSpecial[i] != 0) {
            // scan EVERY node for the ADC/GPIO member (the old unconditional
            // break looked at nodes[0] only, so a net whose special node was
            // not first showed channel 0's reading)
            bool foundSpecial = false;
            for (int j = 0; j < MAX_NODES && !foundSpecial; j++) {
              if (globalState.connections.nets[i].nodes[j] <= 0) {
                break;
                }
              for (int k = 0; k < 8; k++) {
                if (globalState.connections.nets[i].nodes[j] == ADC0 + k || globalState.connections.nets[i].nodes[j] == RP_GPIO_1 + k) {
                  gpioOrAdcNumber = k;
                  foundSpecial = true;
                  break;
                  }
                }
              }
            }

          // if (gpioOrAdcNumber != 0) {
          //   stream->println(gpioOrAdcNumber);
          // }



       // stream->print("\n\r ");
          stream->print(i);
          stream->print("\t ");
          // Check for custom name in DisplayState first (tracked by net number)
          const char* customName = globalState.display.getNetName(i);
          int netNameLength = stream->print(customName ? customName : globalState.connections.nets[i].name);
          if (netNameLength < 8) {
            stream->print("\t");
            }
          stream->print("\t ");

          if (netsShowingSpecial[i] == 2 || netsShowingSpecial[i] == 3) {
            stream->print("\b\b* ");
            if (gpioReading[gpioOrAdcNumber] == 0) {

              if (TERM_SUPPORTS_RGB == 0 && TERM_SUPPORTS_ANSI_COLORS == 1)
                {
                stream->printf("\033[38;5;%dm%s", netTermColorIndex(i), "green  - l");
                } else if (TERM_SUPPORTS_RGB == 1 && TERM_SUPPORTS_ANSI_COLORS == 1)
                  {
                  stream->printf("\033[38;2;0;255;0m%s\033[0m", "green  - l");
                  } else {
                  stream->print("green  - l");
                  }

              } else if (gpioReading[gpioOrAdcNumber] == 1) {
                if (TERM_SUPPORTS_RGB == 0 && TERM_SUPPORTS_ANSI_COLORS == 1)
                  {
                  stream->printf("\033[38;5;%dm%s", netTermColorIndex(i), "red    - h");
                  } else if (TERM_SUPPORTS_RGB == 1 && TERM_SUPPORTS_ANSI_COLORS == 1)
                    {
                    stream->printf("\033[38;2;255;0;0m%s", "red    - h");
                    } else {
                    stream->print("red    - h");
                    }
                } else {
                int length = 0;
                if (TERM_SUPPORTS_RGB == 0 && TERM_SUPPORTS_ANSI_COLORS == 1)
                  {
                  hsvColor hsv;
                  hsv.h = gpioAnimationBaseHues[gpioOrAdcNumber];
                  hsv.s = 20;
                  hsv.v = 255;

                  uint32_t color = HsvToRaw(hsv);
                  length = stream->printf("\033[38;5;%dm%-7s- f", floatingTermColors[gpioOrAdcNumber], colorToName(gpioAnimationBaseHues[gpioOrAdcNumber], -1));

                  } else if (TERM_SUPPORTS_RGB == 1 && TERM_SUPPORTS_ANSI_COLORS == 1)
                    {
                    length = stream->printf("\033[38;2;255;255;30m%s - f", colorToName(gpioAnimationBaseHues[gpioOrAdcNumber], -1));
                    } else {

                    length = stream->print(colorToName(gpioAnimationBaseHues[gpioOrAdcNumber], -1));
                    length += stream->print(" - f");
                    }
                  for (int i = 0; i < 10 - length; i++) {
                    stream->print(" ");
                    }

                }
            } else {


            //itoa(colorToVT100(packRgb(netColors[i])), colorString, 10);
            if (TERM_SUPPORTS_RGB == 0 && TERM_SUPPORTS_ANSI_COLORS == 1)
              {
              if (i < 6) {




                stream->printf("\033[38;5;%dm", railTermColors[i - 1]);
                int spaces = 0;
                switch (i) {
                  case 1:
                    spaces = stream->print("0 V       ");
                    break;
                  case 2:
#if defined(OG_JUMPERLESS)
                    spaces = stream->print("5.00 V"); // the header's 5V pin (special net 2 on the OG)
#else
                    spaces = stream->printf("%-.2f V", globalState.power.topRail);
#endif
                    break;
                  case 3:
#if defined(OG_JUMPERLESS)
                    spaces = stream->print("3.30 V"); // the header's 3V3 pin (special net 3 on the OG)
#else
                    spaces = stream->printf("%-.2f V", globalState.power.bottomRail);
#endif
                    break;
                  case 4:
                    spaces = stream->printf("%-.2f V", globalState.power.dac0);
                    break;
                  case 5:
                    spaces = stream->printf("%-.2f V", globalState.power.dac1);
                    break;
                  }

                for (int i = 0; i < 10 - spaces; i++) {
                  stream->print(" ");
                  }



                } else {
                // Use effective color (checks DisplayState for custom colors)
                rgbColor effectiveColor = getEffectiveNetColor(i);
                stream->printf("\033[38;5;%dm%s", colorToVT100(packRgb(effectiveColor)), getEffectiveNetColorName(i));
                }
              } else if (TERM_SUPPORTS_RGB == 1 && TERM_SUPPORTS_ANSI_COLORS == 1)
                {
                // Use effective color (checks DisplayState for custom colors)
                rgbColor effectiveColor = getEffectiveNetColor(i);
                hsvColor color = RgbToHsv(effectiveColor);
                color.v = 255;

                rgbColor rgb = HsvToRgb(color);
                char colorString[10];

                char colorR[4];
                char colorG[4];
                char colorB[4];

                itoa(rgb.r, colorR, 10);
                itoa(rgb.g, colorG, 10);
                itoa(rgb.b, colorB, 10);

                stream->printf("\033[38;2;%s;%s;%sm%s", colorR, colorG, colorB, getEffectiveNetColorName(i));
                } else {
                stream->print(getEffectiveNetColorName(i));
                }

              // stream->print(colorToVT100(packRgb(netColors[i])));
    //lineCount+=1;
              // for (int c = 0; c < 128 ; c++) {
              //   stream->printf("\033[%dm%d\033[0m", c, c);
              //   stream->print(" ");
              // }
            }


          stream->print("  ");

          int showVoltage = 0;

          tabs = 0;
          for (int j = 0; j < MAX_NODES; j++) {
            if (brightenedNode == globalState.connections.nets[i].nodes[j]) {
              stream->printf("\033[7m");
              }
            tabs += printNodeOrName(globalState.connections.nets[i].nodes[j], 0, i, stream);
            if (brightenedNode == globalState.connections.nets[i].nodes[j]) {
              stream->printf("\033[27m");
              }
            // if (brightenedNode == globalState.connections.nets[i].nodes[j]) {
            //   if (floatingTermColor != -1) {
            //     stream->printf("\033[38;5;%dm", floatingTermColors[gpioOrAdcNumber]);
            //     } else {
            //     stream->printf("\033[38;5;%dm", colorToVT100(packRgb(netColors[i])));
            //     }
              //stream->printf("\033[0m");



            if (globalState.connections.nets[i].nodes[j + 1] == 0) {
              break;
              } else {

              tabs += stream->print(",");
              }
            }

          for (int i = tabs; i < maxChars; i++) {
            stream->print(" ");
            }
          stream->print("\t    ");

          if (netsShowingSpecial[i] != 0) {
            if (netsShowingSpecial[i] == 1) {
              // Regular ADC - display with color
              float voltage = adcReadings[gpioOrAdcNumber];
              if (voltage < 0.03 && voltage > -0.03) {
                voltage = 0.00;
                }
              // Apply voltage color using measurementToColor
              uint32_t vColor = measurementToColor(voltage, -8.0, 8.0);
              if (TERM_SUPPORTS_ANSI_COLORS == 1) {
                stream->printf("\033[38;5;%dm", colorToAnsi(vColor));
              }
              if (voltage < 0.0) {
                stream->print("\b");
                }
              stream->print(voltage, 2);
              stream->print(" V");

              } else if (netsShowingSpecial[i] == 6) {
                // Fake GPIO input - get voltage from TDM and display with color
                int slot = netsFakeGpioSlot[i];
                float voltage = 0.0f;
                if (slot >= 0 && slot < MAX_FAKE_GP_IN && fakeGpioInputs[slot].active) {
                  int tdmSlot = fakeGpioInputs[slot].tdmSlot;
                  if (tdmSlot >= 0 && tdmSlot < TDM_MAX_CHANNELS) {
                    voltage = tdmInputs.channels[tdmSlot].lastVoltage;
                    }
                  }
                if (voltage < 0.03 && voltage > -0.03) {
                  voltage = 0.00;
                  }
                // Apply voltage color using measurementToColor
                uint32_t vColor = measurementToColor(voltage, -8.0, 8.0);
                if (TERM_SUPPORTS_ANSI_COLORS == 1) {
                  stream->printf("\033[38;5;%dm", colorToAnsi(vColor));
                }
                if (voltage < 0.0) {
                  stream->print("\b");
                  }
                stream->print(voltage, 2);
                stream->print(" V");



              } else if (netsShowingSpecial[i] == 2) {
                if (gpioReading[gpioOrAdcNumber] == 0) {
                  stream->print("input - low");
                  } else if (gpioReading[gpioOrAdcNumber] == 1) {
                    stream->print("input - high");
                    } else {
                    stream->print("input - floating");
                    }
                } else if (netsShowingSpecial[i] == 3) {
                  if (gpioState[gpioOrAdcNumber] == 0) {
                    stream->print("output - high");
                    } else if (gpioState[gpioOrAdcNumber] == 1) {
                      stream->print("output - low");
                      }
                  }
            }
          // stream->print("netsShowingSpecial[");
          // stream->print(i);
          // stream->print("]: ");
          // stream->println(netsShowingSpecial[i]);


          tabs = 0;

          // for (int i = 0; i < 3 - (tabs / 8); i++) {
          //   stream->print("\t");
          //   }
          //stream->print(changedNetColors[i].color, HEX);
          // stream->println();
          stream->println();
          lineCount += 1;
        }


      stream->printf("\033[0m");


      stream->flush();



      // if (probing.checkProbeButton() != 0) {
      //   blockProbeButton = 500;
      //   blockProbeButtonTimer = millis();
      //   liveUpdate = 0;
      //   }

        //     stream->print("liveUpdate = ");
        // stream->println(liveUpdate);
        // stream->flush();

      if (liveUpdate == 1) {
        // stream->println(lineCount);


        int changed = 0;

        unsigned long startTime = millis();
        //stream->print("\033[2J\033[H");
        // `changed` is sticky: the loop holds until the reprint holdoff
        // expires, so no update is lost - just rate-capped (~5/s)
        while (stream->available() == 0 && liveUpdate == 1 &&
               (changed == 0 || millis() - lastReprintMs < 200)) {
          //stream->println("waiting for serial");
          for (int i = 0; i < 10; i++) {
            if (lastGPIO[i] != gpioReading[i]) {
              changed = 1;
              lastGPIO[i] = gpioReading[i];
              }
            }
          for (int i = 0; i < 8; i++) {
            if (fabs(lastADC[i] - adcReadings[i]) > 0.02) {
              changed = 1;
              lastADC[i] = adcReadings[i];
              }
            }
          // Check fake GPIO input voltage changes
          for (int i = 0; i < MAX_FAKE_GP_IN; i++) {
            if (fakeGpioInputs[i].active && fakeGpioInputs[i].tdmSlot >= 0 && fakeGpioInputs[i].tdmSlot < TDM_MAX_CHANNELS) {
              float currentVoltage = tdmInputs.channels[fakeGpioInputs[i].tdmSlot].lastVoltage;
              if (fabs(lastFakeGpioVoltage[i] - currentVoltage) > 0.02) {
                changed = 1;
                lastFakeGpioVoltage[i] = currentVoltage;
              }
            }
          }
          if (millis() - startTime > 100) {
            // Use state-based check in loop (doesn't consume event)
            if (probing.checkProbeButtonState() != 0) {
              blockProbeButton = 500;
              blockProbeButtonTimer = millis();
              liveUpdate = 0;
              break;
              }
            if (digitalRead(BUTTON_ENC) == 0) {
              liveUpdate = 0;
              break;
              }
            startTime = millis();
            }

          if (stream->available() > 0) {
            liveUpdate = 0;
            break;
            }


          // if (digitalRead(BUTTON_ENC) == 0) {
          //   liveUpdate = 0;
          //   break;
          //   }

          int newBoldNode = encoderNetHighlight(0,0);
          if (newBoldNode != boldNode) {
            boldNode = newBoldNode;
            changed = 1;
            }


          }


        if (stream->available() > 0 || liveUpdate == 0) {
          liveUpdate = 0;
          stream->println();
          stream->flush();
          return;
          }





        // stream->flush();
        //delay(10);
        // for (int i = 0; i < lineCount; i++) {
        if (liveUpdate == 1) {
          // The host must still be DRAINING before another full reprint -
          // a wedged terminal leaves the FIFO full and the next write
          // blocks core 0 indefinitely. Stalled for a second: abandon
          // live mode with no goodbye bytes (even 2 would block).
          if (!hostDraining(stream, 1000)) return;
          stream->printf("\033[%dA", lineCount - 1);
          //stream->print("   ffdflkj;ldfkj ");
          stream->printf("\033[J");
          stream->flush();
          lineCount = 0;
          lastReprintMs = millis();
          }
        } else {
        break;
        }


      //stream->println("done");



      } while (liveUpdate == 1);

    // while (stream->available() == 0) {

    stream->print("\n\r");
    stream->flush();
    // while (stream->available() > 0) {
    //   stream->read();
    //   }
    //  

  }

void listSpecialNets() {
  Serial.print(
      "\n\rIndex\tName\t\tVoltage\t    Nodes\t"); //\t\t\t\tColor\t\tDo
  //Not Intersects");
  int tabs = 0;

  for (int i = 1; i < 6; i++) {
    int spaces = 0;
    if (globalState.connections.nets[i].number == 0) // stops searching if it gets to an unallocated net
      {
      // Serial.print("Done listing nets");
      break;
      }

    Serial.print("\n\r ");
    Serial.print(globalState.connections.nets[i].number);
    Serial.print("\t ");

    int netNameLength = Serial.print(globalState.connections.nets[i].name);
    // if (netNameLength < 8)
    // {
    //     Serial.print("\t");
    // }
    for (int i = 0; i < 8 - netNameLength; i++) {
      Serial.print(" ");
      }

    Serial.print("\t ");

    switch (i) {
      case 1:
        spaces += Serial.print("0V");
        break;
      case 2:
#if defined(OG_JUMPERLESS)
        spaces += Serial.print("5.00V");
#else
        spaces += Serial.print(globalState.power.topRail);
        spaces += Serial.print("V");
#endif
        break;
      case 3:
#if defined(OG_JUMPERLESS)
        spaces += Serial.print("3.30V");
#else
        spaces += Serial.print(globalState.power.bottomRail);
        spaces += Serial.print("V");
#endif
        break;
      case 4:
        spaces += Serial.print(globalState.power.dac0);
        spaces += Serial.print("V");
        break;
      case 5:
        spaces += Serial.print(globalState.power.dac1);
        // for (int i = 0; i < 32; i++)
        // {
        //     uint32_t dacMask = globalState.power.dac1;
        //     Serial.println(dacMask, BIN);
        // }
        spaces += Serial.print("V");
        break;
      default:
        spaces += Serial.print("N/A");
        // Serial.print("V");
        break;
      }
    // for (int i = 0; i < 8 - spaces; i++) {
    //   Serial.print(" ");
    // }
    // Serial.print("   ");

    // Serial.print("r");
    // if (globalState.connections.nets[i].color.r < 16) {
    //   Serial.print("0");
    // }
    // netNameLength = Serial.print(globalState.connections.nets[i].color.r, HEX);

    // Serial.print(" g");
    // if (globalState.connections.nets[i].color.g < 16) {
    //   Serial.print("0");
    // }
    // netNameLength = Serial.print(globalState.connections.nets[i].color.g, HEX);

    // Serial.print(" b");
    // if (globalState.connections.nets[i].color.b < 16) {
    //   Serial.print("0");
    // }
    // netNameLength = Serial.print(globalState.connections.nets[i].color.b, HEX);

    // if (netNameLength < 6)
    // {
    //     Serial.print("\t");
    // }
    Serial.print("\t     ");

    tabs = 0;
    for (int j = 0; j < MAX_NODES; j++) {
      tabs += printNodeOrName(globalState.connections.nets[i].nodes[j], 0, i);
      // tabs += Serial.print(definesToChar(globalState.connections.nets[i].nodes[j]));

      if (globalState.connections.nets[i].nodes[j + 1] == 0) {
        break;
        } else {

        tabs += Serial.print(",");
        }
      }

    for (int i = 0; i < 3 - (tabs / 8); i++) {
      Serial.print("\t");
      }



    for (int i = 0; i < 3 - (tabs / 8); i++) {
      Serial.print("\t");
      }

    }
  Serial.print("\n\r");
  }

void printBridgeArray(Stream *stream) {

  stream->print("\n\r");
  int tabs = 0;
  int lineCount = 0;
  // Print from the actual bridge array (not paths) so virtual nodes show correctly
  for (int i = 0; i < globalState.connections.numBridges; i++) {
    tabs += stream->print(i);
    if (i < 10) {
      tabs += stream->print(" ");
      }
    if (i < 100) {
      tabs += stream->print(" ");
      }
    tabs += stream->print("[");
    tabs += printNodeOrName(globalState.connections.bridges[i][0], 0, -1, stream);
    tabs += stream->print(",");
    tabs += printNodeOrName(globalState.connections.bridges[i][1], 0, -1, stream);
    // Find the net for this bridge from paths
    int bridgeNet = -1;
    for (int p = 0; p < numberOfPaths; p++) {
      int pn1 = globalState.connections.paths[p].node1;
      int pn2 = globalState.connections.paths[p].node2;
      int bn1 = globalState.connections.bridges[i][0];
      int bn2 = globalState.connections.bridges[i][1];
      // Match bridge nodes to path nodes (path nodes may be expanded from virtual nodes)
      if ((pn1 == bn1 && pn2 == bn2) || (pn1 == bn2 && pn2 == bn1)) {
        bridgeNet = globalState.connections.paths[p].net;
        break;
      }
      // Also check if either bridge node is a virtual node that got expanded in the path
      if (IS_FAKE_GP_OUT(bn2) || IS_FAKE_GP_IN(bn2)) {
        if (pn1 == bn1 || pn2 == bn1) {
          bridgeNet = globalState.connections.paths[p].net;
          break;
        }
      }
      if (IS_FAKE_GP_OUT(bn1) || IS_FAKE_GP_IN(bn1)) {
        if (pn1 == bn2 || pn2 == bn2) {
          bridgeNet = globalState.connections.paths[p].net;
          break;
        }
      }
    }
    tabs += stream->print(",Net ");
    if (bridgeNet >= 0) {
      tabs += stream->print(bridgeNet);
    } else {
      tabs += stream->print("?");
    }
    tabs += stream->print("],");
    lineCount++;
    // stream->print(tabs);
    for (int j = 0; j < 24 - (tabs); j++) {
      stream->print(" ");
      }
    tabs = 0;

    if (lineCount == 4) {
      stream->print("\n\r");
      lineCount = 0;
      }
    }
  if (debugNMtime)
    Serial.println("\n\r");
  if (debugNMtime)
    timeToNM = millis() - timeToNM;
  if (debugNMtime)
    Serial.print("\n\rtook ");
  if (debugNMtime)
    Serial.print(timeToNM);
  if (debugNMtime)
    Serial.print("ms to run net manager\n\r");
  }


//returns the number of characters printed (for tabs)
int printNodeOrName(
    int node,
    int longOrShort,
    int netIndex,
    Stream *stream) // returns number of characters printed (for tabs)
                  // netIndex: when >= 0, used to disambiguate shared ADC/voltage nodes
  {
  // --- FakeGPIO Output: voltage source node → FGPOx ---
  // When router expands FAKE_GP_OUT_x, path nodes become the voltage source
  // (TOP_RAIL, BOTTOM_RAIL, etc.). Match by netIndex to avoid false positives
  // on rail nets that legitimately contain those nodes.
  if (node == TOP_RAIL || node == BOTTOM_RAIL || node == DAC0 ||
      node == DAC1 || node == GND) {
    for (int slot = 0; slot < MAX_FAKE_GP_OUT; slot++) {
      if (!fakeGpioOutputs[slot].active) continue;
      int currentVoltage = (fakeGpioOutputs[slot].currentState == 1)
          ? fakeGpioOutputs[slot].highVoltageNode
          : fakeGpioOutputs[slot].lowVoltageNode;
      if (node != currentVoltage) continue;
      // If we have a net index, require it to match the output's net
      if (netIndex >= 0 && fakeGpioOutputs[slot].netIndex != netIndex) continue;
      char name[8];
      snprintf(name, sizeof(name), "FGPO%d", slot);
      return stream->print(name);
    }
  }

  // --- FakeGPIO Input: shared ADC node → FGPIx ---
  // All inputs share one ADC (TDM). When router expands FAKE_GP_IN_x, path
  // nodes become ADCn. Use netIndex to find the correct input slot.
  // Also handle raw FAKE_GP_IN_x nodes directly.
  if (node >= FAKE_GP_IN_0 && node <= FAKE_GP_IN_31) {
    // Direct FAKE_GP_IN_x node - extract slot number
    int slot = node - FAKE_GP_IN_0;
    if (slot >= 0 && slot < MAX_FAKE_GP_IN && fakeGpioInputs[slot].active) {
      char name[8];
      snprintf(name, sizeof(name), "FGPI%d", slot);
      return stream->print(name);
    }
    // Fallback if slot not active
    return stream->print("FGPI?");
  }
  
  if (node >= ADC0 && node <= ADC3) {
    extern int fakeGpioInputAdcChannel;
    int expectedAdcNode = (fakeGpioInputAdcChannel >= 0) ? (ADC0 + fakeGpioInputAdcChannel) : -1;
    if (node == expectedAdcNode) {
      // If we have a net index, find the exact FGPI slot for this net
      if (netIndex >= 0) {
        for (int slot = 0; slot < MAX_FAKE_GP_IN; slot++) {
          if (fakeGpioInputs[slot].active && fakeGpioInputs[slot].netIndex == netIndex) {
            char name[8];
            snprintf(name, sizeof(name), "FGPI%d", slot);
            return stream->print(name);
          }
        }
      }
      // Fallback: no netIndex - check if only one slot is active for this ADC
      int activeCount = 0;
      int lastActiveSlot = -1;
      for (int slot = 0; slot < MAX_FAKE_GP_IN; slot++) {
        if (fakeGpioInputs[slot].active) {
          activeCount++;
          lastActiveSlot = slot;
        }
      }
      if (activeCount == 1 && lastActiveSlot >= 0) {
        char name[8];
        snprintf(name, sizeof(name), "FGPI%d", lastActiveSlot);
        return stream->print(name);
      }
      // Multiple active - show generic label indicating TDM
      return stream->print("FGPI*");
    }
  }

  if (node >= 100) {
    return stream->print(definesToChar(node, longOrShort));
    } else if (node >= NANO_D0) {
      return stream->print(definesToChar(node, longOrShort));
      } else {
      return stream->print(node);
      }
  }

const char* const defNanoToCharShort[35] = {
    "VIN",  "D0",   "D1",   "D2",     "D3",     "D4",       "D5",     "D6",
    "D7",   "D8",   "D9",   "D10",    "D11",    "D12",      "D13",    "RST", // 84 = NANO_RESET (was "3V3": the OG routes it, and a connected RESET read as a supply)
    "AREF", "A0",   "A1",   "A2",     "A3",     "A4",       "A5",     "A6",
    "A7",   "RST0", "RST1", "N_GND1", "N_GND0", "NANO_3V3", "NANO_5V" };

const char* const defSpecialToCharShort[49] = {
    "GND",      "TOP_R",   "BOT_R",   "3V3",       "TOP_GND",  "5V",
    "DAC_0",    "DAC_1",   "I_POS",   "I_NEG",     "ADC_0",    "ADC_1",
    "ADC_2",    "ADC_3",   "ADC_4",   "ADC_7",     "UART_Tx",  "UART_Rx",
    "GP_18",    "GP_19",   "8V_P",    "8V_N",      "NONE",     "NONE",
    "NONE",     "NONE",    "BOT_GND", "EMPTY",     "LOGO_T",   "LOGO_B",
    "GP_1",     "GP_2",    "GP_3",    "GP_4",      "GP_5",     "GP_6",
    "GP_7",     "GP_8",    "GPIO_PAD","DAC_PAD",   "ADC_PAD",  "BLDG_TOP",
    "BLDG_BOT", "BUF_IN",  "BUF_OUT"
  };

const char* const defNanoToCharLong[35] = {
    "NANO_VIN",   "NANO_D0",   "NANO_D1",     "NANO_D2",     "NANO_D3",
    "NANO_D4",    "NANO_D5",   "NANO_D6",     "NANO_D7",     "NANO_D8",
    "NANO_D9",    "NANO_D10",  "NANO_D11",    "NANO_D12",    "NANO_D13",
    "NANO_RESET", "NANO_AREF", "NANO_A0",     "NANO_A1",     "NANO_A2",
    "NANO_A3",    "NANO_A4",   "NANO_A5",     "NANO_A6",     "NANO_A7",
    "NANO_RST0",  "NANO_RST1", "NANO_N_GND1", "NANO_N_GND0", "NANO_3V3",
    "NANO_5V" };

const char* const defSpecialToCharLong[49] = {
    "GND",         "TOP_RAIL",     "BOTTOM_RAIL",  "SUPPLY_3V3",
    "TOP_GND",     "SUPPLY_5V",    "DAC0",         "DAC1",
    "ISENSE_PLUS", "ISENSE_MINUS", "ADC0",         "ADC1",
    "ADC2",        "ADC3",         "ADC4",         "ADC7",
    "RP_UART_Tx",  "RP_UART_Rx",   "RP_GPIO_18",   "RP_GPIO_19",
    "8V_POS",      "8V_NEG",       "NONE",         "NONE",
    "NONE",        "NONE",         "BOTTOM_GND",   "EMPTY_NET",
    "LOGO_TOP",    "LOGO_BOTTOM",  "RP_GPIO_1",    "RP_GPIO_2",
    "RP_GPIO_3",   "RP_GPIO_4",    "RP_GPIO_5",    "RP_GPIO_6",
    "RP_GPIO_7",   "RP_GPIO_8",    "GPIO_PAD",     "DAC_PAD",
    "ADC_PAD",     "BUILDING_TOP", "BUILDING_BOT", "BUFFER_IN",
    "BUFFER_OUT"
  };

const char* emptyNet[3] = { "EMPTY_NET", "?" };

char same[12] = "           ";
const char* definesToChar(int defined,
              int longOrShort) // converts the internally used #defined numbers
  // into human readable strings
  {
  // Node 114 is ADC4 on a V5 and RP_GPIO_0 on the OG (same id, different
  // hardware). The tables are the V5's; on a board whose GPIO table has
  // RP_GPIO_0, name it as what it is.
  if (defined == RP_GPIO_0 && board::boardFindGpio(board::currentBoard(), RP_GPIO_0) != nullptr) {
    return (longOrShort == 1) ? "RP_GPIO_0" : "GPIO_0";
  }
  // Try finding the define using our lookup function
  const DefineInfo* info = findDefineInfoByValue(defined);
  if (info) {
    return (longOrShort == 1) ? info->longName : info->shortName;
    }

  // If not found, fall back to the old approach
  if (defined >= 70 && defined <= 99) {
    // Fallback to index-based lookup if define not found in array
    int index = defined - 69;
    if (index >= 0 && index < 31) {
      return (longOrShort == 1) ? defNanoToCharLong[index] : defNanoToCharShort[index];
      }
    } else if (defined >= 100 && defined <= 148) {
      // Fallback to index-based lookup if define not found in array
      int index = defined - 100;
      if (index >= 0 && index < 49) {
        return (longOrShort == 1) ? defSpecialToCharLong[index] : defSpecialToCharShort[index];
        }
      } else if (defined == EMPTY_NET) {
        return emptyNet[0];
        } else {
        // Serial.println("!!!!!!!!!!!!!!!!!!!!");
        itoa(defined, same, 10);
        return same;
        }

      // If nothing matched, return empty string
      return "";
  }

void clearAllPaths(void) {
  digitalWrite(RESETPIN, HIGH);
  delayMicroseconds(600);
  digitalWrite(RESETPIN, LOW);

  for (int i = 0; i < MAX_BRIDGES; i++) {
    globalState.connections.paths[i].node1 = 0;
    globalState.connections.paths[i].node2 = 0;
    globalState.connections.paths[i].net = 0;
    }
  }

// Helper function to find a DefineInfo by its define value
const DefineInfo* findDefineInfoByValue(int defineValue) {
  // Check special defines first
  for (size_t i = 0; i < sizeof(specialDefines) / sizeof(specialDefines[0]); i++) {
    if (specialDefines[i].defineValue == defineValue) {
      return &specialDefines[i];
      }
    }

  // Check nano defines if not found in special defines
  for (size_t i = 0; i < sizeof(nanoDefines) / sizeof(nanoDefines[0]); i++) {
    if (nanoDefines[i].defineValue == defineValue) {
      return &nanoDefines[i];
      }
    }

  // Return null if not found
  return nullptr;
  }

// Test function for verifying the struct-based define lookup
void testDefineInfoStructs() {
  Serial.println("\n\r--- Testing DefineInfo structs ---");

  // Test a few examples from specialDefines
  Serial.print("GND(100) Short: ");
  Serial.println(specialDefines[0].shortName);
  Serial.print("GND(100) Long: ");
  Serial.println(specialDefines[0].longName);
  Serial.print("GND(100) Value: ");
  Serial.println(specialDefines[0].defineValue);

  // Test lookup by define value
  const DefineInfo* info = findDefineInfoByValue(ADC7);
  if (info) {
    Serial.print("Found by value ADC7(115): ");
    Serial.print(info->shortName);
    Serial.print(" / ");
    Serial.println(info->longName);
    }

  // Test ADC7
  Serial.print("ADC7(115) Short: ");
  Serial.println(definesToChar(ADC7, 0));
  Serial.print("ADC7(115) Long: ");
  Serial.println(definesToChar(ADC7, 1));

  // Test a few examples from nanoDefines
  Serial.print("NANO_D5(75) Short: ");
  Serial.println(definesToChar(NANO_D5, 0));
  Serial.print("NANO_D5(75) Long: ");
  Serial.println(definesToChar(NANO_D5, 1));

  // Test finding a nonexistent value
  if (!findDefineInfoByValue(999)) {
    Serial.println("Successfully returned null for nonexistent value 999");
    }

  Serial.println("--- End of test ---\n\r");
  }

/*


void checkDoNotIntersects(); //make sure none of the nodes on the net violate
doNotIntersect rules, exit and warn

void combineNets(); //combine those 2 nets into a single net, probably call
addNodesToNet and deleteNet and just expand the lower numbered one. Should we
shift nets down? or just reuse the newly emply space for the next net

void deleteNet(); //make sure to check special function nets and clear
connections to it

void deleteBridge();

void deleteNode(); //disconnects everything connected to that one node

void checkIfNodesAreABridge(); //if both of those nodes make up a
memberBridge[][] pair. if not, warn and exit

void deleteBridgeAndShift(); //shift the remaining bridges over so they're left
justified and we don't need to search the entire memberBridges[] every time

void deleteNodesAndShift(); //shift the remaining nodes over so they're left
justified and we don't need to search the entire memberNodes[MAX_NODES] every
time

void deleteAllBridgesConnectedToNode(); //search bridges for node and delete any
that contain it

void deleteNodesAndShift(); //shift the remaining nodes over so they're left
justified and we don't need to search the entire memberNodes[MAX_NODES] every
time

void checkForSplitNets(); //if the newly deleted nodes wold split a net into 2
or more non-intersecting nets, we'll need to split them up. return
numberOfNewNets check memberBridges[][]
https://www.geeksforgeeks.org/check-removing-given-edge-disconnects-given-graph/#

void copySplitNetIntoNewNet(); //find which nodes and bridges belong in a new
net

void deleteNodesAndShift(); //delete the nodes and bridges that were copied from
the original net

void leftShiftNodesBridgesNets();*/

// Exported table sizes (States.cpp parseNodeName): the arrays above are
// incomplete types where they are extern-declared, so sizeof must live here.
extern const int numNanoDefines = (int)(sizeof(nanoDefines) / sizeof(nanoDefines[0]));
extern const int numSpecialDefines = (int)(sizeof(specialDefines) / sizeof(specialDefines[0]));
