// SPDX-License-Identifier: MIT
// Parts database lookups. The ONLY translation unit that may include the
// generated PartDbData.h (definitions, not declarations - projectFiles.h
// rule). No allocation anywhere: every result is a const pointer into the
// rodata tables.

#include "PartDb.h"

#include <stdarg.h>  // partTextAppendf
#include <stdio.h>   // vsnprintf
#include <string.h>  // memset/strncpy (partdbInstantiate)

#include "States.h"  // MAX_PART_PINS (24 V5 / 16 OG), PartDefinition

#include "PartDbData.h"

// Case fold for name compare - MUST stay in lockstep with fold() in
// scripts/generate_partdb.py: ASCII a-z -> A-Z, every other byte
// unchanged. partdb_names[] is sorted by exactly this fold.
static inline unsigned char pdbFold(char c) {
  return (c >= 'a' && c <= 'z') ? (unsigned char)(c - 32) : (unsigned char)c;
}

static int pdbFoldCmp(const char* a, const char* b) {
  while (*a && *b) {
    unsigned char fa = pdbFold(*a);
    unsigned char fb = pdbFold(*b);
    if (fa != fb) {
      return (int)fa - (int)fb;
    }
    a++;
    b++;
  }
  return (int)pdbFold(*a) - (int)pdbFold(*b);
}

void partdbInit(void) {
  // Tables are rodata in flash (XIP) - nothing to build, nothing to load.
}

const PartDbRecord* partdbFindByName(const char* name) {
  if (name == 0 || name[0] == '\0') {
    return 0;
  }
  int lo = 0;
  int hi = (int)partdb_numNames - 1;
  while (lo <= hi) {
    int mid = lo + (hi - lo) / 2;
    int cmp = pdbFoldCmp(name, partdb_names[mid].name);
    if (cmp == 0) {
      return &partdb_records[partdb_names[mid].recIdx];
    }
    if (cmp < 0) {
      hi = mid - 1;
    } else {
      lo = mid + 1;
    }
  }
  return 0;
}

const PartDbRecord* partdbRecordAt(uint16_t idx) {
  return (idx < partdb_numRecords) ? &partdb_records[idx] : 0;
}

uint16_t partdbNumRecords(void) {
  return partdb_numRecords;
}

const PartDbPinout* partdbPinoutOf(const PartDbRecord& r) {
  return &partdb_pinouts[r.pinoutIdx];
}

int partdbCandidatesForI2cAddr(uint8_t addr, const PartDbRecord** out,
                               int maxOut) {
  int n = 0;
  for (uint16_t i = 0; i < partdb_numRecords && n < maxOut; i++) {
    const PartDbRecord& r = partdb_records[i];
    if (r.i2cIdentIdx == 0xFF) {
      continue;
    }
    const PartDbI2cIdent& ident = partdb_i2cIdents[r.i2cIdentIdx];
    bool hit = false;
    if (ident.flags & PARTDB_I2C_FLAG_RANGE) {
      hit = (addr >= ident.addrs[0]) &&
            (addr < (uint8_t)(ident.addrs[0] + ident.numAddrs));
    } else {
      for (uint8_t a = 0; a < ident.numAddrs && a < 4; a++) {
        if (ident.addrs[a] == addr) {
          hit = true;
          break;
        }
      }
    }
    if (!hit) {
      continue;
    }
    // Insertion-sorted by probeOrder (REF 6.3: at 0x68 the WHO_AM_I-bearing
    // MPU must be asked before the registerless RTC heuristic; the caller
    // taking out[0] gets the most-confident candidate).
    int at = n;
    while (at > 0 &&
           partdb_i2cIdents[out[at - 1]->i2cIdentIdx].probeOrder >
               ident.probeOrder) {
      out[at] = out[at - 1];
      at--;
    }
    out[at] = &r;
    n++;
  }
  return n;
}

const char* partdbFingerprintOf(const PartDbRecord& r) {
  return (r.fingerprintIdx == 0xFF) ? 0
                                    : partdb_fingerprints[r.fingerprintIdx];
}

const PartDbVectorSet* partdbVectorSetOf(const PartDbRecord& r) {
  return (r.vectorSetIdx == 0xFFFF) ? 0 : &partdb_vectorSets[r.vectorSetIdx];
}

int partdbFingerprintMismatch(const PartDbRecord& r, const char* measured) {
  const char* want = partdbFingerprintOf(r);
  if (want == 0 || measured == 0) {
    return -1;
  }
  int misses = 0;
  int i = 0;
  for (; want[i] != '\0' && measured[i] != '\0'; i++) {
    char w = want[i];
    char m = measured[i];
    if (w == '?' || m == 'x') {
      continue;   // authored don't-care / pin the session couldn't probe
    }
    if (w == 'C') {
      // "conducts somehow" - TTL reads G where CMOS reads B; the alias
      // families share one record, so the record can only promise
      // conduction. Open or a rail position is the conflict.
      if (m == 'N' || m == '-') {
        misses++;
      }
      continue;
    }
    if (w != m) {
      misses++;
    }
  }
  if (want[i] != '\0' || measured[i] != '\0') {
    return -1;   // different pin counts - not the same package, not comparable
  }
  return misses;
}

int partdbFingerprintMismatchOriented(const PartDbRecord& r,
                                      const char* measured, int* rotatedOut) {
  if (rotatedOut) {
    *rotatedOut = 0;
  }
  int direct = partdbFingerprintMismatch(r, measured);
  const PartDbPinout& po = partdb_pinouts[r.pinoutIdx];
  if (po.footprint != PARTDB_FOOT_DIP || measured == 0) {
    return direct;   // only a DIP has a second way to sit in its rows
  }
  int n = 0;
  while (measured[n] != '\0') {
    n++;
  }
  if (n != (int)po.pinCount || n > 60 || (n % 2) != 0) {
    return direct;
  }
  // 180 degrees = physical pin k lands where the U-ordering puts pin
  // k + n/2 (mod n) - a cyclic half-shift, NOT a reversal (verified on the
  // bench: pin 1 at position 9 of the dip16's bottom-anchored order).
  char rot[61];
  int half = n / 2;
  for (int i = 0; i < n; i++) {
    rot[i] = measured[(i + half) % n];
  }
  rot[n] = '\0';
  int rotated = partdbFingerprintMismatch(r, rot);
  if (rotated >= 0 && (direct < 0 || rotated < direct)) {
    if (rotatedOut) {
      *rotatedOut = 1;
    }
    return rotated;
  }
  return direct;
}

bool partdbPlaceableHere(const PartDbRecord& r) {
  const PartDbPinout& po = partdb_pinouts[r.pinoutIdx];
  if (po.numPins > MAX_PART_PINS) {
    return false;
  }
  // Footprint fit mirrors PartDefinition::nodeForPin's geometry (States.h):
  // SIP runs down one 30-row half, DIP straddles both, axial2 is one column.
  switch (po.footprint) {
  case PARTDB_FOOT_SIP:
    return po.pinCount <= 30;
  case PARTDB_FOOT_DIP:
    return po.pinCount <= 60;
  case PARTDB_FOOT_AXIAL2:
    return po.pinCount == 2;
  }
  return false;
}

const uint16_t* partdbClassSlice(uint8_t partClass, uint16_t* countOut) {
  if (partClass >= PARTDB_NUM_CLASSES) {
    if (countOut) {
      *countOut = 0;
    }
    return 0;
  }
  const PartDbRange& rg = partdb_classRanges[partClass];
  if (countOut) {
    *countOut = rg.count;
  }
  return (rg.count > 0) ? &partdb_byClass[rg.start] : 0;
}

const uint16_t* partdbSubclassSlice(uint8_t partClass, uint8_t subClass,
                                    uint16_t* countOut) {
  if (partClass >= PARTDB_NUM_CLASSES || subClass >= PARTDB_MAX_SUBCLASSES) {
    if (countOut) {
      *countOut = 0;
    }
    return 0;
  }
  const PartDbRange& rg =
      partdb_subclassRanges[partClass * PARTDB_MAX_SUBCLASSES + subClass];
  if (countOut) {
    *countOut = rg.count;
  }
  return (rg.count > 0) ? &partdb_byClass[rg.start] : 0;
}

const char* partdbResolveDriver(const PartDefinition& p) {
  if (p.driverKey[0] != '\0') {
    return p.driverKey;
  }
  if (p.partId[0] == '\0') {
    return 0;
  }
  const PartDbRecord* r = partdbFindByName(p.partId);
  if (r == 0 || r->driverKey == 0 || r->driverKey[0] == '\0') {
    return 0;
  }
  return r->driverKey;
}

void partdbInstantiate(const PartDbRecord& r, PartDefinition& out) {
  memset(&out, 0, sizeof(out));

  // Name = the record id uppercased with '-' -> '_' (net names are
  // {NAME}_{PIN}, alphabet [A-Z0-9_] - makePinNetName's contract). The
  // caller dedupes against the live parts table (this function cannot see
  // it and must stay state-free).
  int i = 0;
  for (; r.id[i] != '\0' && i < (int)sizeof(out.name) - 1; i++) {
    char c = r.id[i];
    if (c >= 'a' && c <= 'z') {
      c = (char)(c - 'a' + 'A');
    }
    if (c == '-') {
      c = '_';
    }
    out.name[i] = c;
  }
  out.name[i] = '\0';

  strncpy(out.partId, r.id, sizeof(out.partId) - 1);
  strncpy(out.typeStr, partdb_typeStrs[r.typeStrIdx], sizeof(out.typeStr) - 1);
  if (r.defaultValue != 0) {
    strncpy(out.value, r.defaultValue, sizeof(out.value) - 1);
  }

  const PartDbPinout& po = partdb_pinouts[r.pinoutIdx];
  out.footprint = po.footprint;
  out.pinCount = po.pinCount;
  out.baseRow = -1;   // geometry is the caller's job (tap-to-place)
  out.placed = false;

  int n = po.numPins;
  if (n > MAX_PART_PINS) {
    n = MAX_PART_PINS;   // partdbPlaceableHere gates this before any placement
  }
  out.numPins = (uint8_t)n;
  for (int j = 0; j < n; j++) {
    const PartDbPin& sp = po.pins[j];
    strncpy(out.pins[j].name, sp.name, sizeof(out.pins[j].name) - 1);
    out.pins[j].pinNumber = sp.pinNumber;
    out.pins[j].offset = sp.offset;
    out.pins[j].connect = -1;   // NEVER wired, NEVER powered - the user does that
    out.pins[j].pinClass = sp.pinClass;
  }
}

//==============================================================================
// Text form (contract: PartDb.h). The name tables below MUST match CLASSES
// and ROLES in scripts/generate_partdb.py - they are the same vocabulary a
// source file is written in.
//==============================================================================

static const char* const kPdbClassNames[PARTDB_NUM_CLASSES] = {
    "LOGIC", "ANALOG", "DISCRETE", "TRANSISTOR", "DISPLAY", "MODULE",
};
static const char* const kPdbSubNames[PARTDB_NUM_CLASSES][PARTDB_MAX_SUBCLASSES] = {
    {"s7400", "s4000", "other", 0, 0, 0},
    {"opamp", "clock", "audio", "power", "other", 0},
    {"resistor", "capacitor", "led", "inductor", "diode", "pot"},
    {"bjt", "mosfet", "other", 0, 0, 0},
    {"oled", "lcd", "mip", "led_direct", "led_driver", "led_addr"},
    {"sensor", "io", "memory", "other", 0, 0},
};
static const char* const kPdbRoleNames[] = {
    "NONE", "VCC", "GND", "SDA", "SCL", "MOSI", "MISO", "SCK", "CS",
    "DC", "RST", "BL", "DIN", "DOUT", "CLK", "EN", "INT", "ADDR",
};

bool partTextAppendf(char* out, size_t cap, size_t* len, const char* fmt, ...) {
  if (out == 0 || len == 0 || *len >= cap) {
    return false;
  }
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(out + *len, cap - *len, fmt, ap);
  va_end(ap);
  if (n < 0 || (size_t)n >= cap - *len) {
    out[*len] = '\0';  // drop the partial write
    return false;
  }
  *len += (size_t)n;
  return true;
}

const char* partdbClassName(uint8_t partClass) {
  return (partClass < PARTDB_NUM_CLASSES) ? kPdbClassNames[partClass] : 0;
}

int partdbClassByName(const char* name) {
  if (name == 0) {
    return -1;
  }
  for (int i = 0; i < PARTDB_NUM_CLASSES; i++) {
    if (pdbFoldCmp(name, kPdbClassNames[i]) == 0) {
      return i;
    }
  }
  return -1;
}

bool partdbFormatRecord(const PartDbRecord& r, char* out, size_t cap,
                        size_t* len, bool withVectors) {
  bool ok = true;
#define PDB_F(...) ok = partTextAppendf(out, cap, len, __VA_ARGS__) && ok
  const PartDbPinout& po = partdb_pinouts[r.pinoutIdx];
  uint16_t recIdx = (uint16_t)(&r - partdb_records);

  PDB_F("id=%s\nname=%s\ndesc=%s\n", r.id, r.displayName, r.desc ? r.desc : "");
  PDB_F("class=%s\n", partdbClassName(r.partClass) ? partdbClassName(r.partClass) : "");
  if (r.partClass < PARTDB_NUM_CLASSES && r.subClass < PARTDB_MAX_SUBCLASSES &&
      kPdbSubNames[r.partClass][r.subClass] != 0) {
    PDB_F("subclass=%s\n", kPdbSubNames[r.partClass][r.subClass]);
  }
  if (po.footprint == PARTDB_FOOT_AXIAL2) {
    PDB_F("package=axial2\n");
  } else {
    PDB_F("package=%s%u\n", po.footprint == PARTDB_FOOT_DIP ? "dip" : "sip",
          (unsigned)po.pinCount);
  }
  PDB_F("placeable#=%d\n", partdbPlaceableHere(r) ? 1 : 0);

  // aliases: every other name that resolves to this record
  bool any = false;
  for (uint16_t i = 0; i < partdb_numNames; i++) {
    if (partdb_names[i].recIdx != recIdx) continue;
    if (pdbFoldCmp(partdb_names[i].name, r.id) == 0) continue;
    PDB_F("%s%s", any ? "," : "aliases[]=", partdb_names[i].name);
    any = true;
  }
  if (any) PDB_F("\n");

  // pins, in listed (physical) order; roles ride a parallel list
  PDB_F("pins[]=");
  for (int j = 0; j < po.numPins; j++) {
    PDB_F("%s%s", j ? "," : "", po.pins[j].name);
  }
  PDB_F("\nroles[]=");
  for (int j = 0; j < po.numPins; j++) {
    uint8_t role = po.pins[j].role;
    PDB_F("%s%s", j ? "," : "",
          role < sizeof(kPdbRoleNames) / sizeof(kPdbRoleNames[0])
              ? kPdbRoleNames[role] : "NONE");
  }
  PDB_F("\n");

  if (r.defaultValue != 0) PDB_F("value=%s\n", r.defaultValue);
  if (r.driverKey != 0) PDB_F("driver=%s\n", r.driverKey);

  if (r.i2cIdentIdx != 0xFF && r.i2cIdentIdx < partdb_numI2cIdents) {
    const PartDbI2cIdent& id = partdb_i2cIdents[r.i2cIdentIdx];
    PDB_F("i2c#[]=");
    for (int a = 0; a < id.numAddrs; a++) {
      int addr = (id.flags & PARTDB_I2C_FLAG_RANGE) ? id.addrs[0] + a
                                                    : (a < 4 ? id.addrs[a] : -1);
      if (addr < 0) break;
      PDB_F("%s%d", a ? "," : "", addr);
    }
    PDB_F("\n");
    if (id.flags & PARTDB_I2C_FLAG_WHOAMI) {
      PDB_F("whoami=0x%02X=0x%02X&0x%02X\n", id.whoAmIReg, id.whoAmIValue,
            id.whoAmIMask);
    }
    if (id.flags & PARTDB_I2C_FLAG_WHOAMI2) {
      PDB_F("whoami2=0x%02X=0x%02X&0x%02X\n", id.whoAmIReg2, id.whoAmIValue2,
            id.whoAmIMask2);
    }
    if (id.probeOrder != 100) PDB_F("probe_order#=%d\n", (int)id.probeOrder);
  }

  const char* fp = partdbFingerprintOf(r);
  if (fp != 0) PDB_F("fingerprint=%s\n", fp);

  const PartDbVectorSet* vs = partdbVectorSetOf(r);
  if (vs != 0) {
    PDB_F("vectors#=%d\n", (int)vs->numSteps);
  }
  if (vs != 0 && withVectors) {
    PDB_F("vec_supply=%s\n", vs->supply == PARTDB_VEC_SUPPLY_5V ? "5v"
                             : vs->supply == PARTDB_VEC_SUPPLY_3V3 ? "3v3"
                                                                   : "either");
    if (vs->iccMin10 != 0 || vs->iccMax10 != 0) {
      PDB_F("icc=%d.%d-%d.%d\n", vs->iccMin10 / 10, vs->iccMin10 % 10,
            vs->iccMax10 / 10, vs->iccMax10 % 10);
    }
    // One line per step in the source grammar: an input is written when it
    // changes (every input on the first line), an output when it is checked.
    for (int s = 0; s < vs->numSteps; s++) {
      PDB_F("vec+=");
      bool first = true;
      for (int i = 0; i < vs->numIn; i++) {
        int lvl = (vs->inBits[s] >> i) & 1;
        if (s > 0 && lvl == ((vs->inBits[s - 1] >> i) & 1)) continue;
        PDB_F("%s%d=%d", first ? "" : " ", (int)vs->inPins[i], lvl);
        first = false;
      }
      PDB_F("%s->", first ? "" : " ");
      for (int o = 0; o < vs->numOut; o++) {
        if (!((vs->outCare[s] >> o) & 1)) continue;
        PDB_F(" %d=%d", (int)vs->outPins[o], (int)((vs->outBits[s] >> o) & 1));
      }
      PDB_F("\n");
    }
  }
#undef PDB_F
  return ok;
}
