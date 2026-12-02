// Host stand-in for src/routing/States.h - just what src/partdb/PartDb.cpp
// reads. parts_text_check.py puts this directory first on the include path.
#ifndef STATES_H
#define STATES_H
#include <stdint.h>
#define MAX_PART_PINS 24
struct PartPin {
    char name[12];
    int8_t pinNumber;
    int8_t offset;
    int16_t connect;
    uint8_t pinClass;
};
struct PartDefinition {
    char name[16];
    char partId[16];
    char typeStr[12];
    char value[16];
    char driverKey[16];
    uint8_t footprint;
    uint8_t pinCount;
    int16_t baseRow;
    uint8_t numPins;
    bool placed;
    PartPin pins[MAX_PART_PINS];
};
#endif
