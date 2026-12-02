/**
 * @file Ser3Rules.h
 * @brief Port 7's rules that have no hardware in them, so a host program can check them
 *        (test/test_ser3_rules): what :watch asks, when a changed{} line is due, and what
 *        the port answers in probe mode and the menus. Nothing of Arduino is included here.
 */
#ifndef SER3_RULES_H
#define SER3_RULES_H

#include <stdint.h>
#include <string.h>

enum Ser3WatchAsk { SER3_WATCH_LIST, SER3_WATCH_STATE, SER3_WATCH_ON, SER3_WATCH_OFF, SER3_WATCH_UNKNOWN_TOPIC, SER3_WATCH_USAGE };

static const char* const SER3_WATCH_TOPICS[] = { "routing" };
#define SER3_WATCH_NTOPICS 1
#define SER3_WATCH_LINE_ROOM 40   // a line is 30 bytes at most: changed{routing,4294967295}\r\n

// `rest` is what follows "watch" in the verb line, lower case, no leading colon.
// "" lists the watches; "<topic>" asks its state; "<topic>:on" and "<topic>:off" switch it.
// A first word not in the table is an unknown topic whatever follows; a known topic followed
// by any other word is a usage error. *topic is the topic's index, or -1 when none was found.
static inline Ser3WatchAsk ser3WatchParse(const char* rest, int* topic) {
    *topic = -1;
    if (rest[0] == '\0') return SER3_WATCH_LIST;
    const char* c = strchr(rest, ':');
    size_t n = c ? (size_t)(c - rest) : strlen(rest);
    for (int i = 0; i < SER3_WATCH_NTOPICS; i++) {
        if (strlen(SER3_WATCH_TOPICS[i]) == n && strncmp(rest, SER3_WATCH_TOPICS[i], n) == 0) {
            *topic = i;
            if (!c) return SER3_WATCH_STATE;
            if (strcmp(c + 1, "on") == 0) return SER3_WATCH_ON;
            if (strcmp(c + 1, "off") == 0) return SER3_WATCH_OFF;
            return SER3_WATCH_USAGE;
        }
    }
    return SER3_WATCH_UNKNOWN_TOPIC;
}

// A changed{} line is written when the watch is on, the board is idle, the generation is not the
// one last told and the port can take the whole line. "Not equal", never "greater": the counter
// starts again at 1 on boot.
static inline bool ser3WatchDue(bool on, uint32_t gen, uint32_t told, bool idle, int room) {
    return on && idle && gen != told && room >= SER3_WATCH_LINE_ROOM;
}

// What the port answers in probe mode and the menus: "N" exactly, and a ':' line whose head (up to
// the next ':' or space or the end, compared without case) is one of the list. Everything else,
// :every, :bench, :repeat and the single characters but N among it, is refused there.
static inline bool ser3ModalAnswers(const char* inquiry) {
    if (strcmp(inquiry, "N") == 0) return true;
    if (inquiry[0] != ':') return false;
    const char* h = inquiry + 1;
    size_t n = strcspn(h, ": ");
    static const char* const heads[] = { "nets", "ver", "gen", "paths", "crossbar", "xbar", "watch", "stop" };
    for (const char* w : heads) {
        if (strlen(w) != n) continue;
        size_t i = 0;
        while (i < n && (h[i] | 0x20) == w[i]) i++;   // the heads are lower-case letters only
        if (i == n) return true;
    }
    return false;
}

#endif
