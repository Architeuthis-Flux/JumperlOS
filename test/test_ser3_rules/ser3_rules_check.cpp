// Host check of src/tubes/Ser3Rules.h: what :watch asks, when a changed{} line is due, and what
// port 7 answers in probe mode and the menus. Run by run.sh. No Arduino, no board.
#include <assert.h>
#include <stdio.h>
#include "Ser3Rules.h"

static Ser3WatchAsk parse(const char* rest, int* topic) {
    *topic = 99;   // ser3WatchParse must set it either way
    return ser3WatchParse(rest, topic);
}

int main() {
    int t;

    // parse
    assert(parse("", &t) == SER3_WATCH_LIST && t == -1);
    assert(parse("routing", &t) == SER3_WATCH_STATE && t == 0);
    assert(parse("routing:on", &t) == SER3_WATCH_ON && t == 0);
    assert(parse("routing:off", &t) == SER3_WATCH_OFF && t == 0);
    assert(parse("routing:maybe", &t) == SER3_WATCH_USAGE && t == 0);
    assert(parse("routing:", &t) == SER3_WATCH_USAGE && t == 0);
    assert(parse("routing:on:x", &t) == SER3_WATCH_USAGE && t == 0);
    assert(parse("taps", &t) == SER3_WATCH_UNKNOWN_TOPIC && t == -1);
    assert(parse("taps:on", &t) == SER3_WATCH_UNKNOWN_TOPIC && t == -1);
    assert(parse("rout", &t) == SER3_WATCH_UNKNOWN_TOPIC && t == -1);
    assert(parse(":on", &t) == SER3_WATCH_UNKNOWN_TOPIC && t == -1);

    // due
    assert(ser3WatchDue(true, 7, 6, true, 64));
    assert(!ser3WatchDue(false, 7, 6, true, 64));
    assert(!ser3WatchDue(true, 7, 7, true, 64));
    assert(!ser3WatchDue(true, 7, 6, false, 64));
    assert(!ser3WatchDue(true, 7, 6, true, 39));
    assert(ser3WatchDue(true, 1, 4000000000u, true, 40));   // a reboot: the counter starts again at 1

    // modal
    const char* yes[] = { "N", ":nets", ":ver", ":gen", ":paths", ":crossbar", ":xbar", ":watch",
                          ":watch:routing:on", ":watch:routing:off", ":stop", ":GEN" };
    for (const char* s : yes) assert(ser3ModalAnswers(s));
    const char* no[] = { "", ".", "A", "V", "K", "b", "n", ":n", ":every:1ms:10:gen", ":bench", ":repeat",
                         ":r", ":leds", ":oled:stream:on", ":yaml", ":genx", ":" };
    for (const char* s : no) assert(!ser3ModalAnswers(s));

    // the seven: BOARD_PORT.SENDS of the lab's web/board_port.js without their line ends. Every one
    // is answered in probe mode and the menus, or the page meets a refusal it does not read.
    const char* seven[] = { "N", ":ver", ":gen", ":paths", ":crossbar", ":watch:routing:on", ":watch:routing:off" };
    for (const char* s : seven) assert(ser3ModalAnswers(s));

    // the ok list of usbSer3_sendBusy (Ser3Backchannel.cpp), word for word: a refusal must not
    // offer what the port refuses there. Change the two together.
    const char* ok[] = { "N", ":nets", ":ver", ":gen", ":paths", ":crossbar", ":xbar", ":watch", ":stop" };
    for (const char* s : ok) assert(ser3ModalAnswers(s));

    printf("ser3 rules: ok\n");
    return 0;
}
