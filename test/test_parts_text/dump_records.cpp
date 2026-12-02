// Every library record through the real partdbFormatRecord, one after the
// other with a blank line between - the text partdb_find() hands to
// MicroPython. argv[1] = buffer size, argv[2] = 1 to include the vectors.
// Records that do not fit whole are named on stderr.
#include "../../src/partdb/PartDb.cpp"

#include <stdio.h>
#include <stdlib.h>

int main(int argc, char** argv) {
    size_t cap = (argc > 1) ? (size_t)atoi(argv[1]) : 4096;
    bool withVectors = (argc > 2) ? atoi(argv[2]) != 0 : true;
    static char buf[8192];
    if (cap > sizeof(buf)) return 2;
    for (uint16_t i = 0; i < partdbNumRecords(); i++) {
        const PartDbRecord* r = partdbRecordAt(i);
        size_t len = 0;
        buf[0] = '\0';
        if (!partdbFormatRecord(*r, buf, cap, &len, withVectors))
            fprintf(stderr, "TRUNCATED %s\n", r->id);
        printf("%s\n", buf);
    }
    return 0;
}
