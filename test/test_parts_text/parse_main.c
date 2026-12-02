// The MicroPython side of the parts text bridge, on the host: the real
// functions between the TEXT BRIDGE markers of
// modules/jumperless/modjumperless.c (parts_text_check.py cuts them into
// text_bridge.inc) compiled against a stand-in for the few mp_obj calls
// they make. Reads text on stdin, prints what Python would get as JSON.
// argv[1] = "scan" parses a scan report, "records" a run of records.
#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef double mp_float_t;
typedef struct obj* mp_obj_t;
typedef struct { mp_obj_t key, value; } mp_map_elem_t;
typedef struct { size_t alloc, used; mp_map_elem_t* table; } mp_map_t;
struct obj {
    char t;   // s i f l d
    char* s; long i; double f;
    mp_obj_t* items; size_t n;
    mp_map_t map;
};
#define MP_MAP_LOOKUP 0
static mp_obj_t mk(char t) { mp_obj_t o = calloc(1, sizeof(*o)); o->t = t; return o; }
static mp_obj_t mp_obj_new_str(const char* s, size_t n) {
    mp_obj_t o = mk('s'); o->s = malloc(n + 1); memcpy(o->s, s, n); o->s[n] = 0; return o;
}
static mp_obj_t mp_obj_new_int(long i) { mp_obj_t o = mk('i'); o->i = i; return o; }
static mp_obj_t mp_obj_new_float(double f) { mp_obj_t o = mk('f'); o->f = f; return o; }
static mp_obj_t mp_obj_new_list(size_t n, void* x) { (void)n; (void)x; return mk('l'); }
static void mp_obj_list_append(mp_obj_t l, mp_obj_t v) {
    l->items = realloc(l->items, (l->n + 1) * sizeof(mp_obj_t)); l->items[l->n++] = v;
}
static mp_obj_t mp_obj_new_dict(size_t n) { (void)n; return mk('d'); }
static mp_map_t* mp_obj_dict_get_map(mp_obj_t d) { return &d->map; }
static bool mp_obj_equal(mp_obj_t a, mp_obj_t b) { return a->t == 's' && b->t == 's' && strcmp(a->s, b->s) == 0; }
static mp_map_elem_t* mp_map_lookup(mp_map_t* m, mp_obj_t k, int kind) {
    (void)kind;
    for (size_t i = 0; i < m->used; i++) if (mp_obj_equal(m->table[i].key, k)) return &m->table[i];
    return NULL;
}
static void mp_obj_dict_store(mp_obj_t d, mp_obj_t k, mp_obj_t v) {
    mp_map_elem_t* e = mp_map_lookup(&d->map, k, 0);
    if (e) { e->value = v; return; }
    d->map.table = realloc(d->map.table, (d->map.used + 1) * sizeof(mp_map_elem_t));
    d->map.table[d->map.used].key = k; d->map.table[d->map.used].value = v;
    d->map.used++; d->map.alloc = d->map.used;
}
static bool mp_map_slot_is_filled(mp_map_t* m, size_t i) { return i < m->used; }
static bool mp_obj_is_str(mp_obj_t o) { return o->t == 's'; }
static const char* mp_obj_str_get_str(mp_obj_t o) { return o->s; }

#include "text_bridge.inc"

static void js(mp_obj_t o) {
    if (o->t == 's') {
        putchar('"');
        for (char* c = o->s; *c; c++) { if (*c == '"' || *c == '\\') putchar('\\'); putchar(*c); }
        putchar('"');
    } else if (o->t == 'i') printf("%ld", o->i);
    else if (o->t == 'f') printf("{\"float\": %.9g}", o->f);
    else if (o->t == 'l') {
        putchar('[');
        for (size_t i = 0; i < o->n; i++) { if (i) putchar(','); js(o->items[i]); }
        putchar(']');
    } else {
        putchar('{');
        for (size_t i = 0; i < o->map.used; i++) {
            if (i) putchar(',');
            js(o->map.table[i].key); putchar(':'); js(o->map.table[i].value);
        }
        putchar('}');
    }
}

int main(int argc, char** argv) {
    static char text[1 << 20];
    size_t n = fread(text, 1, sizeof(text) - 1, stdin);
    text[n] = 0;
    if (argc > 1 && strcmp(argv[1], "scan") == 0) {
        js(jl_scan_text_to_dict(text));
    } else {
        const char* cur = text;
        putchar('[');
        for (int k = 0; *cur; k++) { if (k) putchar(','); js(jl_fields_to_dict(&cur)); }
        putchar(']');
    }
    putchar('\n');
    (void)jl_text_to_dict;
    return 0;
}
