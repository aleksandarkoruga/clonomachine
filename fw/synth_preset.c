/* Synth presets, see synth_preset.h. */
#include "synth_preset.h"

#include <stdio.h>
#include <string.h>

#include "jsonp.h"
#include "synth_ctl.h"

int spr_saved(int p) {
    if (p < 0 || p >= SP_NUM)
        return 0;
    if (p == SP_MODWHEEL || p == SP_AFTERTOUCH || p == SP_A_TABLE || p == SP_B_TABLE || p == SP_A_BANK || p == SP_B_BANK)
        return 0;
    if (p >= SP_HARMONY && p <= SP_HARMLEAD)
        return 0;
    if (p >= SP_LIVEATTACK && p <= SP_PRESETMORPH)
        return 0;
    if (p >= SP_SR1SRC && p <= SP_SR4AMT) /* the system routes: the board's, never a preset's */
        return 0;
    return 1;
}

static int name_eq(const char* a, const char* b) {
    for (; *a && *b; ++a, ++b)
        if ((*a | 32) != (*b | 32))
            return 0;
    return *a == *b;
}

int spr_parse(struct sy_preset* pr, const char* txt, int len, char* err, int errn) {
    struct json j;
    json_init(&j, txt, len);
    for (int p = 0; p < SP_NUM; ++p)
        pr->knob[p] = sy_default_knob(p);
    pr->name[0] = 0;
    pr->table[0][0] = pr->table[1][0] = 0;
    char key[40];
    int first = 1;
    while (json_member(&j, &first, key, sizeof(key))) {
        if (name_eq(key, "preset")) {
            int n;
            if (json_int(&j, &n))
                pr->num = n;
        } else if (name_eq(key, "name"))
            json_string(&j, pr->name, sizeof(pr->name));
        else if (name_eq(key, "a_table"))
            json_string(&j, pr->table[0], sizeof(pr->table[0]));
        else if (name_eq(key, "b_table"))
            json_string(&j, pr->table[1], sizeof(pr->table[1]));
        else if (name_eq(key, "params")) {
            int f2 = 1;
            char pk[24];
            while (json_member(&j, &f2, pk, sizeof(pk))) {
                const int p = sy_param_of(pk);
                double x;
                if (p < 0 || !spr_saved(p)) {
                    json_skip(&j);
                    continue;
                }
                if (json_number(&j, &x))
                    pr->knob[p] = sy_knob_of(p, x);
            }
        } else
            json_skip(&j);
    }
    if (j.err) {
        if (err)
            snprintf(err, (size_t)errn, "JSON error at byte %d", json_pos(&j, txt));
        pr->valid = 0;
        return 0;
    }
    pr->valid = 1;
    return 1;
}

int spr_fmt_num(char* out, int n, double x) { /* digits by hand: the firmware's printf has no floats */
    char t[32];
    int k = 0;
    const int neg = x < 0;
    if (neg)
        x = -x;
    if (x > 2e9)
        x = 2e9;
    unsigned long long v = (unsigned long long)(x * 1e6 + 0.5);
    unsigned long long ip = v / 1000000ULL, fp = v % 1000000ULL;
    char d[8];
    int nd = 0;
    for (int i = 0; i < 6; ++i, fp /= 10) /* the six decimals, last first */
        d[5 - i] = (char)('0' + (int)(fp % 10));
    for (nd = 6; nd > 0 && d[nd - 1] == '0'; --nd)
        ;
    if (neg && v)
        t[k++] = '-';
    char r[24];
    int nr = 0;
    do {
        r[nr++] = (char)('0' + (int)(ip % 10));
        ip /= 10;
    } while (ip && nr < 20);
    while (nr)
        t[k++] = r[--nr];
    if (nd) {
        t[k++] = '.';
        for (int i = 0; i < nd; ++i)
            t[k++] = d[i];
    }
    t[k] = 0;
    if (k >= n)
        k = n - 1;
    memcpy(out, t, (size_t)k);
    out[k] = 0;
    return k;
}

static int put_str(char* buf, int n, int at, const char* s) { /* a JSON string, escaped */
    if (at >= n)
        return n;
    buf[at++] = '"';
    for (; *s && at < n - 2; ++s) {
        if (*s == '"' || *s == '\\')
            buf[at++] = '\\';
        buf[at++] = (*s >= ' ') ? *s : ' ';
    }
    if (at < n)
        buf[at++] = '"';
    return at;
}

int spr_write(char* buf, int n, const int32_t* knob, int num, const char* name, const char* a_table, const char* b_table) {
    int at = snprintf(buf, (size_t)n, "{\n  \"preset\": %d,\n  \"name\": ", num);
    at = put_str(buf, n, at, name ? name : "");
    if (a_table && a_table[0]) {
        at += snprintf(buf + at, (size_t)(at < n ? n - at : 0), ",\n  \"a_table\": ");
        at = put_str(buf, n, at, a_table);
    }
    if (b_table && b_table[0]) {
        at += snprintf(buf + at, (size_t)(at < n ? n - at : 0), ",\n  \"b_table\": ");
        at = put_str(buf, n, at, b_table);
    }
    at += snprintf(buf + at, (size_t)(at < n ? n - at : 0), ",\n  \"params\": {");
    int any = 0;
    for (int p = 0; p < SP_NUM && at < n; ++p) {
        if (!spr_saved(p))
            continue;
        char v[24];
        spr_fmt_num(v, sizeof(v), sy_natural_of(p, knob[p]));
        at += snprintf(buf + at, (size_t)(at < n ? n - at : 0), "%s\n    \"%s\": %s", any ? "," : "", sy_param_name(p), v);
        any = 1;
    }
    at += snprintf(buf + at, (size_t)(at < n ? n - at : 0), "\n  }\n}\n");
    return at < n ? at : 0;
}

/* an LFO's shape that is a generator (fw/synth_ctl.h struct sy_gen): no crossfade, a switch */
static int gen_shape(int p, int32_t k) {
    return (p - SP_LFO1SHAPE) % 7 == 0 && p >= SP_LFO1SHAPE && p <= SP_LFO4SHAPE && sy_natural_of(p, k) >= SY_GEN_SHAPE - 0.5;
}

void spr_morph(const struct sy_preset* a, const struct sy_preset* b, int32_t m, int32_t* knob) {
    const int va = a && a->valid, vb = b && b->valid;
    if (!va && !vb)
        return;
    if (m < 0) m = 0;
    if (m > 65536) m = 65536;
    for (int p = 0; p < SP_NUM; ++p) {
        if (!spr_saved(p))
            continue;
        if (!vb)
            knob[p] = a->knob[p];
        else if (!va)
            knob[p] = b->knob[p];
        else if (sy_param_is_int(p) || gen_shape(p, a->knob[p]) || gen_shape(p, b->knob[p]))
            knob[p] = m < 32768 ? a->knob[p] : b->knob[p];
        else
            knob[p] = a->knob[p] + (int32_t)(((int64_t)(b->knob[p] - a->knob[p]) * m) >> 16);
    }
}

const char* spr_table(const struct sy_preset* a, const struct sy_preset* b, int32_t m, int osc) {
    const int va = a && a->valid, vb = b && b->valid;
    osc &= 1;
    if (va && (!vb || m < 32768))
        return a->table[osc];
    if (vb)
        return b->table[osc];
    return "";
}

void spr_clean_name(char* out, int n, const char* in) {
    int k = 0;
    for (; in && *in && k < n - 1; ++in) {
        char c = *in;
        if (c >= 'A' && c <= 'Z')
            c = (char)(c | 32);
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_'))
            c = '_';
        out[k++] = c;
    }
    out[k] = 0;
}
