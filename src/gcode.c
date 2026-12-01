#include "gcode.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define PI 3.14159265358979323846
#define CHORD_SAGITTA 0.01        /* mm, largest gap between a parsed arc and its chords */

/* ---------------------------------------------------------------- writer */

/* Writes a coordinate in thousandths of a millimetre with exactly three decimals (never "-0.000"). */
static void fmt_milli(long long n, char *buf, size_t size)
{
    snprintf(buf, size, "%s%lld.%03lld", n < 0 ? "-" : "", llabs(n) / 1000, llabs(n) % 1000);
}

static long long to_milli(double v) { return llround(v * 1000.0); }

/* A feed rate with up to three decimals and no trailing zeros. */
static void fmt_feed(double f, char *buf, size_t size)
{
    snprintf(buf, size, "%.3f", f);
    char *end = buf + strlen(buf);
    while (end > buf && end[-1] == '0') *--end = '\0';
    if (end > buf && end[-1] == '.') *--end = '\0';
}

typedef struct {
    long long x, y, z;            /* machine position in thousandths, as written */
    bool xy_known;
    double last_feed;
} WriterState;

static void put_axis(StrBuf *out, char letter, long long v)
{
    char b[40];
    fmt_milli(v, b, sizeof b);
    sb_printf(out, " %c%s", letter, b);
}

/* Writes one motion line; returns without output when it would change nothing. */
static void put_motion(StrBuf *out, WriterState *st, const char *g, long long nx, long long ny,
                       long long nz, bool arc, long long ci, long long cj, double feed)
{
    /* Arcs always carry X and Y: some controllers reject an arc without them. */
    bool dx = arc || !st->xy_known || nx != st->x, dy = arc || !st->xy_known || ny != st->y, dz = nz != st->z;
    if (!arc && !dx && !dy && !dz) return;
    sb_printf(out, "%s", g);
    if (dx) put_axis(out, 'X', nx);
    if (dy) put_axis(out, 'Y', ny);
    if (dz) put_axis(out, 'Z', nz);
    if (arc) { put_axis(out, 'I', ci); put_axis(out, 'J', cj); }
    if (feed > 0 && feed != st->last_feed) {
        char b[40];
        fmt_feed(feed, b, sizeof b);
        sb_printf(out, " F%s", b);
        st->last_feed = feed;
    }
    sb_printf(out, "\n");
    st->x = nx; st->y = ny; st->z = nz; st->xy_known = true;
}

static const char *zero_name(ZZero z)
{
    switch (z) {
    case ZERO_STOCK_BOTTOM: return "stock bottom";
    case ZERO_MODEL: return "model origin";
    default: return "stock top";
    }
}

void gcode_write(const Toolpath *tp, const FeatureList *features, const Config *cfg, StrBuf *out)
{
    sb_printf(out, "(gcoder GRBL program)\n");
    sb_printf(out, "(Tool: diameter %g mm, flute length %g mm)\n", cfg->tool_diameter, cfg->flute_length);
    sb_printf(out, "(Feed XY %g Z %g mm/min, spindle %d rpm)\n", cfg->feed_xy, cfg->feed_z, cfg->spindle_rpm);
    sb_printf(out, "(Zero: X0 Y0 = model origin + offset [%g, %g]; Z0 = %s)\n", cfg->offset_x,
              cfg->offset_y, zero_name(cfg->z_zero));
    sb_printf(out, "G21 G90 G17 G94\n");

    /* The machine position is unknown: raise Z before any XY word appears. */
    char b[40];
    long long safe = to_milli(tp->safe_z);
    fmt_milli(safe, b, sizeof b);
    sb_printf(out, "G0 Z%s\n", b);
    sb_printf(out, "M3 S%d\n", cfg->spindle_rpm);
    if (cfg->spindle_delay > 0) {
        /* GRBL goes on to the next line at once: without a dwell the first plunge may meet a spindle
           that is still gaining speed. P is in seconds. */
        fmt_feed(cfg->spindle_delay, b, sizeof b);
        sb_printf(out, "G4 P%s\n", b);
    }

    WriterState st = { 0, 0, safe, false, -1 };
    double ux = 0, uy = 0;        /* unrounded end of the previous move, for arc centres */
    int feature = -1;
    for (int k = 0; k < tp->count; k++) {
        const Move *m = &tp->items[k];
        if (m->feature >= 0 && m->feature != feature) {
            feature = m->feature;
            if (features && feature < features->count) {
                const Feature *f = &features->items[feature];
                sb_printf(out, "(feature %d: %s at %.3f %.3f)\n", feature, feature_kind_name(f->kind),
                          print_mm(f->cx), print_mm(f->cy));
            }
        }
        long long nx = to_milli(m->x), ny = to_milli(m->y), nz = to_milli(m->z);
        if (m->kind == MOVE_RAPID) {
            bool xy = !st.xy_known || nx != st.x || ny != st.y;
            if (xy && nz != st.z && nz > st.z) {
                put_motion(out, &st, "G0", st.x, st.y, nz, false, 0, 0, 0);
                put_motion(out, &st, "G0", nx, ny, nz, false, 0, 0, 0);
            } else if (xy && nz != st.z) {
                put_motion(out, &st, "G0", nx, ny, st.z, false, 0, 0, 0);
                put_motion(out, &st, "G0", nx, ny, nz, false, 0, 0, 0);
            } else {
                put_motion(out, &st, "G0", nx, ny, nz, false, 0, 0, 0);
            }
        } else if (m->kind == MOVE_FEED) {
            put_motion(out, &st, "G1", nx, ny, nz, false, 0, 0, m->feed);
        } else {
            /* Keep the centre where the ideal path puts it, measured from the start as written. */
            long long ci = to_milli(ux + m->i) - st.x, cj = to_milli(uy + m->j) - st.y;
            put_motion(out, &st, m->kind == MOVE_ARC_CW ? "G2" : "G3", nx, ny, nz, true, ci, cj, m->feed);
        }
        ux = m->x; uy = m->y;
    }

    fmt_milli(safe, b, sizeof b);
    sb_printf(out, "G0 Z%s\n", b);
    sb_printf(out, "M5\nM2\n");
}

/* ---------------------------------------------------------------- parser */

void segments_free(SegmentList *l)
{
    free(l->items);
    l->items = NULL;
    l->count = l->cap = 0;
}

typedef struct {
    double x, y, z;
    int mode;                     /* -1 until a G0..G3 is seen */
    double feed;
    double t;
    bool started;
    double rate;                  /* rapid, mm/s */
    SegmentList *out;
} Parser;

static void emit(Parser *p, double x1, double y1, double z1, bool cutting, int line)
{
    double len = sqrt((x1 - p->x) * (x1 - p->x) + (y1 - p->y) * (y1 - p->y) + (z1 - p->z) * (z1 - p->z));
    if (len > 1e-12) {
        double speed = cutting ? p->feed / 60.0 : p->rate;
        p->t += len / speed;
        Segment s = { p->x, p->y, p->z, x1, y1, z1, cutting, line, p->t };
        LIST_PUSH(p->out, s);
    }
    p->x = x1; p->y = y1; p->z = z1;
}

static void emit_arc(Parser *p, double x1, double y1, double z1, double ci, double cj, bool cw, int line)
{
    double cx = p->x + ci, cy = p->y + cj;
    double r0 = hypot(p->x - cx, p->y - cy), r1 = hypot(x1 - cx, y1 - cy);
    double a0 = atan2(p->y - cy, p->x - cx), a1 = atan2(y1 - cy, x1 - cx);
    double sweep = a1 - a0;
    bool full = hypot(x1 - p->x, y1 - p->y) < 1e-6;
    if (cw) {
        while (sweep >= 0) sweep -= 2 * PI;
        if (full) sweep = -2 * PI;
    } else {
        while (sweep <= 0) sweep += 2 * PI;
        if (full) sweep = 2 * PI;
    }
    double r = fmax(r0, r1);
    double step = 2 * PI;
    if (r > 0) {
        double c = 1.0 - CHORD_SAGITTA / r;
        step = c <= -1 ? 2 * PI : 2 * acos(c);
    }
    int n = (int)ceil(fabs(sweep) / step);
    if (n < 1) n = 1;
    double sz = p->z;
    for (int k = 1; k <= n; k++) {
        double f = (double)k / n;
        if (k == n) { emit(p, x1, y1, z1, true, line); break; }
        double a = a0 + sweep * f, rr = r0 + (r1 - r0) * f;
        emit(p, cx + rr * cos(a), cy + rr * sin(a), sz + (z1 - sz) * f, true, line);
    }
}

typedef struct { bool has[26]; double val[26]; } Words;

static bool parse_line(Parser *p, const char *s, int line, Error *err)
{
    Words w;
    memset(&w, 0, sizeof w);
    int gcodes[8], ng = 0;
    while (*s) {
        if (isspace((unsigned char)*s)) { s++; continue; }
        if (*s == '(') {
            while (*s && *s != ')') s++;
            if (!*s) return fail(err, "line %d: unterminated comment", line);
            s++;
            continue;
        }
        char letter = *s++;
        if (!(letter >= 'A' && letter <= 'Z'))
            return fail(err, "line %d: unexpected character '%c'", line, isprint((unsigned char)letter) ? letter : '?');
        char *end;
        double v = strtod(s, &end);
        if (end == s) return fail(err, "line %d: word '%c' has no number", line, letter);
        s = end;
        if (letter == 'G' || letter == 'M') {
            if (v != floor(v) || v < 0 || v > 999)
                return fail(err, "line %d: unsupported word %c%g", line, letter, v);
            int code = (int)v;
            bool ok = letter == 'G' ? (code <= 4 || code == 21 || code == 90 || code == 17 || code == 94)
                                    : (code == 2 || code == 3 || code == 5);
            if (!ok) return fail(err, "line %d: unsupported word %c%d", line, letter, code);
            if (letter == 'G') { if (ng < 8) gcodes[ng++] = code; }
        } else if (strchr("XYZIJFSP", letter)) {
            w.has[letter - 'A'] = true;
            w.val[letter - 'A'] = v;
        } else {
            return fail(err, "line %d: unsupported word %c%g", line, letter, v);
        }
    }
    bool dwell = false;
    for (int k = 0; k < ng; k++) {
        if (gcodes[k] <= 3) p->mode = gcodes[k];
        if (gcodes[k] == 4) dwell = true;
    }
    if (dwell != w.has['P' - 'A']) return fail(err, "line %d: G4 and P go together", line);
    if (dwell) {
        if (!(w.val['P' - 'A'] >= 0)) return fail(err, "line %d: dwell time must not be negative", line);
        if (ng > 1 || w.has['X' - 'A'] || w.has['Y' - 'A'] || w.has['Z' - 'A'])
            return fail(err, "line %d: G4 must be on a line of its own", line);
        p->t += w.val['P' - 'A'];
        return true;
    }

    if (w.has['F' - 'A']) {
        if (!(w.val['F' - 'A'] > 0)) return fail(err, "line %d: feed rate must be positive", line);
        p->feed = w.val['F' - 'A'];
    }
    bool axes = w.has['X' - 'A'] || w.has['Y' - 'A'] || w.has['Z' - 'A'];
    if (!axes && !(p->mode >= 2 && (w.has['I' - 'A'] || w.has['J' - 'A']))) return true;
    if (p->mode < 0) return fail(err, "line %d: motion without G0, G1, G2 or G3", line);
    if (!p->started) {
        p->started = true;
        if (p->mode == 0 && w.has['Z' - 'A']) p->z = w.val['Z' - 'A'];
    }
    double x1 = w.has['X' - 'A'] ? w.val['X' - 'A'] : p->x;
    double y1 = w.has['Y' - 'A'] ? w.val['Y' - 'A'] : p->y;
    double z1 = w.has['Z' - 'A'] ? w.val['Z' - 'A'] : p->z;
    if (p->mode == 0) {
        emit(p, x1, y1, z1, false, line);
        return true;
    }
    if (!(p->feed > 0)) return fail(err, "line %d: cutting move without a feed rate", line);
    if (p->mode == 1) {
        emit(p, x1, y1, z1, true, line);
        return true;
    }
    if (!w.has['I' - 'A'] && !w.has['J' - 'A']) return fail(err, "line %d: arc without I or J", line);
    emit_arc(p, x1, y1, z1, w.has['I' - 'A'] ? w.val['I' - 'A'] : 0, w.has['J' - 'A'] ? w.val['J' - 'A'] : 0,
             p->mode == 2, line);
    return true;
}

bool gcode_parse(const char *text, double rapid_rate, SegmentList *out, Error *err)
{
    memset(out, 0, sizeof *out);
    if (!(rapid_rate > 0)) return fail(err, "rapid rate must be positive");
    Parser p = { 0, 0, 0, -1, 0, 0, false, rapid_rate / 60.0, out };
    int line = 0;
    const char *s = text;
    while (*s) {
        const char *e = strchr(s, '\n');
        size_t n = e ? (size_t)(e - s) : strlen(s);
        char *buf = malloc(n + 1);
        if (!buf) abort();
        memcpy(buf, s, n);
        buf[n] = '\0';
        line++;
        bool ok = parse_line(&p, buf, line, err);
        free(buf);
        if (!ok) { segments_free(out); return false; }
        s += n;
        if (*s == '\n') s++;
    }
    return true;
}
