#include "threemf.h"

#include <miniz.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

bool threemf_unit_scale(const char *unit, double *mm)
{
    static const struct { const char *name; double mm; } units[] = {
        {"micron", 0.001}, {"millimeter", 1}, {"centimeter", 10},
        {"inch", 25.4}, {"foot", 304.8}, {"meter", 1000},
    };
    for (size_t i = 0; i < sizeof units / sizeof *units; i++)
        if (strcmp(unit, units[i].name) == 0) { *mm = units[i].mm; return true; }
    return false;
}

static bool is_space(char c) { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }

/* Returns the value of attribute name inside the tag text [s, e), or NULL. Values may be quoted with
   " or ', with white space around the = sign, as XML allows. */
static const char *attr(const char *s, const char *e, const char *name, size_t *len)
{
    size_t nl = strlen(name);
    const char *p = s;
    while (p < e) {
        while (p < e && is_space(*p)) p++;
        const char *key = p;
        while (p < e && !is_space(*p) && *p != '=' && *p != '/' && *p != '>' && *p != '"' && *p != '\'') p++;
        size_t kl = (size_t)(p - key);
        if (kl == 0) { p++; continue; }
        while (p < e && is_space(*p)) p++;
        if (p >= e || *p != '=') continue;
        p++;
        while (p < e && is_space(*p)) p++;
        if (p >= e || (*p != '"' && *p != '\'')) continue;
        char quote = *p++;
        const char *v = p;
        while (p < e && *p != quote) p++;
        if (kl == nl && strncmp(key, name, nl) == 0) {
            *len = (size_t)(p - v);
            return v;
        }
        if (p < e) p++;
    }
    return NULL;
}

/* The attribute as a finite number; false when it is missing or is not one. */
static bool attr_num(const char *s, const char *e, const char *name, double *out)
{
    size_t len;
    const char *v = attr(s, e, name, &len);
    char buf[64];
    if (!v || len == 0 || len >= sizeof buf) return false;
    memcpy(buf, v, len);
    buf[len] = '\0';
    char *end;
    double d = strtod(buf, &end);
    while (is_space(*end)) end++;
    if (end == buf || *end || !isfinite(d)) return false;
    *out = d;
    return true;
}

/* The attribute as a whole number that is not negative. */
static bool attr_index(const char *s, const char *e, const char *name, int *out)
{
    double d;
    if (!attr_num(s, e, name, &d) || d < 0 || d > 2147483647.0 || d != floor(d)) return false;
    *out = (int)d;
    return true;
}

/* The end of the tag that starts at p: the first > outside a quoted value. */
static const char *tag_end(const char *p, const char *end)
{
    char quote = 0;
    for (; p < end; p++) {
        if (quote) { if (*p == quote) quote = 0; }
        else if (*p == '"' || *p == '\'') quote = *p;
        else if (*p == '>') return p;
    }
    return NULL;
}

/* Copies an attribute value into dst, decoding the five predefined XML entities. */
static void copy_text(char *dst, size_t size, const char *v, size_t len)
{
    static const struct { const char *name; char c; } ent[] = {
        { "&amp;", '&' }, { "&lt;", '<' }, { "&gt;", '>' }, { "&quot;", '"' }, { "&apos;", '\'' },
    };
    size_t n = 0;
    for (size_t i = 0; i < len && n + 1 < size; ) {
        bool hit = false;
        for (size_t k = 0; k < sizeof ent / sizeof *ent && !hit; k++) {
            size_t el = strlen(ent[k].name);
            if (len - i >= el && strncmp(v + i, ent[k].name, el) == 0) {
                dst[n++] = ent[k].c;
                i += el;
                hit = true;
            }
        }
        if (!hit) dst[n++] = v[i++];
    }
    dst[n] = '\0';
}

typedef struct { int id; Mesh mesh; } Object;
typedef struct { Object *items; int count, cap; } ObjectList;
typedef struct { int objectid; bool has_tf; double tf[12]; } Item;
typedef struct { Item *items; int count, cap; } ItemList;

/* Parses exactly 12 numbers; false for anything else. */
static bool parse_transform(const char *v, size_t len, Item *it)
{
    char buf[512];
    if (len >= sizeof buf) return false;
    snprintf(buf, sizeof buf, "%.*s", (int)len, v);
    char *p = buf;
    for (int n = 0; n < 12; n++) {
        char *end;
        it->tf[n] = strtod(p, &end);
        if (end == p) return false;
        p = end;
    }
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') p++;
    it->has_tf = true;
    return *p == '\0';
}

/* Bounded strstr over [s, e). */
static const char *find_str(const char *s, const char *e, const char *needle)
{
    size_t n = strlen(needle);
    for (; (size_t)(e - s) >= n; s++)
        if (memcmp(s, needle, n) == 0) return s;
    return NULL;
}

static void free_objects(ObjectList *o)
{
    for (int i = 0; i < o->count; i++) mesh_free(&o->items[i].mesh);
    free(o->items);
}

bool threemf_read(const char *path, MeshList *out, char unit[16], Error *err)
{
    memset(out, 0, sizeof *out);
    snprintf(unit, 16, "millimeter");
    mz_zip_archive zip;
    memset(&zip, 0, sizeof zip);
    if (!mz_zip_reader_init_file(&zip, path, 0)) return fail(err, "cannot open 3MF file %s", path);
    size_t size = 0;
    char *raw = mz_zip_reader_extract_file_to_heap(&zip, "3D/3dmodel.model", &size, 0);
    mz_zip_reader_end(&zip);
    if (!raw) return fail(err, "%s has no 3D/3dmodel.model", path);
    /* miniz returns an exactly sized buffer without a terminator. */
    char *xml = malloc(size + 1);
    if (!xml) abort();
    memcpy(xml, raw, size);
    xml[size] = '\0';
    mz_free(raw);

    ObjectList objs = {0};
    ItemList items = {0};
    Object *cur = NULL;
    const char *p = xml, *end = xml + size;
    bool ok = true;
    while (ok && (p = memchr(p, '<', (size_t)(end - p))) != NULL) {
        if (end - p >= 4 && memcmp(p, "<!--", 4) == 0) {
            const char *c = find_str(p + 4, end, "-->");
            if (!c) { ok = fail(err, "%s: unterminated comment in 3D/3dmodel.model", path); break; }
            p = c + 3;
            continue;
        }
        const char *te = tag_end(p, end);
        if (!te) { ok = fail(err, "%s: unterminated tag in 3D/3dmodel.model", path); break; }
        if (p + 1 < te && (p[1] == '?' || p[1] == '!')) {        /* declaration */
            p = te + 1;
            continue;
        }
        const char *name = p + 1;
        bool closing = *name == '/';
        if (closing) name++;
        const char *ne = name;
        while (ne < te && *ne != ' ' && *ne != '\t' && *ne != '\n' && *ne != '\r' && *ne != '/') ne++;
        size_t nl = (size_t)(ne - name);
        #define IS(s) (nl == strlen(s) && strncmp(name, s, nl) == 0)
        if (closing) {
            if (IS("object")) cur = NULL;
        } else if (IS("model")) {
            size_t l;
            const char *u = attr(ne, te, "unit", &l);
            if (u) snprintf(unit, 16, "%.*s", (int)l, u);
        } else if (IS("object")) {
            Object o;
            memset(&o, 0, sizeof o);
            if (!attr_index(ne, te, "id", &o.id)) {
                ok = fail(err, "%s: an <object> has no valid id", path);
                break;
            }
            size_t l;
            const char *nm = attr(ne, te, "name", &l);
            if (nm) copy_text(o.mesh.name, sizeof o.mesh.name, nm, l);
            else snprintf(o.mesh.name, sizeof o.mesh.name, "object%d", o.id);
            LIST_PUSH(&objs, o);
            cur = &objs.items[objs.count - 1];
            if (te[-1] == '/') cur = NULL;
        } else if (IS("components") || IS("component")) {
            ok = fail(err, "3MF components are not supported; export bodies, not nested components");
        } else if (IS("vertex") && cur) {
            double v[3] = {0, 0, 0};
            if (!attr_num(ne, te, "x", &v[0]) || !attr_num(ne, te, "y", &v[1]) || !attr_num(ne, te, "z", &v[2])) {
                ok = fail(err, "%s: object \"%s\" has a <vertex> without valid x, y and z", path, cur->mesh.name);
                break;
            }
            cur->mesh.v = realloc(cur->mesh.v, (size_t)(cur->mesh.nv + 1) * sizeof *cur->mesh.v);
            if (!cur->mesh.v) abort();
            memcpy(cur->mesh.v[cur->mesh.nv++], v, sizeof v);
        } else if (IS("triangle") && cur) {
            int a = 0, b = 0, c = 0;
            if (!attr_index(ne, te, "v1", &a) || !attr_index(ne, te, "v2", &b) || !attr_index(ne, te, "v3", &c)) {
                ok = fail(err, "%s: object \"%s\" has a <triangle> without valid v1, v2 and v3", path, cur->mesh.name);
                break;
            }
            cur->mesh.t = realloc(cur->mesh.t, (size_t)(cur->mesh.nt + 1) * sizeof *cur->mesh.t);
            if (!cur->mesh.t) abort();
            cur->mesh.t[cur->mesh.nt][0] = a;
            cur->mesh.t[cur->mesh.nt][1] = b;
            cur->mesh.t[cur->mesh.nt][2] = c;
            cur->mesh.nt++;
        } else if (IS("item")) {
            Item it;
            memset(&it, 0, sizeof it);
            if (!attr_index(ne, te, "objectid", &it.objectid)) {
                ok = fail(err, "%s: a build <item> has no valid objectid", path);
                break;
            }
            size_t l;
            const char *tf = attr(ne, te, "transform", &l);
            if (tf && !parse_transform(tf, l, &it))
                ok = fail(err, "%s: malformed transform on build item %d (expected 12 numbers)", path, it.objectid);
            else LIST_PUSH(&items, it);
        }
        #undef IS
        p = te + 1;
    }
    free(xml);

    for (int i = 0; ok && i < items.count; i++) {
        Object *o = NULL;
        for (int j = 0; j < objs.count; j++)
            if (objs.items[j].id == items.items[i].objectid) { o = &objs.items[j]; break; }
        if (!o) { ok = fail(err, "3MF build item refers to unknown object %d", items.items[i].objectid); break; }
        for (int k = 0; k < o->mesh.nt && ok; k++)
            for (int c = 0; c < 3; c++)
                if (o->mesh.t[k][c] < 0 || o->mesh.t[k][c] >= o->mesh.nv)
                    ok = fail(err, "3MF object \"%s\" has a triangle with an invalid vertex index", o->mesh.name);
        if (!ok) break;
        Mesh m;
        memset(&m, 0, sizeof m);
        memcpy(m.name, o->mesh.name, sizeof m.name);
        mesh_append(&m, &o->mesh);
        if (items.items[i].has_tf) {
            const double *t = items.items[i].tf;
            for (int k = 0; k < m.nv; k++) {
                double x = m.v[k][0], y = m.v[k][1], z = m.v[k][2];
                m.v[k][0] = x * t[0] + y * t[3] + z * t[6] + t[9];
                m.v[k][1] = x * t[1] + y * t[4] + z * t[7] + t[10];
                m.v[k][2] = x * t[2] + y * t[5] + z * t[8] + t[11];
            }
        }
        LIST_PUSH(out, m);
    }
    free_objects(&objs);
    free(items.items);
    if (!ok) { meshlist_free(out); return false; }
    return true;
}
