#include "stl.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

void path_stem(const char *path, char *out, size_t size)
{
    const char *base = strrchr(path, '/');
    const char *back = strrchr(path, '\\');     /* a Windows path as the user typed it */
    if (back && (!base || back > base)) base = back;
    base = base ? base + 1 : path;
    snprintf(out, size, "%s", base);
    char *dot = strrchr(out, '.');
    if (dot && dot != out) *dot = '\0';
}

static uint32_t rd32(const unsigned char *p)
{
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static float rdf(const unsigned char *p)
{
    uint32_t u = rd32(p);
    float f;
    memcpy(&f, &u, sizeof f);
    return f;
}

static void add_tri(Mesh *m, int *cap, const double a[3], const double b[3], const double c[3])
{
    if (m->nt == *cap) {
        *cap = *cap ? *cap * 2 : 64;
        m->t = realloc(m->t, (size_t)*cap * sizeof *m->t);
        m->v = realloc(m->v, (size_t)*cap * 3 * sizeof *m->v);
        if (!m->t || !m->v) abort();
    }
    memcpy(m->v[m->nv], a, sizeof(double[3]));
    memcpy(m->v[m->nv + 1], b, sizeof(double[3]));
    memcpy(m->v[m->nv + 2], c, sizeof(double[3]));
    m->t[m->nt][0] = m->nv;
    m->t[m->nt][1] = m->nv + 1;
    m->t[m->nt][2] = m->nv + 2;
    m->nv += 3;
    m->nt++;
}

#define MAX_STL_BYTES 1000000000L   /* far more than any part; a larger "file" is not one */

bool stl_read(const char *path, Mesh *out, Error *err)
{
    memset(out, 0, sizeof *out);
    FILE *f = fopen(path, "rb");
    if (!f) return fail(err, "cannot open STL file %s", path);
    fseek(f, 0, SEEK_END);
    long size = ftell(f);
    fseek(f, 0, SEEK_SET);
    /* a directory opens too on some systems, and then reports a nonsense size */
    if (size < 0 || size > MAX_STL_BYTES) {
        fclose(f);
        return fail(err, "cannot read STL file %s", path);
    }
    unsigned char *buf = malloc((size_t)size + 1);
    if (!buf) abort();
    if (fread(buf, 1, (size_t)size, f) != (size_t)size) {
        free(buf); fclose(f);
        return fail(err, "cannot read STL file %s", path);
    }
    fclose(f);
    buf[size] = '\0';
    path_stem(path, out->name, sizeof out->name);

    int cap = 0;
    bool binary = size >= 84 && (size_t)size == 84 + 50 * (size_t)rd32(buf + 80);
    if (binary) {
        uint32_t n = rd32(buf + 80);
        for (uint32_t i = 0; i < n; i++) {
            const unsigned char *p = buf + 84 + 50 * (size_t)i + 12;
            double vt[3][3];
            for (int a = 0; a < 3; a++)
                for (int k = 0; k < 3; k++) vt[a][k] = rdf(p + 12 * a + 4 * k);
            add_tri(out, &cap, vt[0], vt[1], vt[2]);
        }
    } else {
        if (size < 5 || strncmp((char *)buf, "solid", 5) != 0) {
            free(buf); mesh_free(out);
            return fail(err, "%s is not a valid STL file", path);
        }
        /* The vertices, three to a facet. "vertex" and "endloop" count only as words of their own
           (a solid may be called vertex_plate); at each endloop the facet must have had three. */
        double vt[3][3];
        int have = 0, in_loop = 0;
        bool bad_facet = false;
        char *p = (char *)buf;
        while (!bad_facet) {
            char *v = strstr(p, "vertex"), *l = strstr(p, "endloop");
            if (!v && !l) break;
            bool is_vertex = v && (!l || v < l);
            char *kw = is_vertex ? v : l;
            size_t kl = is_vertex ? 6 : 7;
            bool word = (kw == (char *)buf || strchr(" \t\r\n", kw[-1])) && (kw[kl] == '\0' || strchr(" \t\r\n", kw[kl]));
            p = kw + kl;
            if (!word) continue;
            if (!is_vertex) {
                bad_facet = in_loop != 3;
                in_loop = 0;
                continue;
            }
            char *end;
            for (int k = 0; k < 3; k++) {
                vt[have][k] = strtod(p, &end);
                if (end == p) {
                    free(buf); mesh_free(out);
                    return fail(err, "%s: malformed vertex in ASCII STL", path);
                }
                p = end;
            }
            in_loop++;
            if (++have == 3) { add_tri(out, &cap, vt[0], vt[1], vt[2]); have = 0; }
        }
        if (bad_facet || have != 0) {
            free(buf); mesh_free(out);
            return fail(err, "%s: an ASCII STL facet does not have exactly three vertices", path);
        }
    }
    free(buf);
    if (out->nt == 0) {
        mesh_free(out);
        return fail(err, "%s contains no triangles", path);
    }
    return true;
}

static void wr32(unsigned char *p, uint32_t u)
{
    p[0] = u & 255; p[1] = (u >> 8) & 255; p[2] = (u >> 16) & 255; p[3] = (u >> 24) & 255;
}

bool stl_write(const char *path, const Mesh *m, Error *err)
{
    FILE *f = fopen(path, "wb");
    if (!f) return fail(err, "cannot write STL file %s", path);
    unsigned char hdr[84] = {0};
    snprintf((char *)hdr, 80, "gcoder binary STL");
    wr32(hdr + 80, (uint32_t)m->nt);
    bool ok = fwrite(hdr, 1, 84, f) == 84;
    for (int i = 0; ok && i < m->nt; i++) {
        unsigned char rec[50] = {0};
        for (int a = 0; a < 3; a++)
            for (int k = 0; k < 3; k++) {
                float fv = (float)m->v[m->t[i][a]][k];
                uint32_t u;
                memcpy(&u, &fv, sizeof u);
                wr32(rec + 12 + 12 * a + 4 * k, u);
            }
        ok = fwrite(rec, 1, 50, f) == 50;
    }
    if (fclose(f) != 0) ok = false;
    return ok ? true : fail(err, "error writing STL file %s", path);
}
