#include "shapes.h"
#include "shape.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

Loop loop_rect(double x0, double y0, double x1, double y1)
{
    Loop l = { malloc(8 * sizeof(double)), 4 };
    if (!l.xy) abort();
    double p[8] = { x0, y0, x1, y0, x1, y1, x0, y1 };
    memcpy(l.xy, p, sizeof p);
    return l;
}

Loop loop_circle(double cx, double cy, double diameter, int segments)
{
    Loop l = { malloc((size_t)segments * 2 * sizeof(double)), segments };
    if (!l.xy) abort();
    for (int i = 0; i < segments; i++) {
        double a = 2 * 3.14159265358979323846 * i / segments;
        l.xy[2 * i] = cx + diameter / 2 * cos(a);
        l.xy[2 * i + 1] = cy + diameter / 2 * sin(a);
    }
    return l;
}

void loop_free(Loop *l)
{
    free(l->xy);
    l->xy = NULL;
    l->n = 0;
}

void shape_add_walls(Mesh *m, Loop loop, double z0, double z1)
{
    m->v = realloc(m->v, (size_t)(m->nv + 2 * loop.n) * sizeof *m->v);
    m->t = realloc(m->t, (size_t)(m->nt + 2 * loop.n) * sizeof *m->t);
    if (!m->v || !m->t) abort();
    int base = m->nv;
    for (int i = 0; i < loop.n; i++) {
        double x = loop.xy[2 * i], y = loop.xy[2 * i + 1];
        double lo[3] = { x, y, z0 }, hi[3] = { x, y, z1 };
        memcpy(m->v[base + 2 * i], lo, sizeof lo);
        memcpy(m->v[base + 2 * i + 1], hi, sizeof hi);
    }
    m->nv += 2 * loop.n;
    for (int i = 0; i < loop.n; i++) {
        int j = (i + 1) % loop.n;
        int a0 = base + 2 * i, a1 = a0 + 1, b0 = base + 2 * j, b1 = b0 + 1;
        int t1[3] = { a0, b0, b1 }, t2[3] = { a0, b1, a1 };
        memcpy(m->t[m->nt++], t1, sizeof t1);
        memcpy(m->t[m->nt++], t2, sizeof t2);
    }
}

Mesh shape_plate(double w, double d, double thickness, const double (*holes)[3], int nholes, int segments)
{
    Mesh m;
    memset(&m, 0, sizeof m);
    snprintf(m.name, sizeof m.name, "plate");
    Loop outer = loop_rect(0, 0, w, d);
    shape_add_walls(&m, outer, 0, thickness);
    loop_free(&outer);
    for (int i = 0; i < nholes; i++) {
        Loop h = loop_circle(holes[i][0], holes[i][1], holes[i][2], segments);
        for (int a = 0, b = h.n - 1; a < b; a++, b--) {      /* reverse: holes are clockwise */
            for (int k = 0; k < 2; k++) {
                double tmp = h.xy[2 * a + k];
                h.xy[2 * a + k] = h.xy[2 * b + k];
                h.xy[2 * b + k] = tmp;
            }
        }
        shape_add_walls(&m, h, 0, thickness);
        loop_free(&h);
    }
    return m;
}

static void add_tri(Mesh *m, const double a[3], const double b[3], const double c[3])
{
    m->v = realloc(m->v, (size_t)(m->nv + 3) * sizeof *m->v);
    m->t = realloc(m->t, (size_t)(m->nt + 1) * sizeof *m->t);
    if (!m->v || !m->t) abort();
    memcpy(m->v[m->nv], a, sizeof m->v[0]);
    memcpy(m->v[m->nv + 1], b, sizeof m->v[0]);
    memcpy(m->v[m->nv + 2], c, sizeof m->v[0]);
    int t[3] = { m->nv, m->nv + 1, m->nv + 2 };
    memcpy(m->t[m->nt++], t, sizeof t);
    m->nv += 3;
}

/* a, b, c, d in order around the quad */
static void add_quad(Mesh *m, const double a[3], const double b[3], const double c[3], const double d[3])
{
    add_tri(m, a, b, c);
    add_tri(m, a, c, d);
}

static void add_rect_xy(Mesh *m, double xa, double ya, double xb, double yb, double z)
{
    if (!(xb > xa && yb > ya)) return;
    double a[3] = { xa, ya, z }, b[3] = { xb, ya, z }, c[3] = { xb, yb, z }, d[3] = { xa, yb, z };
    add_quad(m, a, b, c, d);
}

/* The wall in the plane x = const from y = 0 to y = d: full height, or under the ramp's profile. */
static void add_side_wall(Mesh *m, double x, double d, double t, bool ramped, double run, double z_low)
{
    double a[3] = { x, 0, 0 }, b[3] = { x, d, 0 }, c[3] = { x, d, t }, e[3] = { x, 0, t };
    if (!ramped) { add_quad(m, a, b, c, e); return; }
    double top[3] = { x, run, t }, low[3] = { x, 0, z_low };
    add_tri(m, a, b, c);
    add_tri(m, a, c, top);
    add_tri(m, a, top, low);
}

Mesh shape_ramp_plate(double w, double d, double thickness, double x0, double x1, double run, double z_low)
{
    Mesh m;
    memset(&m, 0, sizeof m);
    snprintf(m.name, sizeof m.name, "ramp");
    double t = thickness;
    /* bottom, and the flat parts of the top */
    add_rect_xy(&m, 0, 0, w, d, 0);
    add_rect_xy(&m, 0, run, w, d, t);
    add_rect_xy(&m, 0, 0, x0, run, t);
    add_rect_xy(&m, x1, 0, w, run, t);
    /* the ramp, counter-clockwise seen from above */
    double r0[3] = { x0, 0, z_low }, r1[3] = { x1, 0, z_low }, r2[3] = { x1, run, t }, r3[3] = { x0, run, t };
    add_quad(&m, r0, r1, r2, r3);
    /* outer walls */
    double b0[3] = { 0, d, 0 }, b1[3] = { w, d, 0 }, b2[3] = { w, d, t }, b3[3] = { 0, d, t };
    add_quad(&m, b0, b1, b2, b3);
    add_side_wall(&m, 0, d, t, x0 <= 0, run, z_low);
    add_side_wall(&m, w, d, t, x1 >= w, run, z_low);
    double xs[4] = { 0, x0, x1, w };
    for (int k = 0; k < 3; k++) {
        if (!(xs[k + 1] > xs[k])) continue;
        double h = k == 1 ? z_low : t;
        double f0[3] = { xs[k], 0, 0 }, f1[3] = { xs[k + 1], 0, 0 }, f2[3] = { xs[k + 1], 0, h }, f3[3] = { xs[k], 0, h };
        add_quad(&m, f0, f1, f2, f3);
    }
    /* the walls beside the ramp */
    for (int k = 0; k < 2; k++) {
        double x = k ? x1 : x0;
        if (x <= 0 || x >= w) continue;
        double low[3] = { x, 0, z_low }, top[3] = { x, run, t }, corner[3] = { x, 0, t };
        add_tri(&m, low, top, corner);
    }
    return m;
}

Mesh shape_profile_plate(double w, const double (*profile)[2], int n)
{
    Mesh m;
    memset(&m, 0, sizeof m);
    snprintf(m.name, sizeof m.name, "profile");
    double y0 = profile[0][0], y1 = profile[n - 1][0];
    for (int k = 0; k + 1 < n; k++) {
        const double *p = profile[k], *q = profile[k + 1];
        /* the top, counter-clockwise seen from above */
        double a[3] = { 0, p[0], p[1] }, b[3] = { w, p[0], p[1] }, c[3] = { w, q[0], q[1] }, d[3] = { 0, q[0], q[1] };
        add_quad(&m, a, b, c, d);
        /* the end walls under this stretch of the profile */
        for (int s = 0; s < 2; s++) {
            double x = s ? w : 0;
            double e[3] = { x, p[0], 0 }, f[3] = { x, q[0], 0 }, g[3] = { x, q[0], q[1] }, h[3] = { x, p[0], p[1] };
            add_quad(&m, e, f, g, h);
        }
    }
    double f0[3] = { 0, y0, 0 }, f1[3] = { w, y0, 0 }, f2[3] = { w, y0, profile[0][1] }, f3[3] = { 0, y0, profile[0][1] };
    add_quad(&m, f0, f1, f2, f3);
    double b0[3] = { 0, y1, 0 }, b1[3] = { w, y1, 0 }, b2[3] = { w, y1, profile[n - 1][1] }, b3[3] = { 0, y1, profile[n - 1][1] };
    add_quad(&m, b0, b1, b2, b3);
    return m;
}

void shape_translate(Mesh *m, double dx, double dy, double dz)
{
    for (int i = 0; i < m->nv; i++) {
        m->v[i][0] += dx; m->v[i][1] += dy; m->v[i][2] += dz;
    }
}

static int add_vertex(Mesh *m, double x, double y, double z)
{
    m->v = realloc(m->v, (size_t)(m->nv + 1) * sizeof *m->v);
    if (!m->v) abort();
    m->v[m->nv][0] = x; m->v[m->nv][1] = y; m->v[m->nv][2] = z;
    return m->nv++;
}

static void add_triangle(Mesh *m, int a, int b, int c)
{
    m->t = realloc(m->t, (size_t)(m->nt + 1) * sizeof *m->t);
    if (!m->t) abort();
    m->t[m->nt][0] = a; m->t[m->nt][1] = b; m->t[m->nt][2] = c;
    m->nt++;
}

/* Trapezoids between consecutive vertex Y values of the shape, at height z, facing up or down. */
static void add_cap(Mesh *m, const Shape *s, double z, bool up)
{
    int nv = 0;
    for (int r = 0; r < s->count; r++) nv += s->items[r].n;
    if (nv == 0) return;
    double *ys = malloc((size_t)nv * sizeof *ys), *xs = malloc((size_t)nv * 3 * sizeof *xs);
    if (!ys || !xs) abort();
    int k = 0;
    for (int r = 0; r < s->count; r++)
        for (int i = 0; i < s->items[r].n; i++) ys[k++] = s->items[r].xy[2 * i + 1];
    qsort(ys, (size_t)nv, sizeof *ys, cmp_double);
    for (int j = 0; j + 1 < nv; j++) {
        double y0 = ys[j], y1 = ys[j + 1], ym = (y0 + y1) / 2;
        if (y1 - y0 < 1e-12) continue;
        int n = 0;            /* xs: triples (x at ym, x at y0, x at y1) of the edges crossing the slab */
        for (int r = 0; r < s->count; r++) {
            const Ring *ring = &s->items[r];
            for (int i = 0; i < ring->n; i++) {
                const double *a = &ring->xy[2 * i], *b = &ring->xy[2 * ((i + 1) % ring->n)];
                if ((a[1] <= ym) == (b[1] <= ym)) continue;
                double t[3] = { ym, y0, y1 };
                for (int q = 0; q < 3; q++) xs[3 * n + q] = a[0] + (t[q] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
                n++;
            }
        }
        qsort(xs, (size_t)n, 3 * sizeof *xs, cmp_double);
        for (int e = 0; e + 1 < n; e += 2) {
            const double *l = &xs[3 * e], *rr = &xs[3 * (e + 1)];
            int p0 = add_vertex(m, l[1], y0, z), p1 = add_vertex(m, rr[1], y0, z);
            int p2 = add_vertex(m, rr[2], y1, z), p3 = add_vertex(m, l[2], y1, z);
            if (up) { add_triangle(m, p0, p1, p2); add_triangle(m, p0, p2, p3); }
            else { add_triangle(m, p0, p2, p1); add_triangle(m, p0, p3, p2); }
        }
    }
    free(ys);
    free(xs);
}

void shape_add_caps(Mesh *m)
{
    for (int i = 0; i < m->nt; i++) {     /* already has a face that is not a wall: leave it alone */
        const double *a = m->v[m->t[i][0]], *b = m->v[m->t[i][1]], *c = m->v[m->t[i][2]];
        if (fabs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) > 1e-12) return;
    }
    double lo[3], hi[3];
    mesh_bounds(m, lo, hi);
    double eps = 1e-6;
    for (int side = 0; side < 2; side++) {
        double z = side ? hi[2] - eps : lo[2] + eps;
        SegList segs;
        Shape s;
        mesh_section(m, z, &segs);
        shape_from_segments(&segs, &s);
        add_cap(m, &s, side ? hi[2] : lo[2], side == 1);
        shape_free(&s);
        seglist_free(&segs);
    }
}

bool layers_build_one(const Mesh *stock, const Mesh *target, const Config *cfg, Layers *out, Error *err)
{
    MeshList s = { (Mesh *)stock, 1, 1 }, t = { (Mesh *)target, 1, 1 };
    return layers_build(&s, &t, cfg, out, NULL, err);
}

static void reverse_loop(Loop *l)
{
    for (int a = 0, b = l->n - 1; a < b; a++, b--)
        for (int k = 0; k < 2; k++) { double t = l->xy[2 * a + k]; l->xy[2 * a + k] = l->xy[2 * b + k]; l->xy[2 * b + k] = t; }
}

Mesh plate(void) { return shape_plate(60, 30, 3, NULL, 0, 0); }

Mesh plate_with_hole(double x, double y, double d, int segs)
{
    double hole[1][3] = { { x, y, d } };
    return shape_plate(60, 30, 3, hole, 1, segs);
}

void add_rect_hole(Mesh *m, double x0, double y0, double x1, double y1, double z0, double z1)
{
    Loop l = loop_rect(x0, y0, x1, y1);
    reverse_loop(&l);
    shape_add_walls(m, l, z0, z1);
    loop_free(&l);
}

void add_circle_hole(Mesh *m, double x, double y, double d, double z0, double z1)
{
    Loop l = loop_circle(x, y, d, 64);
    reverse_loop(&l);
    shape_add_walls(m, l, z0, z1);
    loop_free(&l);
}
