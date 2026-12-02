#include "layers.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NZ_EPS 1e-3
#define SLIVER 1e-3               /* height / longest edge below which a triangle is a sliver */
#define IGNORED_AREA 1e-3         /* mm2 of dropped difference worth a warning */
#define SAME_PLACE 0.01           /* mm: ignored pieces of two layers this close are one */

/* A face this close to vertical (as the Z part of its unit normal: about 0.6 degrees) is a wall:
   walls that end on a sloped face are tessellated a hair off vertical. */
#define NZ_TARGET_WALL 1e-2

typedef enum { FACE_SLIVER, FACE_FLAT, FACE_WALL, FACE_UP, FACE_DOWN } FaceKind;

/* Slivers (height below SLIVER of their longest edge, such as a degenerate triangle whose vertices
   float rounding moved off a line) have noise for a normal. A face within NZ_TARGET_WALL of vertical
   is a wall. In the stock everything else that is not horizontal within NZ_EPS is sloped. In the
   target an almost horizontal face that looks up is flat only while its own height
   stays within the finishing precision: beyond that it is a shallow ramp. n_out (when not NULL) gets
   the normal. */
static FaceKind face_kind(const double *a, const double *b, const double *c, bool target, double n_out[3])
{
    double u[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
    double w[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
    double n[3] = { u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0] };
    double len = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    double e2 = fmax(u[0] * u[0] + u[1] * u[1] + u[2] * u[2],
                     fmax(w[0] * w[0] + w[1] * w[1] + w[2] * w[2],
                          (c[0] - b[0]) * (c[0] - b[0]) + (c[1] - b[1]) * (c[1] - b[1]) + (c[2] - b[2]) * (c[2] - b[2])));
    if (n_out) { n_out[0] = n[0]; n_out[1] = n[1]; n_out[2] = n[2]; }
    if (len <= SLIVER * e2) return FACE_SLIVER;          /* len / longest edge is the height */
    double nz = fabs(n[2]) / len;
    if (nz < NZ_TARGET_WALL) return FACE_WALL;
    if (nz > 1 - NZ_EPS) {
        double lo = fmin(a[2], fmin(b[2], c[2])), hi = fmax(a[2], fmax(b[2], c[2]));
        if (!target || n[2] < 0 || hi - lo <= FINISH_PRECISION) return FACE_FLAT;
    }
    return n[2] > 0 ? FACE_UP : FACE_DOWN;
}

typedef struct { SlopeTri *items; int count, cap; } TriList;

static void simplify_in_place(Shape *s);

static bool body_section_at(const Mesh *m, const char *role, double z, Shape *out, Error *err);

/* Squared distance from p to the triangle in space (Ericson, Real-Time Collision Detection 5.1.5). */
static double point_tri_dist2(const double p[3], const SlopeTri *t)
{
    const double *a = t->p[0], *b = t->p[1], *c = t->p[2];
    double ab[3], ac[3], ap[3], bp[3], cp[3], q[3];
    for (int k = 0; k < 3; k++) {
        ab[k] = b[k] - a[k]; ac[k] = c[k] - a[k];
        ap[k] = p[k] - a[k]; bp[k] = p[k] - b[k]; cp[k] = p[k] - c[k];
    }
#define DOT(u, v) ((u)[0] * (v)[0] + (u)[1] * (v)[1] + (u)[2] * (v)[2])
    double d1 = DOT(ab, ap), d2 = DOT(ac, ap), d3 = DOT(ab, bp), d4 = DOT(ac, bp), d5 = DOT(ab, cp), d6 = DOT(ac, cp);
    double vc = d1 * d4 - d3 * d2, vb = d5 * d2 - d1 * d6, va = d3 * d6 - d5 * d4;
    double v = 0, w = 0;                                  /* q = a + v ab + w ac */
    if (d1 <= 0 && d2 <= 0) { v = 0; w = 0; }
    else if (d3 >= 0 && d4 <= d3) { v = 1; w = 0; }
    else if (vc <= 0 && d1 >= 0 && d3 <= 0) { v = d1 / (d1 - d3); w = 0; }
    else if (d6 >= 0 && d5 <= d6) { v = 0; w = 1; }
    else if (vb <= 0 && d2 >= 0 && d6 <= 0) { v = 0; w = d2 / (d2 - d6); }
    else if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) { w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); v = 1 - w; }
    else { double den = va + vb + vc; v = vb / den; w = vc / den; }
    for (int k = 0; k < 3; k++) q[k] = a[k] + v * ab[k] + w * ac[k] - p[k];
    return DOT(q, q);
#undef DOT
}

/* True when the triangle a-b-c lies on the faces in `surface`: its corners and its middle are all
   within eps of one of them. A face the target shares with the stock is such a triangle, whatever
   the two tessellations look like. */
static bool lies_on(const TriList *surface, const double *a, const double *b, const double *c, double eps)
{
    double pts[4][3];
    for (int k = 0; k < 3; k++) {
        pts[0][k] = a[k]; pts[1][k] = b[k]; pts[2][k] = c[k];
        pts[3][k] = (a[k] + b[k] + c[k]) / 3;
    }
    for (int i = 0; i < 4; i++) {
        bool found = false;
        for (int s = 0; s < surface->count && !found; s++) {
            const SlopeTri *t = &surface->items[s];
            bool near = true;
            for (int k = 0; k < 3 && near; k++) {
                double lo = fmin(t->p[0][k], fmin(t->p[1][k], t->p[2][k])), hi = fmax(t->p[0][k], fmax(t->p[1][k], t->p[2][k]));
                near = pts[i][k] >= lo - eps && pts[i][k] <= hi + eps;
            }
            found = near && point_tri_dist2(pts[i], t) <= eps * eps;
        }
        if (!found) return false;
    }
    return true;
}

/* Sorts out the faces that are neither horizontal nor vertical.
   Stock: they are collected in `sloped`, whichever way they look (a 3D stock).
   Target: a face lying on the stock's sloped faces (`shared`, within eps) was there before and is
   left alone. Of the others, those that look up are collected in `sloped`; one that looks down
   cannot be reached by the cutter. The walls that are not quite vertical are collected in `leaning`,
   and the Z of the horizontal faces in `flat_z`. */
static bool check_faces(const MeshList *bodies, bool target, const TriList *shared, double eps, TriList *sloped,
                        TriList *leaning, DoubleList *flat_z, Error *err)
{
    for (int k = 0; k < bodies->count; k++) {
        const Mesh *m = &bodies->items[k];
        for (int i = 0; i < m->nt; i++) {
            const double *a = m->v[m->t[i][0]], *b = m->v[m->t[i][1]], *c = m->v[m->t[i][2]];
            double n[3];
            FaceKind kind = face_kind(a, b, c, target, n);
            if (kind == FACE_FLAT && target) {
                LIST_PUSH(flat_z, a[2]);
                LIST_PUSH(flat_z, b[2]);
                LIST_PUSH(flat_z, c[2]);
            }
            if (kind == FACE_FLAT && !target) {
                /* An almost flat stock face that is not quite level: the target's copy of it may count
                   as a shallow ramp, and must then be found among the stock's faces. Marked with body
                   -1: it does not make the stock 3D. */
                double lo = fmin(a[2], fmin(b[2], c[2])), hi = fmax(a[2], fmax(b[2], c[2]));
                if (hi - lo > FINISH_PRECISION && n[2] != 0) {
                    SlopeTri t = { { { 0 } }, -n[0] / n[2], -n[1] / n[2], -1 };
                    memcpy(t.p[0], a, sizeof t.p[0]);
                    memcpy(t.p[1], b, sizeof t.p[1]);
                    memcpy(t.p[2], c, sizeof t.p[2]);
                    LIST_PUSH(sloped, t);
                }
            }
            bool tilted = kind == FACE_UP || kind == FACE_DOWN
                       || (kind == FACE_WALL && fabs(n[2]) >= NZ_EPS * sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]));
            if (kind == FACE_WALL && !target && tilted) {
                /* a stock wall a hair off vertical: the target's copy of it must be found here too.
                   Body -1: it does not make the stock 3D. */
                SlopeTri t = { { { 0 } }, 0, 0, -1 };
                memcpy(t.p[0], a, sizeof t.p[0]);
                memcpy(t.p[1], b, sizeof t.p[1]);
                memcpy(t.p[2], c, sizeof t.p[2]);
                LIST_PUSH(sloped, t);
            }
            if (target && tilted && shared->count && lies_on(shared, a, b, c, eps)) continue;
            if (kind == FACE_WALL && target && tilted) {
                SlopeTri t = { { { 0 } }, 0, 0, k };
                memcpy(t.p[0], a, sizeof t.p[0]);
                memcpy(t.p[1], b, sizeof t.p[1]);
                memcpy(t.p[2], c, sizeof t.p[2]);
                LIST_PUSH(leaning, t);
            }
            if (kind != FACE_UP && kind != FACE_DOWN) continue;
            double x = (a[0] + b[0] + c[0]) / 3, y = (a[1] + b[1] + c[1]) / 3;
            if (target && kind == FACE_DOWN)
                return fail(err, "undercut: a sloped target face looks down near (%.3f, %.3f)", x, y);
            SlopeTri t;
            memcpy(t.p[0], a, sizeof t.p[0]);
            memcpy(t.p[1], b, sizeof t.p[1]);
            memcpy(t.p[2], c, sizeof t.p[2]);
            t.body = k;
            t.gx = -n[0] / n[2];
            t.gy = -n[1] / n[2];
            LIST_PUSH(sloped, t);
        }
    }
    return true;
}

/* ---- sloped surfaces ---- */

#define TRI_EPS 1e-6              /* mm: a point this far outside a triangle's edge is still on it */

static bool tri_contains(const SlopeTri *t, double x, double y, double eps)
{
    for (int k = 0; k < 3; k++) {
        const double *a = t->p[k], *b = t->p[(k + 1) % 3];
        double ex = b[0] - a[0], ey = b[1] - a[1], len = hypot(ex, ey);
        if (len > 0 && (ex * (y - a[1]) - ey * (x - a[0])) / len < -eps) return false;
    }
    return true;
}

static double tri_z(const SlopeTri *t, double x, double y)
{
    return t->p[0][2] + t->gx * (x - t->p[0][0]) + t->gy * (y - t->p[0][1]);
}

bool surface_height_at(const SlopeSurface *s, double x, double y, double *z)
{
    bool found = false;
    for (int i = 0; i < s->count; i++) {
        const SlopeTri *t = &s->tri[i];
        if (!tri_contains(t, x, y, TRI_EPS)) continue;
        double h = tri_z(t, x, y);
        if (!found || h > *z) *z = h;
        found = true;
    }
    return found;
}

/* Over the part of a triangle under the disc, its plane is highest at a triangle vertex, where the
   circle crosses an edge, or at the disc's own highest point. */
double surface_tool_height(const SlopeSurface *s, double cx, double cy, double r)
{
    double best = -INFINITY, r2 = r * r;
    for (int i = 0; i < s->count; i++) {
        const SlopeTri *t = &s->tri[i];
        double lo[2] = { INFINITY, INFINITY }, hi[2] = { -INFINITY, -INFINITY };
        for (int k = 0; k < 3; k++) {
            lo[0] = fmin(lo[0], t->p[k][0]); hi[0] = fmax(hi[0], t->p[k][0]);
            lo[1] = fmin(lo[1], t->p[k][1]); hi[1] = fmax(hi[1], t->p[k][1]);
        }
        if (cx + r < lo[0] || cx - r > hi[0] || cy + r < lo[1] || cy - r > hi[1]) continue;
        for (int k = 0; k < 3; k++) {
            const double *a = t->p[k], *b = t->p[(k + 1) % 3];
            double fx = a[0] - cx, fy = a[1] - cy;
            if (fx * fx + fy * fy <= r2 && a[2] > best) best = a[2];
            double dx = b[0] - a[0], dy = b[1] - a[1];
            double A = dx * dx + dy * dy, B = 2 * (fx * dx + fy * dy), C = fx * fx + fy * fy - r2;
            double disc = B * B - 4 * A * C;
            if (A <= 0 || disc < 0) continue;
            double q = sqrt(disc);
            for (int root = 0; root < 2; root++) {
                double u = (root ? -B + q : -B - q) / (2 * A);
                if (u < 0 || u > 1) continue;
                double z = a[2] + u * (b[2] - a[2]);
                if (z > best) best = z;
            }
        }
        double g = hypot(t->gx, t->gy);
        if (g > 0) {
            double x = cx + r * t->gx / g, y = cy + r * t->gy / g;
            if (tri_contains(t, x, y, TRI_EPS)) {
                double z = tri_z(t, x, y);
                if (z > best) best = z;
            }
        }
    }
    return best;
}

static void surface_free(SlopeSurface *s)
{
    free(s->tri);
    shape_free(&s->region);
    memset(s, 0, sizeof *s);
}

/* The XY projection of the triangles whose Z range holds z (all of them when z is NAN). */
static void project_triangles(const TriList *tris, double z, Shape *out)
{
    Mesh m;
    memset(&m, 0, sizeof m);
    memset(out, 0, sizeof *out);
    m.v = malloc((size_t)(tris->count ? tris->count : 1) * 3 * sizeof *m.v);
    m.t = malloc((size_t)(tris->count ? tris->count : 1) * sizeof *m.t);
    if (!m.v || !m.t) abort();
    for (int i = 0; i < tris->count; i++) {
        const SlopeTri *t = &tris->items[i];
        double lo = fmin(t->p[0][2], fmin(t->p[1][2], t->p[2][2])), hi = fmax(t->p[0][2], fmax(t->p[1][2], t->p[2][2]));
        if (!isnan(z) && (z < lo || z > hi)) continue;
        for (int k = 0; k < 3; k++) {
            memcpy(m.v[m.nv + k], t->p[k], sizeof m.v[0]);
            m.t[m.nt][k] = m.nv + k;
        }
        m.nv += 3;
        m.nt++;
    }
    if (m.nt) shape_from_triangles_xy(&m, out);
    mesh_free(&m);
}

/* Groups the sloped triangles into surfaces, one per connected piece of their XY projection. */
static void build_surfaces(const TriList *sloped, Layers *out)
{
    if (sloped->count == 0) return;
    Shape all;
    ShapeList pieces;
    project_triangles(sloped, NAN, &all);
    shape_split(&all, &pieces);
    shape_free(&all);
    if (pieces.count == 0) { shapelist_free(&pieces); return; }

    SlopeSurface *sf = calloc((size_t)pieces.count, sizeof *sf);
    if (!sf) abort();
    for (int i = 0; i < sloped->count; i++) {
        const SlopeTri *t = &sloped->items[i];
        double x = (t->p[0][0] + t->p[1][0] + t->p[2][0]) / 3, y = (t->p[0][1] + t->p[1][1] + t->p[2][1]) / 3;
        int home = 0;
        double best = INFINITY;
        for (int k = 0; k < pieces.count && best > 0; k++) {
            double d = shape_contains(&pieces.items[k], x, y) ? 0 : shape_boundary_distance(&pieces.items[k], x, y);
            if (d < best) { best = d; home = k; }
        }
        SlopeSurface *s = &sf[home];
        s->tri = realloc(s->tri, (size_t)(s->count + 1) * sizeof *s->tri);
        if (!s->tri) abort();
        s->tri[s->count++] = *t;
    }
    int n = 0;
    for (int k = 0; k < pieces.count; k++) {
        SlopeSurface *s = &sf[k];
        if (s->count == 0) continue;
        s->region = pieces.items[k];
        memset(&pieces.items[k], 0, sizeof pieces.items[k]);     /* ownership moved */
        s->z_min = INFINITY; s->z_max = -INFINITY;
        for (int i = 0; i < s->count; i++)
            for (int v = 0; v < 3; v++) {
                s->z_min = fmin(s->z_min, s->tri[i].p[v][2]);
                s->z_max = fmax(s->z_max, s->tri[i].p[v][2]);
            }
        sf[n++] = *s;
    }
    shapelist_free(&pieces);
    out->surfaces = sf;
    out->surface_count = n;
}

/* The part of the triangle where its plane is below z, as a fan of flat triangles appended to m. */
static void add_part_below(Mesh *m, const SlopeTri *t, double z)
{
    double poly[4][2];
    int n = 0;
    for (int k = 0; k < 3; k++) {
        const double *a = t->p[k], *b = t->p[(k + 1) % 3];
        bool in_a = a[2] < z, in_b = b[2] < z;
        if (in_a) { poly[n][0] = a[0]; poly[n][1] = a[1]; n++; }
        if (in_a != in_b) {
            double u = (z - a[2]) / (b[2] - a[2]);
            poly[n][0] = a[0] + u * (b[0] - a[0]);
            poly[n][1] = a[1] + u * (b[1] - a[1]);
            n++;
        }
    }
    for (int k = 1; k + 1 < n; k++) {
        m->v = realloc(m->v, (size_t)(m->nv + 3) * sizeof *m->v);
        m->t = realloc(m->t, (size_t)(m->nt + 1) * sizeof *m->t);
        if (!m->v || !m->t) abort();
        int idx[3] = { 0, k, k + 1 };
        for (int j = 0; j < 3; j++) {
            m->v[m->nv + j][0] = poly[idx[j]][0];
            m->v[m->nv + j][1] = poly[idx[j]][1];
            m->v[m->nv + j][2] = 0;
            m->t[m->nt][j] = m->nv + j;
        }
        m->nv += 3;
        m->nt++;
    }
}

/* The flat fan of the parts of the surface's triangles of one body that lie below z. */
static void parts_below(const SlopeSurface *sf, int body, double z, Shape *out)
{
    Mesh m;
    memset(&m, 0, sizeof m);
    memset(out, 0, sizeof *out);
    for (int t = 0; t < sf->count; t++)
        if (sf->tri[t].body == body) add_part_below(&m, &sf->tri[t], z);
    if (m.nt) shape_from_triangles_xy(&m, out);
    mesh_free(&m);
}

/* Looks for target material above each sloped surface, layer by layer.
   - Material of the face's own body above it is an overhang: an error, as it is without a slope.
     (Only an overhang that some Z level separates from the face is seen.)
   - Material of another body standing on it means the face is inside the part there, not its top:
     that place is taken out of the surface's region. A layer's material reaches the layer's top, so
     the face counts as covered wherever it lies below that.
   Surfaces left without a region are dropped. */
static bool uncover_surfaces(Layers *l, const MeshList *target, double tol, Error *err)
{
    int n = 0;
    bool ok = true;
    for (int k = 0; k < l->surface_count; k++) {
        SlopeSurface *sf = &l->surfaces[k];
        Shape buried = { 0 };
        for (int b = 0; ok && b < target->count; b++) {
            bool mine = false;
            for (int t = 0; t < sf->count && !mine; t++) mine = sf->tri[t].body == b;
            if (!mine) continue;
            for (int i = 0; ok && i < l->count; i++) {
                const Layer *L = &l->items[i];
                double mid = (L->z_top + L->z_bottom) / 2;
                if (L->z_top - tol <= sf->z_min) continue;
                Shape below, sec, over, solid;
                parts_below(sf, b, mid - tol, &below);
                if (!shape_is_empty(&below)) {
                    ok = body_section_at(&target->items[b], "target", mid, &sec, err);
                    if (ok) {
                        shape_intersection(&below, &sec, &over);
                        shape_open(&over, tol / 2, &solid);
                        if (!shape_is_empty(&solid)) {
                            double c[2];
                            shape_centroid(&solid, c);
                            ok = fail(err, "undercut: target is not reachable from above near (%.3f, %.3f)", c[0], c[1]);
                        }
                        shape_free(&sec); shape_free(&over); shape_free(&solid);
                    }
                }
                shape_free(&below);
                if (!ok || target->count < 2) continue;
                parts_below(sf, b, L->z_top - tol, &below);
                for (int c = 0; ok && c < target->count && !shape_is_empty(&below); c++) {
                    if (c == b) continue;
                    ok = body_section_at(&target->items[c], "target", mid, &sec, err);
                    if (!ok) break;
                    Shape u;
                    shape_intersection(&below, &sec, &over);
                    shape_union(&buried, &over, &u);
                    shape_free(&sec); shape_free(&over); shape_free(&buried);
                    buried = u;
                }
                shape_free(&below);
            }
        }
        Shape solid;
        shape_open(&buried, tol / 2, &solid);         /* where two outlines meet they differ by a hair */
        shape_free(&buried);
        if (ok && !shape_is_empty(&solid)) {
            Shape rest;
            shape_difference(&sf->region, &solid, &rest);
            shape_free(&sf->region);
            sf->region = rest;
        }
        shape_free(&solid);
        if (ok && shape_area(&sf->region) <= 1e-6) { surface_free(sf); continue; }
        l->surfaces[n++] = *sf;
    }
    l->surface_count = n;
    return ok;
}

/* True when the point lies on one of the sloped surfaces. */
static bool on_surface(const Layers *l, const double *v)
{
    for (int k = 0; k < l->surface_count; k++) {
        const SlopeSurface *s = &l->surfaces[k];
        if (v[2] < s->z_min - 1e-5 || v[2] > s->z_max + 1e-5) continue;
        for (int i = 0; i < s->count; i++) {
            const SlopeTri *t = &s->tri[i];
            if (!tri_contains(t, v[0], v[1], TRI_EPS)) continue;
            if (fabs(tri_z(t, v[0], v[1]) - v[2]) <= 1e-5 * (1 + hypot(t->gx, t->gy))) return true;
        }
    }
    return false;
}

/* An endpoint that no other segment shares, for the error message; falls back to the first segment. */
static void open_chain_location(const SegList *segs, double *x, double *y)
{
    const double eps = 1e-5;
    *x = segs->count ? segs->items[0].ax : 0;
    *y = segs->count ? segs->items[0].ay : 0;
    for (int i = 0; i < segs->count; i++) {
        for (int end = 0; end < 2; end++) {
            double px = end ? segs->items[i].bx : segs->items[i].ax;
            double py = end ? segs->items[i].by : segs->items[i].ay;
            bool shared = false;
            for (int j = 0; j < segs->count && !shared; j++) {
                if (j == i) continue;
                const Seg2 *s = &segs->items[j];
                shared = (fabs(s->ax - px) < eps && fabs(s->ay - py) < eps) ||
                         (fabs(s->bx - px) < eps && fabs(s->by - py) < eps);
            }
            if (!shared) { *x = px; *y = py; return; }
        }
    }
}

/* One body's section, filled even-odd: a body's own loops nest (holes inside outlines). */
static bool body_section_at(const Mesh *m, const char *role, double z, Shape *out, Error *err)
{
    SegList segs;
    mesh_section(m, z, &segs);
    bool closed = shape_from_segments(&segs, out);
    if (!closed) {
        double x, y;
        open_chain_location(&segs, &x, &y);
        shape_free(out);
        memset(out, 0, sizeof *out);
        seglist_free(&segs);
        return fail(err, "%s section is not closed near (%.3f, %.3f)", role, x, y);
    }
    seglist_free(&segs);
    return true;
}

/* The union of the sections of every body of a role: bodies may overlap. */
static bool section_at(const MeshList *bodies, const char *role, double z, Shape *out, Error *err)
{
    memset(out, 0, sizeof *out);
    for (int b = 0; b < bodies->count; b++) {
        Shape one, u;
        if (!body_section_at(&bodies->items[b], role, z, &one, err)) {
            shape_free(out);
            memset(out, 0, sizeof *out);
            return false;
        }
        if (b == 0) { *out = one; continue; }
        shape_union(out, &one, &u);
        shape_free(out);
        shape_free(&one);
        *out = u;
    }
    return true;
}

/* A layer's section of a role. Between two levels no face has a vertex, so the outline of a 2.5D
   body does not change and the middle stands for the whole layer. A 3D body's outline slides along
   its sloped faces: its layer is everywhere the body is at the top, the middle or the bottom of the
   layer. That is the widest it gets in between, which is what the tool must keep off and what the
   height maps must hold. */
static bool layer_section(const MeshList *bodies, const char *role, const Layer *L, bool solid, Shape *out, Error *err)
{
    double mid = (L->z_top + L->z_bottom) / 2;
    if (!solid) return section_at(bodies, role, mid, out, err);
    double d = fmin(1e-4, (L->z_top - L->z_bottom) / 4);
    double zs[3] = { mid, L->z_top - d, L->z_bottom + d };
    memset(out, 0, sizeof *out);
    for (int k = 0; k < 3; k++) {
        Shape one, u;
        if (!section_at(bodies, role, zs[k], &one, err)) {
            shape_free(out);
            memset(out, 0, sizeof *out);
            return false;
        }
        shape_union(out, &one, &u);
        shape_free(out);
        shape_free(&one);
        *out = u;
    }
    return true;
}

/* The target must lie within the stock's Z range: material above or below it cannot be made, and a
   target that does not reach the stock bottom would have to float above the bed. A target whose top
   is lower than the stock's is the stock faced down. */
static bool check_z_extent(const MeshList *stock, const MeshList *target, double tol, Error *err)
{
    double slo[3], shi[3], tlo[3], thi[3];
    meshlist_bounds(stock, slo, shi);
    meshlist_bounds(target, tlo, thi);
    if (thi[2] > shi[2] + tol)
        return fail(err, "target has material above the stock (target z max %.3f, stock z max %.3f)",
                    print_mm(thi[2]), print_mm(shi[2]));
    if (tlo[2] < slo[2] - tol)
        return fail(err, "target has material below the stock (target z min %.3f, stock z min %.3f)",
                    print_mm(tlo[2]), print_mm(slo[2]));
    if (tlo[2] > slo[2] + tol)
        return fail(err, "target does not reach the bottom of the stock (target z min %.3f, stock z min %.3f)",
                    print_mm(tlo[2]), print_mm(slo[2]));
    return true;
}

/* Layer boundaries, ascending: the stock's Z range plus every interior vertex Z of both meshes,
   merged within tol. Target vertices lying on a sloped surface do not count (they would slice the
   slope into steps), unless they belong to a horizontal face: a floor that only sloped faces
   surround is still a level. The top of each surface counts, since the 2.5D features above it end
   there. */
static bool collect_levels(const MeshList *stock, const MeshList *target, const Layers *surfaces,
                           const DoubleList *flat_z, double tol, DoubleList *levels, Error *err)
{
    double smin[3], smax[3];
    meshlist_bounds(stock, smin, smax);
    if (smax[2] - smin[2] <= tol) return fail(err, "stock has no height");
    DoubleList all = { 0 };
    const MeshList *ms[2] = { stock, target };
    for (int k = 0; k < 2; k++)
        for (int b = 0; b < ms[k]->count; b++)
            for (int i = 0; i < ms[k]->items[b].nv; i++) {
                double z = ms[k]->items[b].v[i][2];
                if (!(z > smin[2] + tol && z < smax[2] - tol)) continue;
                if (k == 1 && on_surface(surfaces, ms[k]->items[b].v[i])) continue;
                LIST_PUSH(&all, z);
            }
    for (int k = 0; k < surfaces->surface_count; k++) {
        double z = surfaces->surfaces[k].z_max;
        if (z > smin[2] + tol && z < smax[2] - tol) LIST_PUSH(&all, z);
    }
    for (int k = 0; k < flat_z->count; k++) {
        double z = flat_z->items[k];
        if (z > smin[2] + tol && z < smax[2] - tol) LIST_PUSH(&all, z);
    }
    if (all.count) qsort(all.items, (size_t)all.count, sizeof *all.items, cmp_double);
    LIST_PUSH(levels, smin[2]);
    for (int i = 0; i < all.count; i++)
        if (all.items[i] - levels->items[levels->count - 1] > tol) LIST_PUSH(levels, all.items[i]);
    /* An interior level within tol of the top would leave a sliver layer. */
    while (levels->count > 1 && smax[2] - levels->items[levels->count - 1] <= tol) levels->count--;
    LIST_PUSH(levels, smax[2]);
    free(all.items);
    return true;
}

static void shape_location(const Shape *s, double *x, double *y)
{
    double c[2];
    shape_centroid(s, c);
    *x = c[0]; *y = c[1];
}

/* True when `a - b`, opened by r, is empty; otherwise false with a point of it in (x, y). */
static bool difference_is_empty(const Shape *a, const Shape *b, double r, double *x, double *y)
{
    Shape d, o;
    shape_difference(a, b, &d);
    shape_open(&d, r, &o);
    shape_free(&d);
    bool empty = shape_is_empty(&o);
    if (!empty) shape_location(&o, x, y);
    shape_free(&o);
    return empty;
}

/* Records what opening `raw` into `kept` dropped for real: the part of raw farther than r from kept
   (the corners that opening rounds stay within r of kept and are not counted). One piece per separate
   bit; a piece at the place of one already recorded by another layer joins its group. Pieces too small
   to stand alone are recorded together when they add up. */
static void record_ignored(const Shape *raw, const Shape *kept, double r, double z_bottom, Layers *layers)
{
    Shape grown, all, lost;
    shape_offset(kept, r, &grown);
    shape_difference(raw, &grown, &all);
    /* A film thinner than the finishing precision is two tessellations of one curve, not a change. */
    shape_open(&all, FINISH_PRECISION / 2, &lost);
    shape_free(&all);
    if (shape_area(&lost) > IGNORED_AREA) {
        ShapeList pieces = { 0 };
        shape_split(&lost, &pieces);
        /* pieces.count stands for the pieces too small to record alone, taken together */
        Shape small = { 0 };
        double small_area = 0, small_c[2] = { 0, 0 };
        for (int p = 0; p <= pieces.count; p++) {
            double area, c[2];
            Shape *piece;
            if (p < pieces.count) {
                piece = &pieces.items[p];
                area = shape_area(piece);
                shape_centroid(piece, c);
                if (area <= IGNORED_AREA) {
                    small_area += area;
                    small_c[0] += area * c[0]; small_c[1] += area * c[1];
                    for (int k = 0; k < piece->count; k++) LIST_PUSH(&small, piece->items[k]);
                    piece->count = 0;         /* its rings now belong to `small` */
                    continue;
                }
            } else {
                if (small_area <= IGNORED_AREA) continue;
                piece = &small;
                area = small_area;
                c[0] = small_c[0] / small_area; c[1] = small_c[1] / small_area;
            }
            /* the group is where its first piece is */
            int group = -1;
            bool *seen = calloc((size_t)layers->ignored_groups + 1, sizeof *seen);
            if (!seen) abort();
            for (int i = 0; i < layers->ignored_count && group < 0; i++) {
                const IgnoredPiece *o = &layers->ignored[i];
                if (seen[o->group]) continue;
                seen[o->group] = true;
                if (hypot(o->x - c[0], o->y - c[1]) < SAME_PLACE) group = o->group;
            }
            free(seen);
            if (group < 0) group = layers->ignored_groups++;
            layers->ignored = realloc(layers->ignored, (size_t)(layers->ignored_count + 1) * sizeof *layers->ignored);
            if (!layers->ignored) abort();
            IgnoredPiece *ip = &layers->ignored[layers->ignored_count++];
            shape_copy(piece, &ip->region);
            ip->z_bottom = z_bottom;
            ip->group = group;
            ip->x = c[0]; ip->y = c[1]; ip->area = area;
        }
        shape_free(&small);
        shapelist_free(&pieces);
    }
    shape_free(&grown);
    shape_free(&lost);
}

void layers_free(Layers *l)
{
    for (int i = 0; i < l->count; i++) {
        shape_free(&l->items[i].stock);
        shape_free(&l->items[i].target);
        shape_free(&l->items[i].removal);
        shape_free(&l->items[i].cut);
        shape_free(&l->items[i].keepout);
    }
    for (int i = 0; i < l->ignored_count; i++) shape_free(&l->ignored[i].region);
    free(l->ignored);
    for (int i = 0; i < l->surface_count; i++) surface_free(&l->surfaces[i]);
    free(l->surfaces);
    shape_free(&l->stock3d.through);
    shape_free(&l->stock3d.footprint);
    free(l->stock3d.ledges);
    free(l->items);
    memset(l, 0, sizeof *l);
}

#define KEEPOUT_EPS 1e-4          /* mm: a 3D stock's keepouts are made on a union simplified, once, by this much */
#define KEEPOUT_BLOCK 8           /* layers between two exact unions of the targets above */
#define OUTLINE_EPS 0.002         /* mm: the outlines of a 3D stock's regions are simplified by this much */

static void simplify_in_place(Shape *s)
{
    Shape t;
    shape_simplify(s, OUTLINE_EPS, &t);
    shape_free(s);
    *s = t;
}

/* The removal of each layer for a 3D stock, from the layers' `cut` and `keepout`.
   A 3D stock has material to cut only at some heights of a cut, so `cut` changes from layer to
   layer although the cut itself does not. What the tool must clear in a layer is every place with
   material to cut in this layer or below. And where the target has nothing at any height (stock3d.through:
   a trim, a hole), the cut goes all the way, so that place is cleared in every layer.
   Material to cut that lies under the target cannot be reached: an undercut.
   The sections of a 3D body at many heights, united, have outlines made of thousands of tiny edges:
   the regions kept for planning (removal, keepout, through, footprint) are simplified. */
static bool removal_of_3d_stock(Layers *l, double r, Error *err)
{
    Shape all = { 0 }, raw;
    for (int i = 0; i < l->count; i++) shape_union_into(&all, &l->items[i].cut);
    /* every stock section is its layer's target and cut, but for films thinner than the tolerance */
    shape_union(&all, &l->items[l->count - 1].keepout, &l->stock3d.footprint);
    shape_difference(&all, &l->items[l->count - 1].keepout, &raw);
    shape_open(&raw, r, &l->stock3d.through);
    shape_free(&raw);
    shape_free(&all);
    simplify_in_place(&l->stock3d.through);
    simplify_in_place(&l->stock3d.footprint);

    /* the keepouts are final here (each was built on the one above it): simplified once, they make
       the test below, and everything after, far cheaper */
    for (int i = 0; i < l->count; i++) simplify_in_place(&l->items[i].keepout);
    Shape below = { 0 };
    bool ok = true;
    for (int i = l->count - 1; ok && i >= 0; i--) {
        Layer *L = &l->items[i];
        shape_union_into(&below, &L->cut);
        shape_union(&below, &l->stock3d.through, &L->removal);
        double x = 0, y = 0;
        Shape under, solid;
        shape_intersection(&below, &L->keepout, &under);
        shape_open(&under, r, &solid);
        if (!shape_is_empty(&solid)) {
            shape_location(&solid, &x, &y);
            ok = fail(err, "undercut: material to cut lies under the part near (%.3f, %.3f)", x, y);
        }
        shape_free(&under);
        shape_free(&solid);
        simplify_in_place(&L->removal);
    }
    shape_free(&below);
    return ok;
}

/* ---- layers_build: its other phases ---- */

/* What the faces of the two meshes gave. */
typedef struct {
    TriList sloped;               /* the target's own sloped faces that look up */
    TriList leaning;              /* the target's walls that are not quite vertical */
    DoubleList flat_z;            /* Z of the target's horizontal faces */
} Faces;

static void faces_free(Faces *f)
{
    free(f->sloped.items);
    free(f->leaning.items);
    free(f->flat_z.items);
    memset(f, 0, sizeof *f);
}

/* Sorts out the faces of both meshes and checks that the bodies can be worked at all: fills `faces`
   and tells whether the stock is a 3D body. */
static bool read_faces(const MeshList *stock, const MeshList *target, double tol, bool *stock_is_3d, Faces *faces,
                       Error *err)
{
    TriList stock_sloped = { 0 };
    bool ok = check_faces(stock, false, NULL, 0, &stock_sloped, NULL, NULL, err)
           && check_faces(target, true, &stock_sloped, 2 * tol, &faces->sloped, &faces->leaning, &faces->flat_z, err);
    *stock_is_3d = false;
    for (int i = 0; i < stock_sloped.count && !*stock_is_3d; i++) *stock_is_3d = stock_sloped.items[i].body >= 0;
    free(stock_sloped.items);
    if (!ok) return false;
    int stock_triangles = 0;
    for (int b = 0; b < stock->count; b++) stock_triangles += stock->items[b].nt;
    if (stock_triangles == 0) return fail(err, "stock section is not closed near (0.000, 0.000)");
    return check_z_extent(stock, target, tol, err);
}

/* The Z levels and the empty layers between them, top to bottom; for a 3D stock also the ledges: the
   target's horizontal faces strictly inside the stock, descending, merged within tol. Sorts
   faces->flat_z. */
static bool make_layers(const MeshList *stock, const MeshList *target, Faces *faces, double tol, Layers *out,
                        Error *err)
{
    DoubleList levels = { 0 };
    if (!collect_levels(stock, target, out, &faces->flat_z, tol, &levels, err)) {
        free(levels.items);
        return false;
    }
    int n = levels.count - 1;     /* at least 1: the stock's bottom and top are always levels */
    if (out->stock_is_3d && faces->flat_z.count) {
        DoubleList z = faces->flat_z;
        qsort(z.items, (size_t)z.count, sizeof *z.items, cmp_double);
        out->stock3d.ledges = malloc((size_t)z.count * sizeof *out->stock3d.ledges);
        if (!out->stock3d.ledges) abort();
        for (int i = z.count - 1; i >= 0; i--) {
            if (z.items[i] >= levels.items[n] - tol || z.items[i] <= levels.items[0] + tol) continue;
            if (out->stock3d.ledge_count && out->stock3d.ledges[out->stock3d.ledge_count - 1] - z.items[i] <= tol) continue;
            out->stock3d.ledges[out->stock3d.ledge_count++] = z.items[i];
        }
    }
    out->items = calloc((size_t)n, sizeof *out->items);
    if (!out->items) abort();
    out->count = n;
    out->stock_top = levels.items[n];
    out->stock_bottom = levels.items[0];
    for (int i = 0; i < n; i++) {
        out->items[i].z_top = levels.items[n - i];
        out->items[i].z_bottom = levels.items[n - i - 1];
    }
    free(levels.items);
    return true;
}

/* Each layer's stock and target sections, as the meshes give them. */
static bool take_sections(const MeshList *stock, const MeshList *target, Layers *out, Error *err)
{
    for (int i = 0; i < out->count; i++) {
        Layer *L = &out->items[i];
        if (!layer_section(stock, "stock", L, out->stock_is_3d, &L->stock, err)
            || !layer_section(target, "target", L, out->stock_is_3d, &L->target, err))
            return false;
    }
    return true;
}

/* Adds to each layer's target what the sections alone do not show as target. */
static void complete_targets(Layers *out, const TriList *leaning, double tol)
{
    for (int i = 0; i < out->count; i++) {
        Layer *L = &out->items[i];
        double mid = (L->z_top + L->z_bottom) / 2;
        /* Under the top of a sloped surface its whole region is target here: what lies between the
           top and the slope is not removed layer by layer. */
        for (int k = 0; k < out->surface_count; k++) {
            const SlopeSurface *sf = &out->surfaces[k];
            if (L->z_top > sf->z_max + tol) continue;
            Shape fill;
            shape_intersection(&sf->region, &L->stock, &fill);
            shape_union_into(&L->target, &fill);
            shape_free(&fill);
        }
        /* A wall that leans is target over its whole footprint, not just up to where this layer's
           section happens to cross it: no film is left to remove between the two. */
        if (leaning->count) {
            Shape foot, fill;
            project_triangles(leaning, mid, &foot);
            shape_intersection(&foot, &L->stock, &fill);
            shape_union_into(&L->target, &fill);
            shape_free(&foot);
            shape_free(&fill);
        }
    }
}

/* The target must be inside the stock in every layer. With a 2.5D stock neither body may have an
   undercut: a layer wider than the one below it. (A 3D stock may; removal_of_3d_stock has its own
   rule.) r is the opening radius that drops what is thinner than the tolerance. */
static bool check_sections(const Layers *layers, double r, Error *err)
{
    double x = 0, y = 0;
    for (int i = 0; i < layers->count; i++)
        if (!difference_is_empty(&layers->items[i].target, &layers->items[i].stock, r, &x, &y))
            return fail(err, "target has material outside the stock near (%.3f, %.3f)", x, y);
    for (int i = 0; !layers->stock_is_3d && i + 1 < layers->count; i++) {
        const Layer *up = &layers->items[i], *down = &layers->items[i + 1];
        if (!difference_is_empty(&up->stock, &down->stock, r, &x, &y))
            return fail(err, "undercut: stock is not reachable from above near (%.3f, %.3f)", x, y);
        if (!difference_is_empty(&up->target, &down->target, r, &x, &y))
            return fail(err, "undercut: target is not reachable from above near (%.3f, %.3f)", x, y);
    }
    return true;
}

/* Each layer's material to cut (stock - target, opened), the differences too thin to cut, and the
   keepout: the target of this layer and of all those above. With a 2.5D stock the removal is the cut. */
static void derive_cuts(Layers *out, double r)
{
    /* 3D stock: the keepout is made in blocks of layers (see below) */
    Shape before = { 0 };         /* the targets of the blocks above, united exactly */
    Shape base = { 0 };           /* `before`, simplified once */
    Shape block = { 0 };          /* the targets of this block down to this layer, united */
    for (int i = 0; i < out->count; i++) {
        Layer *L = &out->items[i];
        Shape d;
        shape_difference(&L->stock, &L->target, &d);
        shape_open(&d, r, &L->cut);
        record_ignored(&d, &L->cut, r, L->z_bottom, out);
        shape_free(&d);
        if (!out->stock_is_3d) {
            if (i == 0) shape_copy(&L->target, &L->keepout);
            else shape_union(&out->items[i - 1].keepout, &L->target, &L->keepout);
            shape_copy(&L->cut, &L->removal);
            continue;
        }
        simplify_in_place(&L->cut);
        /* The outline of a 3D body slides from layer to layer, so the union of the targets above
           gathers the vertices of every one of them: tens of thousands, and a union on that for
           every layer is most of the work. So the exact union grows only once per block of layers,
           and a layer's keepout is that union, simplified once by KEEPOUT_EPS, plus the targets of
           its own block. Simplified once: a simplified shape is never simplified again, so what a
           keepout can be short of the true union stays at about KEEPOUT_EPS however many the layers. */
        shape_union_into(&block, &L->target);
        shape_union(&base, &block, &L->keepout);
        if ((i + 1) % KEEPOUT_BLOCK == 0) {
            shape_union_into(&before, &block);
            shape_free(&block);
            shape_free(&base);
            shape_simplify(&before, KEEPOUT_EPS, &base);
        }
    }
    shape_free(&before);
    shape_free(&base);
    shape_free(&block);
}

bool layers_build(const MeshList *stock, const MeshList *target, const Config *cfg, Layers *out,
                  IssueList *issues, Error *err)
{
    memset(out, 0, sizeof *out);
    double tol = cfg->tolerance;
    double r = tol / 2;           /* opening radius: drops differences thinner than tol */
    Faces faces;
    memset(&faces, 0, sizeof faces);

    bool ok = read_faces(stock, target, tol, &out->stock_is_3d, &faces, err);
    if (ok) {
        build_surfaces(&faces.sloped, out);
        ok = make_layers(stock, target, &faces, tol, out, err)
          && take_sections(stock, target, out, err)
          && uncover_surfaces(out, target, tol, err);
    }
    if (ok) {
        complete_targets(out, &faces.leaning, tol);
        ok = check_sections(out, r, err);
    }
    if (ok) {
        derive_cuts(out, r);
        if (out->stock_is_3d) ok = removal_of_3d_stock(out, r, err);
    }
    if (ok && out->stock_is_3d && out->surface_count && issues)
        issue_add(issues, SEV_WARNING, "slope_on_3d_stock", NULL,
                  "the target has sloped faces of its own on a 3D stock: that has not been tried, check the result in the viewer");
    faces_free(&faces);
    if (!ok) layers_free(out);
    return ok;
}
