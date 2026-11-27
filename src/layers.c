#include "layers.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NZ_EPS 1e-3
#define SLIVER 1e-3               /* height / longest edge below which a triangle is a sliver */
#define IGNORED_AREA 1e-3         /* mm2 of dropped difference worth a warning */
#define SAME_PLACE 0.01           /* mm: ignored pieces of two layers this close are one */

typedef struct { double *items; int count, cap; } DoubleList;

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

/* Every triangle must be vertical or horizontal. Slivers (height below SLIVER of their longest edge,
   such as a degenerate triangle whose vertices float rounding moved off a line) are ignored: their
   normal is noise. */
static bool check_25d_body(const Mesh *m, const char *role, Error *err)
{
    for (int i = 0; i < m->nt; i++) {
        const double *a = m->v[m->t[i][0]], *b = m->v[m->t[i][1]], *c = m->v[m->t[i][2]];
        double u[3] = { b[0] - a[0], b[1] - a[1], b[2] - a[2] };
        double w[3] = { c[0] - a[0], c[1] - a[1], c[2] - a[2] };
        double n[3] = { u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0] };
        double len = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        double e2 = fmax(u[0] * u[0] + u[1] * u[1] + u[2] * u[2],
                         fmax(w[0] * w[0] + w[1] * w[1] + w[2] * w[2],
                              (c[0] - b[0]) * (c[0] - b[0]) + (c[1] - b[1]) * (c[1] - b[1]) + (c[2] - b[2]) * (c[2] - b[2])));
        if (len <= SLIVER * e2) continue;          /* len / longest edge is the height */
        double nz = fabs(n[2]) / len;
        if (nz < NZ_EPS || nz > 1 - NZ_EPS) continue;
        return fail(err, "%s is not 2.5D: sloped face near (%.3f, %.3f)", role,
                    (a[0] + b[0] + c[0]) / 3, (a[1] + b[1] + c[1]) / 3);
    }
    return true;
}

static bool check_25d(const MeshList *bodies, const char *role, Error *err)
{
    for (int b = 0; b < bodies->count; b++)
        if (!check_25d_body(&bodies->items[b], role, err)) return false;
    return true;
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
   merged within tol. */
static bool collect_levels(const MeshList *stock, const MeshList *target, double tol, DoubleList *levels, Error *err)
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

/* Warns when opening `raw` into `kept` dropped real area: the part of raw farther than r from kept
   (the corners that opening rounds stay within r of kept and are not counted). One warning per
   separate piece, at that piece's own position; a piece already reported at the same place by
   another layer is not repeated. Pieces too small to report one by one are reported together when
   they add up. */
static void report_ignored(const Shape *raw, const Shape *kept, double r, double tol, double z_bottom,
                           Layers *layers, IssueList *issues)
{
    Shape grown, lost;
    shape_offset(kept, r, &grown);
    shape_difference(raw, &grown, &lost);
    if (shape_area(&lost) > IGNORED_AREA) {
        ShapeList pieces = { 0 };
        shape_split(&lost, &pieces);
        /* pieces.count stands for the pieces too small to report alone, taken together */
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
            int issue = -1;
            for (int i = 0; i < issues->count && issue < 0; i++) {
                const Issue *o = &issues->items[i];
                if (strcmp(o->code, "ignored_difference") == 0 && o->has_location
                    && hypot(o->x - c[0], o->y - c[1]) < SAME_PLACE)
                    issue = i;
            }
            if (issue < 0) {
                issue = issues->count;
                issue_add(issues, SEV_WARNING, "ignored_difference", c,
                          "difference thinner than %g mm ignored near (%.3f, %.3f) (%.3g mm2)", tol,
                          print_mm(c[0]), print_mm(c[1]), area);
            }
            layers->ignored = realloc(layers->ignored, (size_t)(layers->ignored_count + 1) * sizeof *layers->ignored);
            if (!layers->ignored) abort();
            IgnoredPiece *ip = &layers->ignored[layers->ignored_count++];
            shape_copy(piece, &ip->region);
            ip->z_bottom = z_bottom;
            ip->issue = issue;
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
        shape_free(&l->items[i].keepout);
    }
    for (int i = 0; i < l->ignored_count; i++) shape_free(&l->ignored[i].region);
    free(l->ignored);
    free(l->items);
    memset(l, 0, sizeof *l);
}

bool layers_build(const MeshList *stock, const MeshList *target, const Config *cfg, Layers *out,
                  IssueList *issues, Error *err)
{
    memset(out, 0, sizeof *out);
    double tol = cfg->tolerance;
    double r = tol / 2;           /* opening radius: drops differences thinner than tol */
    if (!check_25d(stock, "stock", err) || !check_25d(target, "target", err)) return false;
    int stock_triangles = 0;
    for (int b = 0; b < stock->count; b++) stock_triangles += stock->items[b].nt;
    if (stock_triangles == 0) return fail(err, "stock section is not closed near (0.000, 0.000)");
    if (!check_z_extent(stock, target, tol, err)) return false;

    DoubleList levels = { 0 };
    bool ok = collect_levels(stock, target, tol, &levels, err);
    if (ok) {
        int n = levels.count - 1;
        if (n < 1) { free(levels.items); return fail(err, "stock has no height"); }
        out->items = calloc((size_t)n, sizeof *out->items);
        if (!out->items) abort();
        out->count = n;
        out->stock_top = levels.items[n];
        out->stock_bottom = levels.items[0];
        for (int i = 0; i < n; i++) {
            Layer *L = &out->items[i];
            L->z_top = levels.items[n - i];
            L->z_bottom = levels.items[n - i - 1];
        }
    }
    for (int i = 0; ok && i < out->count; i++) {
        Layer *L = &out->items[i];
        double mid = (L->z_top + L->z_bottom) / 2;
        ok = section_at(stock, "stock", mid, &L->stock, err) && section_at(target, "target", mid, &L->target, err);
    }
    double x = 0, y = 0;
    for (int i = 0; ok && i < out->count; i++) {
        ok = difference_is_empty(&out->items[i].target, &out->items[i].stock, r, &x, &y);
        if (!ok) fail(err, "target has material outside the stock near (%.3f, %.3f)", x, y);
    }
    for (int i = 0; ok && i + 1 < out->count; i++) {
        const Layer *up = &out->items[i], *down = &out->items[i + 1];
        ok = difference_is_empty(&up->stock, &down->stock, r, &x, &y);
        if (!ok) fail(err, "undercut: stock is not reachable from above near (%.3f, %.3f)", x, y);
        else {
            ok = difference_is_empty(&up->target, &down->target, r, &x, &y);
            if (!ok) fail(err, "undercut: target is not reachable from above near (%.3f, %.3f)", x, y);
        }
    }
    for (int i = 0; ok && i < out->count; i++) {
        Layer *L = &out->items[i];
        Shape d;
        shape_difference(&L->stock, &L->target, &d);
        shape_open(&d, r, &L->removal);
        if (issues) report_ignored(&d, &L->removal, r, tol, L->z_bottom, out, issues);
        shape_free(&d);
        if (i == 0) shape_copy(&L->target, &L->keepout);
        else shape_union(&out->items[i - 1].keepout, &L->target, &L->keepout);
    }
    free(levels.items);
    if (!ok) layers_free(out);
    return ok;
}
