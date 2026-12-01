#include "simulate.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define GRID_MARGIN 2.0           /* mm beyond the tool radius around the stock */
#define TOUCH_EPS 1e-3            /* mm: a rapid removing less than this has not touched material */
#define BOTTOM_EPS 1e-3           /* mm: a tip this close to the stock bottom cuts through (gcode has 3 decimals) */
#define MAX_LEFTOVER_WARNINGS 10  /* more collapse into one warning */

/* ---- grid ---- */

double sim_cell(double tool_diameter)
{
    return fmin(0.05, fmax(0.02, tool_diameter / 40));
}

static size_t cell_count(const Grid *g) { return (size_t)g->nx * (size_t)g->ny; }
static double cell_x(const Grid *g, int ix) { return g->x0 + (ix + 0.5) * g->cell; }
static double cell_y(const Grid *g, int iy) { return g->y0 + (iy + 0.5) * g->cell; }

/* First index whose cell centre is at or after coordinate v. */
static int first_centre_at_or_after(double origin, double cell, double v)
{
    return (int)ceil((v - origin) / cell - 0.5);
}

/* Last index whose cell centre is at or before coordinate v. */
static int last_centre_at_or_before(double origin, double cell, double v)
{
    return (int)floor((v - origin) / cell - 0.5);
}

static void heightmap_alloc(HeightMap *h, const Grid *g, float floor_z)
{
    h->grid = *g;
    h->floor = floor_z;
    h->voids = NULL;
    h->h = malloc(cell_count(g) * sizeof *h->h);
    if (!h->h) abort();
    for (size_t i = 0; i < cell_count(g); i++) h->h[i] = floor_z;
}

void heightmap_copy(const HeightMap *src, HeightMap *dst)
{
    dst->grid = src->grid;
    dst->floor = src->floor;
    dst->voids = src->voids;
    if (dst->voids) dst->voids->refs++;
    dst->h = malloc(cell_count(&src->grid) * sizeof *dst->h);
    if (!dst->h) abort();
    memcpy(dst->h, src->h, cell_count(&src->grid) * sizeof *dst->h);
}

void heightmap_free(HeightMap *h)
{
    free(h->h);
    if (h->voids && --h->voids->refs == 0) {
        free(h->voids->first);
        free(h->voids->items);
        free(h->voids);
    }
    memset(h, 0, sizeof *h);
}

/* ---- rasterising shapes ---- */

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

/* Sets every cell whose centre lies inside the shape (even-odd over all rings) and is still at
   floor to z. Scanline fill: per row, the crossings of the ring edges with the row's centre line. */
static void fill_shape(HeightMap *h, const Shape *s, float z)
{
    const Grid *g = &h->grid;
    int nedges = 0;
    for (int r = 0; r < s->count; r++) nedges += s->items[r].n;
    if (nedges == 0 || g->ny <= 0) return;
    /* Two passes over the edges: count the crossings of each row, then store them row by row. An
       edge crosses the centre line y of a row when exactly one of its ends is at or below y. */
    int *start = calloc((size_t)g->ny + 1, sizeof *start);
    if (!start) abort();
    double *xs = NULL;
    for (int pass = 0; pass < 2; pass++) {
        for (int r = 0; r < s->count; r++) {
            const Ring *ring = &s->items[r];
            for (int i = 0; i < ring->n; i++) {
                const double *a = &ring->xy[2 * i], *b = &ring->xy[2 * ((i + 1) % ring->n)];
                double ylo = fmin(a[1], b[1]), yhi = fmax(a[1], b[1]);
                if (!(yhi > ylo)) continue;
                int iy0 = first_centre_at_or_after(g->y0, g->cell, ylo) - 1, iy1 = last_centre_at_or_before(g->y0, g->cell, yhi) + 1;
                if (iy0 < 0) iy0 = 0;
                if (iy1 > g->ny - 1) iy1 = g->ny - 1;
                for (int iy = iy0; iy <= iy1; iy++) {
                    double y = cell_y(g, iy);
                    if ((a[1] <= y) == (b[1] <= y)) continue;
                    if (pass == 0) start[iy + 1]++;
                    else xs[start[iy]++] = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
                }
            }
        }
        if (pass == 0) {
            for (int iy = 0; iy < g->ny; iy++) start[iy + 1] += start[iy];
            xs = malloc((size_t)(start[g->ny] ? start[g->ny] : 1) * sizeof *xs);
            if (!xs) abort();
        }
    }
    /* the second pass moved each row's start to its end: row iy now spans start[iy - 1] .. start[iy] */
    for (int iy = 0; iy < g->ny; iy++) {
        int from = iy ? start[iy - 1] : 0, n = start[iy] - from;
        if (n < 2) continue;
        double *row_xs = xs + from;
        qsort(row_xs, (size_t)n, sizeof *row_xs, cmp_double);
        float *row = &h->h[(size_t)iy * (size_t)g->nx];
        for (int k = 0; k + 1 < n; k += 2) {
            int ix0 = first_centre_at_or_after(g->x0, g->cell, row_xs[k]);
            int ix1 = first_centre_at_or_after(g->x0, g->cell, row_xs[k + 1]) - 1;     /* centre < right crossing */
            if (ix0 < 0) ix0 = 0;
            if (ix1 > g->nx - 1) ix1 = g->nx - 1;
            for (int ix = ix0; ix <= ix1; ix++)
                if (row[ix] == h->floor) row[ix] = z;
        }
    }
    free(xs);
    free(start);
}

/* Lowers the cells whose centre lies in the sloped surface's region to the surface's Z there. The
   layers hold the region as material up to the surface's top, so the cells are above it. Outside
   the region the triangles are under other target material and do not count. */
static void lower_to_surface(HeightMap *h, const SlopeSurface *sf)
{
    const Grid *g = &h->grid;
    HeightMap in;
    heightmap_alloc(&in, g, 0);
    fill_shape(&in, &sf->region, 1);
    for (int i = 0; i < sf->count; i++) {
        const SlopeTri *t = &sf->tri[i];
        double lo[2] = { INFINITY, INFINITY }, hi[2] = { -INFINITY, -INFINITY };
        for (int k = 0; k < 3; k++) {
            lo[0] = fmin(lo[0], t->p[k][0]); hi[0] = fmax(hi[0], t->p[k][0]);
            lo[1] = fmin(lo[1], t->p[k][1]); hi[1] = fmax(hi[1], t->p[k][1]);
        }
        int ix0 = first_centre_at_or_after(g->x0, g->cell, lo[0] - g->cell), ix1 = last_centre_at_or_before(g->x0, g->cell, hi[0] + g->cell);
        int iy0 = first_centre_at_or_after(g->y0, g->cell, lo[1] - g->cell), iy1 = last_centre_at_or_before(g->y0, g->cell, hi[1] + g->cell);
        if (ix0 < 0) ix0 = 0;
        if (iy0 < 0) iy0 = 0;
        if (ix1 > g->nx - 1) ix1 = g->nx - 1;
        if (iy1 > g->ny - 1) iy1 = g->ny - 1;
        SlopeSurface one = { (SlopeTri *)t, 1, { 0 }, 0, 0 };
        for (int iy = iy0; iy <= iy1; iy++)
            for (int ix = ix0; ix <= ix1; ix++) {
                double z;
                size_t i = (size_t)iy * (size_t)g->nx + (size_t)ix;
                float *cell = &h->h[i];
                if (in.h[i] == 0 || *cell == h->floor) continue;
                if (!surface_height_at(&one, cell_x(g, ix), cell_y(g, iy), &z)) continue;
                if ((float)z < *cell) *cell = (float)z;
            }
    }
    heightmap_free(&in);
}

/* The grid for the stock sections of all layers, padded by tool radius + GRID_MARGIN. */
static Grid layers_grid(const Layers *layers, double tool_radius)
{
    double lo[2] = { INFINITY, INFINITY }, hi[2] = { -INFINITY, -INFINITY };
    for (int i = 0; i < layers->count; i++) {
        const Shape *s = &layers->items[i].stock;
        if (shape_is_empty(s)) continue;
        double a[2], b[2];
        shape_bounds(s, a, b);
        for (int k = 0; k < 2; k++) { lo[k] = fmin(lo[k], a[k]); hi[k] = fmax(hi[k], b[k]); }
    }
    if (lo[0] > hi[0]) { lo[0] = lo[1] = hi[0] = hi[1] = 0; }
    double margin = tool_radius + GRID_MARGIN;
    double cell = sim_cell(2 * tool_radius);
    Grid g = { lo[0] - margin, lo[1] - margin, cell, 0, 0 };
    g.nx = (int)ceil((hi[0] - lo[0] + 2 * margin) / cell - 1e-9);
    g.ny = (int)ceil((hi[1] - lo[1] + 2 * margin) / cell - 1e-9);
    return g;
}

double sim_grid_cells(const Layers *layers, double tool_radius)
{
    Grid g = layers_grid(layers, tool_radius);
    return (double)g.nx * (double)g.ny;
}

/* The gaps under the top of each cell of the stock map: the runs of layers, below the first one that
   holds the cell, whose stock section does not. */
static Voids *stock_voids(const Layers *layers, const HeightMap *stock)
{
    const Grid *g = &stock->grid;
    size_t n = cell_count(g);
    Voids *v = calloc(1, sizeof *v);
    int *last = malloc((n ? n : 1) * sizeof *last);
    float *open = malloc((n ? n : 1) * sizeof *open);          /* top of the gap a cell is in, or NAN */
    if (!v) abort();
    v->refs = 1;
    v->first = malloc((n ? n : 1) * sizeof *v->first);
    if (!v->first || !last || !open) abort();
    for (size_t i = 0; i < n; i++) { v->first[i] = last[i] = -1; open[i] = NAN; }
    HeightMap in;
    heightmap_alloc(&in, g, 0);
    for (int k = 0; k <= layers->count; k++) {
        /* one pass more than there are layers: below the last one nothing holds any cell */
        const Layer *L = k < layers->count ? &layers->items[k] : NULL;
        float z = L ? (float)L->z_top : (float)layers->stock_bottom;
        if (L) {
            memset(in.h, 0, n * sizeof *in.h);
            fill_shape(&in, &L->stock, 1);
        }
        for (size_t i = 0; i < n; i++) {
            if (stock->h[i] == stock->floor || stock->h[i] < z) continue;      /* no material above this layer */
            bool here = L && in.h[i] != 0;
            if (!here && isnan(open[i])) open[i] = z;
            if ((here || !L) && !isnan(open[i])) {
                Gap gap = { open[i], L ? z : -INFINITY, -1 };
                if (!L && open[i] <= (float)layers->stock_bottom) { open[i] = NAN; continue; }   /* the stock's own bottom */
                LIST_PUSH(v, gap);
                if (last[i] < 0) v->first[i] = v->count - 1; else v->items[last[i]].next = v->count - 1;
                last[i] = v->count - 1;
                open[i] = NAN;
            }
        }
    }
    heightmap_free(&in);
    free(last);
    free(open);
    return v;
}

void heightmap_from_layers(const Layers *layers, bool target, double tool_radius, HeightMap *out)
{
    Grid g = layers_grid(layers, tool_radius);
    heightmap_alloc(out, &g, (float)(layers->stock_bottom - 1.0));
    /* top to bottom: the first layer that contains a cell is the highest */
    for (int i = 0; i < layers->count; i++) {
        const Layer *L = &layers->items[i];
        fill_shape(out, target ? &L->target : &L->stock, (float)L->z_top);
    }
    for (int k = 0; target && k < layers->surface_count; k++) lower_to_surface(out, &layers->surfaces[k]);
    if (!target && layers->stock_is_3d) out->voids = stock_voids(layers, out);
}

bool heightmap_matches_footprint(const HeightMap *target, const Shape *footprint, double *x, double *y)
{
    const Grid *g = &target->grid;
    HeightMap model;
    heightmap_alloc(&model, g, target->floor);
    fill_shape(&model, footprint, target->floor + 1);
    size_t n = cell_count(g);
    unsigned char *differ = malloc(n ? n : 1);
    if (!differ) abort();
    for (size_t i = 0; i < n; i++) differ[i] = (target->h[i] != target->floor) != (model.h[i] != model.floor);
    heightmap_free(&model);
    /* a disagreement wider than a one-cell rim holds a whole 3x3 block */
    bool match = true;
    for (int iy = 1; match && iy + 1 < g->ny; iy++)
        for (int ix = 1; match && ix + 1 < g->nx; ix++) {
            bool block = true;
            for (int dy = -1; block && dy <= 1; dy++)
                for (int dx = -1; block && dx <= 1; dx++)
                    block = differ[(size_t)(iy + dy) * (size_t)g->nx + (size_t)(ix + dx)];
            if (block) { match = false; *x = cell_x(g, ix); *y = cell_y(g, iy); }
        }
    free(differ);
    return match;
}

/* ---- cutting ---- */

/* Applies the first `fraction` of the segment. Returns true when material was removed by more than
   TOUCH_EPS; *hit (when not NULL) is then the removed cell nearest the segment's start. `taken`
   (when not NULL) holds per cell the most material one move has taken off above the tool tip. */
static bool apply_segment(HeightMap *h, const Segment *s, double fraction, double r, double stock_bottom,
                          double hit[2], float *taken)
{
    if (!(fraction > 0)) return false;
    if (fraction > 1) fraction = 1;
    const Grid *g = &h->grid;
    double sx = s->x0, sy = s->y0, sz = s->z0;
    double dx = (s->x1 - sx) * fraction, dy = (s->y1 - sy) * fraction, dz = (s->z1 - sz) * fraction;
    double a = dx * dx + dy * dy, r2 = r * r;
    bool touched = false;
    double best = INFINITY;

    int iy0 = first_centre_at_or_after(g->y0, g->cell, fmin(sy, sy + dy) - r);
    int iy1 = last_centre_at_or_before(g->y0, g->cell, fmax(sy, sy + dy) + r);
    if (iy0 < 0) iy0 = 0;
    if (iy1 > g->ny - 1) iy1 = g->ny - 1;
    for (int iy = iy0; iy <= iy1; iy++) {
        double cy = cell_y(g, iy);
        /* x range of the tool centre over the part of the segment within r of this row, grown by r */
        double t0 = 0, t1 = 1;
        if (fabs(dy) > 1e-12) {
            double ta = (cy - r - sy) / dy, tb = (cy + r - sy) / dy;
            t0 = fmax(0, fmin(ta, tb));
            t1 = fmin(1, fmax(ta, tb));
            if (t0 > t1) continue;
        }
        double xa = sx + t0 * dx, xb = sx + t1 * dx;
        int ix0 = first_centre_at_or_after(g->x0, g->cell, fmin(xa, xb) - r);
        int ix1 = last_centre_at_or_before(g->x0, g->cell, fmax(xa, xb) + r);
        if (ix0 < 0) ix0 = 0;
        if (ix1 > g->nx - 1) ix1 = g->nx - 1;
        float *row = &h->h[(size_t)iy * (size_t)g->nx];
        for (int ix = ix0; ix <= ix1; ix++) {
            double cx = cell_x(g, ix), px = sx - cx, py = sy - cy;
            double c = px * px + py * py - r2;
            /* the parameters where the tool's disc covers the cell centre: |P(t) - C| <= r */
            double lo, hi;
            if (a < 1e-18) {
                if (c > 0) continue;
                lo = 0; hi = 1;
            } else {
                double b = 2 * (dx * px + dy * py), disc = b * b - 4 * a * c;
                if (disc < 0) continue;
                double q = sqrt(disc);
                lo = fmax(0, (-b - q) / (2 * a));
                hi = fmin(1, (-b + q) / (2 * a));
                if (lo > hi) continue;
            }
            /* Z is linear in t: the lowest tip is at one end of the covered interval */
            double z = fmin(sz + lo * dz, sz + hi * dz);
            /* a tip at the bottom leaves no material: through_extra may be 0 */
            if (taken && row[ix] != h->floor && row[ix] - z > taken[(size_t)iy * (size_t)g->nx + (size_t)ix])
                taken[(size_t)iy * (size_t)g->nx + (size_t)ix] = (float)(row[ix] - z);
            if (h->voids)
                for (int k = h->voids->first[(size_t)iy * (size_t)g->nx + (size_t)ix]; k >= 0; k = h->voids->items[k].next) {
                    const Gap *gap = &h->voids->items[k];
                    if (z > gap->top + BOTTOM_EPS) break;
                    if (z > gap->bottom) z = gap->bottom;
                }
            float nz = z <= stock_bottom + BOTTOM_EPS ? h->floor : (float)z;
            if (!(nz < row[ix])) continue;
            if (row[ix] - nz > TOUCH_EPS) {
                touched = true;
                double d = px * px + py * py;
                if (hit && d < best) { best = d; hit[0] = cx; hit[1] = cy; }
            }
            row[ix] = nz;
        }
    }
    return touched;
}

bool sim_apply(HeightMap *h, const Segment *s, double fraction, double tool_radius, double stock_bottom)
{
    bool touched = apply_segment(h, s, fraction, tool_radius, stock_bottom, NULL, NULL);
    return touched && !s->cutting;
}

/* ---- connected components ---- */

/* Labels the 8-connected components of mask (1..count, 0 outside the mask). Returns the count. */
static int label_components(const unsigned char *mask, int nx, int ny, int *labels)
{
    size_t n = (size_t)nx * (size_t)ny;
    memset(labels, 0, n * sizeof *labels);
    int *stack = malloc(n * sizeof *stack);
    if (!stack) abort();
    int count = 0;
    for (size_t start = 0; start < n; start++) {
        if (!mask[start] || labels[start]) continue;
        count++;
        int top = 0;
        stack[top++] = (int)start;
        labels[start] = count;
        while (top > 0) {
            int i = stack[--top], ix = i % nx, iy = i / nx;
            for (int oy = -1; oy <= 1; oy++)
                for (int ox = -1; ox <= 1; ox++) {
                    int jx = ix + ox, jy = iy + oy;
                    if (jx < 0 || jy < 0 || jx >= nx || jy >= ny) continue;
                    int j = jy * nx + jx;
                    if (mask[j] && !labels[j]) { labels[j] = count; stack[top++] = j; }
                }
        }
    }
    free(stack);
    return count;
}

typedef struct {
    int cells;
    int ix0, iy0, ix1, iy1;       /* bounds in cells */
    double sx, sy;                /* sum of cell centres */
    double worst;                 /* per-rule measure: gouge depth, leftover distance */
    bool keep;                    /* per-rule flag: touches the target, is reported */
} Component;

static Component *component_stats(const Grid *g, const int *labels, int count)
{
    Component *c = calloc((size_t)count + 1, sizeof *c);
    if (!c) abort();
    for (int k = 1; k <= count; k++) { c[k].ix0 = c[k].iy0 = 1 << 30; c[k].ix1 = c[k].iy1 = -1; }
    for (int iy = 0; iy < g->ny; iy++)
        for (int ix = 0; ix < g->nx; ix++) {
            int k = labels[(size_t)iy * (size_t)g->nx + (size_t)ix];
            if (!k) continue;
            Component *p = &c[k];
            p->cells++;
            if (ix < p->ix0) p->ix0 = ix;
            if (ix > p->ix1) p->ix1 = ix;
            if (iy < p->iy0) p->iy0 = iy;
            if (iy > p->iy1) p->iy1 = iy;
            p->sx += cell_x(g, ix);
            p->sy += cell_y(g, iy);
        }
    return c;
}

static void centroid(const Component *c, double xy[2])
{
    xy[0] = c->sx / c->cells;
    xy[1] = c->sy / c->cells;
}

/* ---- Euclidean distance transform ---- */

#define EDT_FAR 1e20               /* squared distance standing for "no feature" */

/* 1D squared distance transform of f (Felzenszwalb and Huttenlocher), in place. d, v: scratch of n;
   z: scratch of n + 1. */
static void edt_1d(double *f, int n, double *d, int *v, double *z)
{
    int k = 0;
    v[0] = 0;
    z[0] = -INFINITY;
    z[1] = INFINITY;
    for (int q = 1; q < n; q++) {
        double s;
        for (;;) {
            int p = v[k];
            s = ((f[q] + (double)q * q) - (f[p] + (double)p * p)) / (2.0 * q - 2.0 * p);
            if (s > z[k]) break;
            k--;
        }
        k++;
        v[k] = q;
        z[k] = s;
        z[k + 1] = INFINITY;
    }
    k = 0;
    for (int q = 0; q < n; q++) {
        while (z[k + 1] < q) k++;
        double t = q - v[k];
        d[q] = t * t + f[v[k]];
    }
    memcpy(f, d, (size_t)n * sizeof *f);
}

/* Squared distance, in cells, from each cell centre to the nearest cell where `feature` is set. */
static double *distance_transform(const unsigned char *feature, int nx, int ny)
{
    size_t n = (size_t)nx * (size_t)ny;
    double *f = malloc(n * sizeof *f);
    int m = nx > ny ? nx : ny;
    double *col = malloc((size_t)m * sizeof *col), *d = malloc((size_t)m * sizeof *d), *z = malloc(((size_t)m + 1) * sizeof *z);
    int *v = malloc((size_t)m * sizeof *v);
    if (!f || !col || !d || !z || !v) abort();
    for (size_t i = 0; i < n; i++) f[i] = feature[i] ? 0 : EDT_FAR;
    for (int ix = 0; ix < nx; ix++) {
        for (int iy = 0; iy < ny; iy++) col[iy] = f[(size_t)iy * (size_t)nx + (size_t)ix];
        edt_1d(col, ny, d, v, z);
        for (int iy = 0; iy < ny; iy++) f[(size_t)iy * (size_t)nx + (size_t)ix] = col[iy];
    }
    for (int iy = 0; iy < ny; iy++) edt_1d(&f[(size_t)iy * (size_t)nx], nx, d, v, z);
    free(col); free(d); free(z); free(v);
    return f;
}

/* ---- verification ---- */

/* Removes material components that hold no target material; reports each when issues is not NULL. */
static void remove_loose_pieces(HeightMap *res, const HeightMap *target, int *labels, unsigned char *mask,
                                IssueList *issues)
{
    const Grid *g = &res->grid;
    size_t n = cell_count(g);
    for (size_t i = 0; i < n; i++) mask[i] = res->h[i] > res->floor;
    int count = label_components(mask, g->nx, g->ny, labels);
    if (count == 0) return;
    Component *c = component_stats(g, labels, count);
    for (size_t i = 0; i < n; i++)
        if (labels[i] && target->h[i] > target->floor) c[labels[i]].keep = true;
    for (size_t i = 0; i < n; i++)
        if (labels[i] && !c[labels[i]].keep) res->h[i] = res->floor;
    for (int k = 1; k <= count && issues; k++) {
        if (c[k].keep) continue;
        double xy[2];
        centroid(&c[k], xy);
        issue_add(issues, SEV_WARNING, "loose_piece", xy, "loose piece %.1f x %.1f mm near (%.3f, %.3f) will come free",
                  (c[k].ix1 - c[k].ix0 + 1) * g->cell, (c[k].iy1 - c[k].iy0 + 1) * g->cell, xy[0], xy[1]);
    }
    free(c);
}

/* ---- distances by target level ---- */

typedef struct { float *items; int count, cap; } FloatList;

static int cmp_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

#define MAX_LEVELS 64             /* more distinct target heights than this: a sloped target */

/* The distinct target heights, ascending (a 2.5D target has one per layer, plus floor). Gives up
   with *many set once there are more than MAX_LEVELS. */
static FloatList target_levels(const HeightMap *target, bool *many)
{
    FloatList l = { 0 };
    size_t n = cell_count(&target->grid);
    *many = false;
    for (size_t i = 0; i < n && !*many; i++) {
        int k = l.count - 1;                      /* neighbours mostly repeat the last height found */
        while (k >= 0 && l.items[k] != target->h[i]) k--;
        if (k >= 0) continue;
        if (l.count == MAX_LEVELS) *many = true;
        else LIST_PUSH(&l, target->h[i]);
    }
    if (l.count) qsort(l.items, (size_t)l.count, sizeof *l.items, cmp_float);
    return l;
}

typedef struct { int dx, dy, d2; } Offset;

static int cmp_offset(const void *a, const void *b)
{
    return ((const Offset *)a)->d2 - ((const Offset *)b)->d2;
}

/* distance_below for a target with too many heights for one transform per height: each subject cell
   looks around itself, nearest cells first, up to `reach` cells away. Farther than that is EDT_FAR. */
static double *distance_below_near(const HeightMap *target, const double *limit, const unsigned char *allowed,
                                   int reach)
{
    const Grid *g = &target->grid;
    size_t n = cell_count(g);
    double *out = malloc((n ? n : 1) * sizeof *out);
    int side = 2 * reach + 1, count = 0;
    Offset *offsets = malloc((size_t)side * (size_t)side * sizeof *offsets);
    if (!out || !offsets) abort();
    for (int dy = -reach; dy <= reach; dy++)
        for (int dx = -reach; dx <= reach; dx++)
            if (dx * dx + dy * dy <= reach * reach) offsets[count++] = (Offset){ dx, dy, dx * dx + dy * dy };
    qsort(offsets, (size_t)count, sizeof *offsets, cmp_offset);
    /* most cells of uncut stock have no allowed cell in reach at all: one transform rules them out */
    double *to_allowed = allowed ? distance_transform(allowed, g->nx, g->ny) : NULL;
    for (int iy = 0; iy < g->ny; iy++)
        for (int ix = 0; ix < g->nx; ix++) {
            size_t i = (size_t)iy * (size_t)g->nx + (size_t)ix;
            out[i] = EDT_FAR;
            if (isinf(limit[i])) continue;
            if (to_allowed && to_allowed[i] > (double)reach * reach) continue;
            for (int k = 0; k < count; k++) {
                int jx = ix + offsets[k].dx, jy = iy + offsets[k].dy;
                if (jx < 0 || jy < 0 || jx >= g->nx || jy >= g->ny) continue;
                size_t j = (size_t)jy * (size_t)g->nx + (size_t)jx;
                if ((allowed && !allowed[j]) || !(target->h[j] < limit[i])) continue;
                out[i] = offsets[k].d2;
                break;
            }
        }
    free(offsets);
    free(to_allowed);
    return out;
}

/* For every subject cell with a limit (limit[i] finite), the squared distance in cells to the nearest
   cell q with allowed[q] (NULL: any cell) whose target surface is below limit[i]; EDT_FAR when there
   is none. A 2.5D target's heights take few values, so one distance transform per level suffices;
   a sloped target is searched around each subject cell instead, up to `reach` cells away. */
static double *distance_below(const HeightMap *target, const double *limit, const unsigned char *allowed, int reach)
{
    const Grid *g = &target->grid;
    size_t n = cell_count(g);
    bool many;
    FloatList lv = target_levels(target, &many);
    if (many) {
        free(lv.items);
        return distance_below_near(target, limit, allowed, reach);
    }
    int *level = malloc(n * sizeof *level);       /* index of the highest level below the limit, or -1 */
    double *out = malloc(n * sizeof *out);
    unsigned char *feature = malloc(n);
    bool *used = calloc((size_t)lv.count + 1, sizeof *used);
    if (!level || !out || !feature || !used) abort();
    for (size_t i = 0; i < n; i++) {
        out[i] = EDT_FAR;
        level[i] = -1;
        if (isinf(limit[i])) continue;
        for (int k = lv.count - 1; k >= 0; k--)
            if (lv.items[k] < limit[i]) { level[i] = k; used[k] = true; break; }
    }
    for (int k = 0; k < lv.count; k++) {
        if (!used[k]) continue;
        for (size_t i = 0; i < n; i++) feature[i] = (!allowed || allowed[i]) && target->h[i] <= lv.items[k];
        double *d2 = distance_transform(feature, g->nx, g->ny);
        for (size_t i = 0; i < n; i++) if (level[i] == k) out[i] = d2[i];
        free(d2);
    }
    free(lv.items); free(level); free(feature); free(used);
    return out;
}

/* Gouge: cells below the target by more than tol. A gouged cell's penetration is its distance (cell
   centre to cell centre) to the nearest cell where the target is lower than both the target here and
   the cut itself (each within tol), i.e. where the tool could be at the height it cut to. Against a
   wall that is how far the cut went into the wall; on a slope, how far sideways the cut is from where
   the surface comes down to it, so a deep cut into a steep face counts however close its edge is.
   Centre distances overstate the depth into the wall by up to half a cell, so a component is a
   gouge when some cell penetrates farther than tol + cell / 2.
   Labels the components below the target into labels (mask is scratch) and returns their stats, keep set
   on the gouges and worst the depth; NULL with *count 0 when no cell is below the target. */
static Component *gouge_components(const HeightMap *res, const HeightMap *target, double tol, double stock_bottom,
                                   int *labels, unsigned char *mask, int *count)
{
    const Grid *g = &res->grid;
    size_t n = cell_count(g);
    double *limit = malloc(n * sizeof *limit);
    if (!limit) abort();
    int gouged = 0;
    for (size_t i = 0; i < n; i++) {
        mask[i] = res->h[i] < target->h[i] - tol;
        limit[i] = mask[i] ? fmin(target->h[i] - tol, fmax(res->h[i], stock_bottom) + tol) : INFINITY;
        gouged += mask[i];
    }
    *count = 0;
    if (gouged == 0) { free(limit); return NULL; }
    double *d2 = distance_below(target, limit, NULL, (int)ceil(tol / g->cell) + 3);
    free(limit);
    *count = label_components(mask, g->nx, g->ny, labels);
    Component *c = component_stats(g, labels, *count);
    for (size_t i = 0; i < n; i++) {
        if (!labels[i]) continue;
        Component *p = &c[labels[i]];
        if (sqrt(d2[i]) * g->cell > tol + g->cell / 2) p->keep = true;
        double depth = target->h[i] - fmax(res->h[i], stock_bottom);
        if (depth > p->worst) p->worst = depth;
    }
    free(d2);
    return c;
}

/* Reports the largest gouge component. */
static void check_gouge(const HeightMap *res, const HeightMap *target, double tol, double stock_bottom,
                        int *labels, unsigned char *mask, IssueList *issues)
{
    int count;
    Component *c = gouge_components(res, target, tol, stock_bottom, labels, mask, &count);
    if (!c) return;
    int largest = 0;
    for (int k = 1; k <= count; k++)
        if (c[k].keep && (!largest || c[k].cells > c[largest].cells)) largest = k;
    if (largest) {
        double xy[2];
        centroid(&c[largest], xy);
        issue_add(issues, SEV_ERROR, "gouge", xy, "gouge %.2f mm deep into the finished part near (%.3f, %.3f)",
                  c[largest].worst, xy[0], xy[1]);
    }
    free(c);
}

/* Leftover: cells above the target by more than tol. Per component, the largest distance from one of
   its cells to the nearest cell where the tool could be at that depth: not leftover, with its target
   surface below the leftover material (cleared correctly, or air from the start). The kept part behind
   the leftover does not count, so a skin along a wall measures its thickness and a sharp corner its
   corner-to-arc distance. Ignored up to one cell; a warning up to max_residue plus one cell (the grid's
   quantisation); an error beyond.
   The distance is a thickness only when the component borders such a cell and the distance stays within
   the component's own size; otherwise (a floor left too high, a feature never cut) the message gives the
   height of the material over its area instead. */

typedef struct {
    Component *c; int count;      /* keep: reported (farther than one cell); worst: that distance in mm */
    double *nearest;              /* per component: smallest squared distance (cells) to a clear cell */
    double *height;               /* per component: highest material above the target (mm) */
} Leftovers;

static void leftovers_free(Leftovers *l)
{
    free(l->c);
    free(l->nearest);
    free(l->height);
}

/* Labels the components above the target into labels (mask is scratch); count 0 when there are none. */
static Leftovers leftover_components(const HeightMap *res, const HeightMap *target, double tol, double max_residue,
                                     double stock_bottom, int *labels, unsigned char *mask)
{
    Leftovers out = { 0 };
    const Grid *g = &res->grid;
    size_t n = cell_count(g);
    double *limit = malloc(n * sizeof *limit);
    unsigned char *clear = malloc(n);
    if (!limit || !clear) abort();
    int left = 0;
    for (size_t i = 0; i < n; i++) {
        mask[i] = res->h[i] > target->h[i] + tol;
        clear[i] = !mask[i];
        limit[i] = mask[i] ? res->h[i] - tol : INFINITY;
        left += mask[i];
    }
    if (left == 0) { free(limit); free(clear); return out; }
    double *d2 = distance_below(target, limit, clear, (int)ceil(max_residue / g->cell) + 3);
    free(limit);
    free(clear);
    int count = label_components(mask, g->nx, g->ny, labels);
    Component *c = component_stats(g, labels, count);
    double *nearest = malloc(((size_t)count + 1) * sizeof *nearest);   /* smallest d2: borders a clear cell */
    double *height = calloc((size_t)count + 1, sizeof *height);
    if (!nearest || !height) abort();
    for (int k = 0; k <= count; k++) nearest[k] = INFINITY;
    for (size_t i = 0; i < n; i++) {
        int k = labels[i];
        if (!k) continue;
        if (d2[i] > c[k].worst) c[k].worst = d2[i];
        if (d2[i] < nearest[k]) nearest[k] = d2[i];
        double hgt = res->h[i] - fmax(target->h[i], stock_bottom);
        if (hgt > height[k]) height[k] = hgt;
    }
    free(d2);
    /* keep: farther than one cell from where the tool may be; worst becomes millimetres */
    for (int k = 1; k <= count; k++) {
        c[k].keep = c[k].worst > 1.0 + 1e-9;
        c[k].worst = sqrt(c[k].worst) * g->cell;
    }
    out.c = c;
    out.count = count;
    out.nearest = nearest;
    out.height = height;
    return out;
}

/* Reports the leftover components: warnings up to max_residue plus one cell, errors beyond. */
static void check_leftover(const HeightMap *res, const HeightMap *target, double tol, double max_residue,
                           double stock_bottom, int *labels, unsigned char *mask, IssueList *issues)
{
    const Grid *g = &res->grid;
    Leftovers L = leftover_components(res, target, tol, max_residue, stock_bottom, labels, mask);
    if (L.count == 0) { leftovers_free(&L); return; }
    Component *c = L.c;
    int count = L.count;
    double *nearest = L.nearest, *height = L.height;
    double error_above = max_residue + g->cell;
    int warnings = 0, worst_warning = 0;
    for (int k = 1; k <= count; k++) {
        if (!c[k].keep || c[k].worst > error_above) continue;
        if (!worst_warning || c[k].worst > c[worst_warning].worst) worst_warning = k;
        warnings++;
    }
    for (int k = 1; k <= count; k++) {
        if (!c[k].keep) continue;
        bool error = c[k].worst > error_above;
        if (!error && warnings > MAX_LEFTOVER_WARNINGS) continue;
        double xy[2], w = (c[k].ix1 - c[k].ix0 + 1) * g->cell, h = (c[k].iy1 - c[k].iy0 + 1) * g->cell;
        centroid(&c[k], xy);
        bool thickness = nearest[k] <= 2.0 + 1e-9 && c[k].worst <= fmin(w, h) + 1e-9;
        char what[128];
        if (thickness) snprintf(what, sizeof what, "material left, up to %.2f mm thick,", c[k].worst);
        else snprintf(what, sizeof what, "material left, up to %.2f mm high over a %.1f x %.1f mm area,", height[k], w, h);
        if (error)
            issue_add(issues, SEV_ERROR, "leftover", xy, "%s near (%.3f, %.3f): more than max_residue %.2f",
                      what, xy[0], xy[1], max_residue);
        else
            issue_add(issues, SEV_WARNING, "leftover", xy, "%s near (%.3f, %.3f)", what, xy[0], xy[1]);
    }
    if (warnings > MAX_LEFTOVER_WARNINGS) {
        double xy[2];
        centroid(&c[worst_warning], xy);
        issue_add(issues, SEV_WARNING, "leftover", xy,
                  "material left in %d places, up to %.2f mm thick (worst near (%.3f, %.3f))",
                  warnings, c[worst_warning].worst, xy[0], xy[1]);
    }
    leftovers_free(&L);
}

/* Reports the deepest cut taken in one move, where it is deeper than `limit` over a whole 3 x 3 block
   of cells: the planner keeps every pass within depth_per_pass, and this is the check that it did. */
static void check_deep_cut(const Grid *g, const float *taken, double limit, double depth_per_pass, IssueList *issues)
{
    double worst = 0, at[2] = { 0, 0 };
    for (int iy = 1; iy + 1 < g->ny; iy++)
        for (int ix = 1; ix + 1 < g->nx; ix++) {
            float least = taken[(size_t)iy * (size_t)g->nx + (size_t)ix];
            if (!(least > limit)) continue;
            for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++) {
                    float t = taken[(size_t)(iy + dy) * (size_t)g->nx + (size_t)(ix + dx)];
                    if (t < least) least = t;
                }
            if (least > limit && least > worst) { worst = least; at[0] = cell_x(g, ix); at[1] = cell_y(g, iy); }
        }
    if (worst > 0)
        issue_add(issues, SEV_ERROR, "deep_cut", at,
                  "one pass takes %.2f mm of material near (%.3f, %.3f): more than depth_per_pass %.2f",
                  worst, at[0], at[1], depth_per_pass);
}

void sim_verify(const HeightMap *stock, const HeightMap *target, const SegmentList *segs,
                double stock_bottom, const Config *cfg, HeightMap *result, IssueList *issues)
{
    double r = tool_radius(cfg), tol = cfg->tolerance;
    heightmap_copy(stock, result);
    bool reported = false;
    size_t cells = cell_count(&result->grid);
    float *taken = calloc(cells ? cells : 1, sizeof *taken);
    if (!taken) abort();
    for (int i = 0; i < segs->count; i++) {
        const Segment *s = &segs->items[i];
        double hit[2];
        bool touched = apply_segment(result, s, 1.0, r, stock_bottom, hit, s->cutting ? taken : NULL);
        if (touched && !s->cutting && !reported) {
            reported = true;
            issue_add(issues, SEV_ERROR, "rapid_in_material", hit,
                      "rapid move on gcode line %d goes through material near (%.3f, %.3f)", s->line, hit[0], hit[1]);
        }
    }
    check_deep_cut(&result->grid, taken, cfg->depth_per_pass + tol, cfg->depth_per_pass, issues);
    free(taken);
    size_t n = cell_count(&result->grid);
    int *labels = malloc((n ? n : 1) * sizeof *labels);
    unsigned char *mask = malloc(n ? n : 1);
    if (!labels || !mask) abort();
    remove_loose_pieces(result, target, labels, mask, issues);
    check_gouge(result, target, tol, stock_bottom, labels, mask, issues);
    check_leftover(result, target, tol, cfg->max_residue, stock_bottom, labels, mask, issues);
    free(labels);
    free(mask);
}

void sim_classify(const HeightMap *surface, const HeightMap *target, double stock_bottom, const Config *cfg,
                  unsigned char *out)
{
    size_t n = cell_count(&surface->grid);
    HeightMap res;
    heightmap_copy(surface, &res);
    int *labels = malloc((n ? n : 1) * sizeof *labels);
    unsigned char *mask = malloc(n ? n : 1);
    if (!labels || !mask) abort();
    memset(out, SIM_CLASS_OK, n);
    remove_loose_pieces(&res, target, labels, mask, NULL);
    int count;
    Component *c = gouge_components(&res, target, cfg->tolerance, stock_bottom, labels, mask, &count);
    for (size_t i = 0; c && i < n; i++)
        if (labels[i] && c[labels[i]].keep) out[i] = SIM_CLASS_GOUGED;
    free(c);
    Leftovers L = leftover_components(&res, target, cfg->tolerance, cfg->max_residue, stock_bottom, labels, mask);
    for (size_t i = 0; L.count && i < n; i++)
        if (labels[i] && L.c[labels[i]].keep) out[i] = SIM_CLASS_LEFT;
    leftovers_free(&L);
    free(labels);
    free(mask);
    heightmap_free(&res);
}
