#include "heightmap.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define GRID_MARGIN 2.0           /* mm beyond the tool radius around the stock */

/* ---- grid ---- */

double heightmap_cell(double tool_diameter)
{
    return fmin(0.05, fmax(0.02, tool_diameter / 40));
}

static void heightmap_alloc(HeightMap *h, const Grid *g, float floor_z)
{
    h->grid = *g;
    h->floor = floor_z;
    h->voids = NULL;
    h->h = malloc(grid_cell_count(g) * sizeof *h->h);
    if (!h->h) abort();
    for (size_t i = 0; i < grid_cell_count(g); i++) h->h[i] = floor_z;
}

void heightmap_copy(const HeightMap *src, HeightMap *dst)
{
    dst->grid = src->grid;
    dst->floor = src->floor;
    dst->voids = src->voids;
    if (dst->voids) dst->voids->refs++;
    dst->h = malloc(grid_cell_count(&src->grid) * sizeof *dst->h);
    if (!dst->h) abort();
    memcpy(dst->h, src->h, grid_cell_count(&src->grid) * sizeof *dst->h);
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
                int iy0 = grid_first_centre_at_or_after(g->y0, g->cell, ylo) - 1, iy1 = grid_last_centre_at_or_before(g->y0, g->cell, yhi) + 1;
                if (iy0 < 0) iy0 = 0;
                if (iy1 > g->ny - 1) iy1 = g->ny - 1;
                for (int iy = iy0; iy <= iy1; iy++) {
                    double y = grid_cell_y(g, iy);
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
            int ix0 = grid_first_centre_at_or_after(g->x0, g->cell, row_xs[k]);
            int ix1 = grid_first_centre_at_or_after(g->x0, g->cell, row_xs[k + 1]) - 1;     /* centre < right crossing */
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
        int ix0 = grid_first_centre_at_or_after(g->x0, g->cell, lo[0] - g->cell), ix1 = grid_last_centre_at_or_before(g->x0, g->cell, hi[0] + g->cell);
        int iy0 = grid_first_centre_at_or_after(g->y0, g->cell, lo[1] - g->cell), iy1 = grid_last_centre_at_or_before(g->y0, g->cell, hi[1] + g->cell);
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
                if (!surface_height_at(&one, grid_cell_x(g, ix), grid_cell_y(g, iy), &z)) continue;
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
    double cell = heightmap_cell(2 * tool_radius);
    Grid g = { lo[0] - margin, lo[1] - margin, cell, 0, 0 };
    g.nx = (int)ceil((hi[0] - lo[0] + 2 * margin) / cell - 1e-9);
    g.ny = (int)ceil((hi[1] - lo[1] + 2 * margin) / cell - 1e-9);
    return g;
}

double heightmap_cell_count(const Layers *layers, double tool_radius)
{
    Grid g = layers_grid(layers, tool_radius);
    return (double)g.nx * (double)g.ny;
}

/* The gaps under the top of each cell of the stock map: the runs of layers, below the first one that
   holds the cell, whose stock section does not. */
static Voids *stock_voids(const Layers *layers, const HeightMap *stock)
{
    const Grid *g = &stock->grid;
    size_t n = grid_cell_count(g);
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
    size_t n = grid_cell_count(g);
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
            if (block) { match = false; *x = grid_cell_x(g, ix); *y = grid_cell_y(g, iy); }
        }
    free(differ);
    return match;
}
