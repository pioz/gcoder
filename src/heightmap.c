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

/* The crossings of the shape's ring edges with the centre line of every row, sorted along the row:
   row iy has them at xs[start[iy]] .. xs[start[iy + 1]]. An edge crosses the centre line y of a row
   when exactly one of its ends is at or below y. The caller frees both arrays. */
static void row_crossings(const Grid *g, const Shape *s, int **start_out, double **xs_out)
{
    int ny = g->ny > 0 ? g->ny : 0;
    int *start = calloc((size_t)ny + 1, sizeof *start);
    if (!start) abort();
    double *xs = NULL;
    /* two passes over the edges: count the crossings of each row, then store them row by row */
    for (int pass = 0; pass < 2; pass++) {
        for (int r = 0; r < s->count; r++) {
            const Ring *ring = &s->items[r];
            for (int i = 0; i < ring->n; i++) {
                const double *a = &ring->xy[2 * i], *b = &ring->xy[2 * ((i + 1) % ring->n)];
                double ylo = fmin(a[1], b[1]), yhi = fmax(a[1], b[1]);
                if (!(yhi > ylo)) continue;
                int iy0 = grid_first_centre_at_or_after(g->y0, g->cell, ylo) - 1, iy1 = grid_last_centre_at_or_before(g->y0, g->cell, yhi) + 1;
                if (iy0 < 0) iy0 = 0;
                if (iy1 > ny - 1) iy1 = ny - 1;
                for (int iy = iy0; iy <= iy1; iy++) {
                    double y = grid_cell_y(g, iy);
                    if ((a[1] <= y) == (b[1] <= y)) continue;
                    if (pass == 0) start[iy + 1]++;
                    else xs[start[iy]++] = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
                }
            }
        }
        if (pass == 0) {
            for (int iy = 0; iy < ny; iy++) start[iy + 1] += start[iy];
            xs = malloc((size_t)(start[ny] ? start[ny] : 1) * sizeof *xs);
            if (!xs) abort();
        }
    }
    /* the second pass moved each row's start to its end: back to the start */
    for (int iy = ny; iy > 0; iy--) start[iy] = start[iy - 1];
    start[0] = 0;
    for (int iy = 0; iy < ny; iy++)
        if (start[iy + 1] - start[iy] >= 2)
            qsort(xs + start[iy], (size_t)(start[iy + 1] - start[iy]), sizeof *xs, cmp_double);
    *start_out = start;
    *xs_out = xs;
}

/* The k-th run of cells of a row whose centres are inside the shape (even-odd), from the row's n
   sorted crossings: first cell and one past the last, clamped to the grid. False when it is empty. */
static bool row_run(const Grid *g, const double *row_xs, int k, int *first, int *end)
{
    int ix0 = grid_first_centre_at_or_after(g->x0, g->cell, row_xs[2 * k]);
    int ix1 = grid_first_centre_at_or_after(g->x0, g->cell, row_xs[2 * k + 1]) - 1;     /* centre < right crossing */
    if (ix0 < 0) ix0 = 0;
    if (ix1 > g->nx - 1) ix1 = g->nx - 1;
    *first = ix0;
    *end = ix1 + 1;
    return ix0 <= ix1;
}

/* Sets every cell whose centre lies inside the shape (even-odd over all rings) and is still at
   floor to z. Scanline fill. */
static void fill_shape(HeightMap *h, const Shape *s, float z)
{
    const Grid *g = &h->grid;
    int *start;
    double *xs;
    row_crossings(g, s, &start, &xs);
    for (int iy = 0; iy < g->ny; iy++) {
        int n = start[iy + 1] - start[iy];
        float *row = &h->h[(size_t)iy * (size_t)g->nx];
        for (int k = 0; 2 * k + 1 < n; k++) {
            int first, end;
            if (!row_run(g, xs + start[iy], k, &first, &end)) continue;
            for (int ix = first; ix < end; ix++)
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

/* The cells of a layer's section, row by row, as the cell indices where each row goes in or out of
   it: row iy has them at at[start[iy]] .. at[start[iy + 1]], ascending. */
typedef struct { int *at; int count, cap; int *start; } Runs;

static void runs_free(Runs *r)
{
    free(r->at);
    free(r->start);
    memset(r, 0, sizeof *r);
}

static void runs_of(const Grid *g, const Shape *s, Runs *out)
{
    memset(out, 0, sizeof *out);
    int *start;
    double *xs;
    row_crossings(g, s, &start, &xs);
    out->start = calloc((size_t)(g->ny > 0 ? g->ny : 0) + 1, sizeof *out->start);
    if (!out->start) abort();
    for (int iy = 0; iy < g->ny; iy++) {
        int n = start[iy + 1] - start[iy];
        for (int k = 0; 2 * k + 1 < n; k++) {
            int first, end;
            if (!row_run(g, xs + start[iy], k, &first, &end)) continue;
            if (out->count + 2 > out->cap) {
                out->cap = out->cap ? out->cap * 2 : 256;
                out->at = realloc(out->at, (size_t)out->cap * sizeof *out->at);
                if (!out->at) abort();
            }
            out->at[out->count++] = first;
            out->at[out->count++] = end;
        }
        out->start[iy + 1] = out->count;
    }
    free(xs);
    free(start);
}

/* While the maps are made: the gaps under the top of each cell of a 3D stock's map, the runs of
   layers, below the first one that holds the cell, whose stock section does not. */
typedef struct {
    Voids *v;
    int *last;                    /* per cell: its last gap so far, or -1 */
    float *open;                  /* per cell: the top of the gap it is in, or NAN */
} GapMaker;

static void gap_close(GapMaker *m, size_t i, float bottom)
{
    Gap gap = { m->open[i], bottom, -1 };
    LIST_PUSH(m->v, gap);
    if (m->last[i] < 0) m->v->first[i] = m->v->count - 1; else m->v->items[m->last[i]].next = m->v->count - 1;
    m->last[i] = m->v->count - 1;
    m->open[i] = NAN;
}

void heightmap_from_layers(const Layers *layers, bool target, double tool_radius, HeightMap *out)
{
    Grid g = layers_grid(layers, tool_radius);
    heightmap_alloc(out, &g, (float)(layers->stock_bottom - 1.0));
    size_t n = grid_cell_count(&g);
    GapMaker gaps = { NULL, NULL, NULL };
    if (!target && layers->stock_is_3d) {
        gaps.v = calloc(1, sizeof *gaps.v);
        gaps.last = malloc((n ? n : 1) * sizeof *gaps.last);
        gaps.open = malloc((n ? n : 1) * sizeof *gaps.open);
        if (!gaps.v) abort();
        gaps.v->refs = 1;
        gaps.v->first = malloc((n ? n : 1) * sizeof *gaps.v->first);
        if (!gaps.v->first || !gaps.last || !gaps.open) abort();
        for (size_t i = 0; i < n; i++) { gaps.v->first[i] = gaps.last[i] = -1; gaps.open[i] = NAN; }
    }
    /* Top to bottom. Only the cells that enter or leave the section from one layer to the next are
       touched: the first layer that holds a cell gives its height; in a 3D stock, a cell that leaves
       opens a gap and one that comes back closes it. */
    Runs above, here;
    Shape nothing = { 0 };
    runs_of(&g, &nothing, &above);
    for (int k = 0; k < layers->count; k++) {
        const Layer *L = &layers->items[k];
        float z = (float)L->z_top;
        runs_of(&g, target ? &L->target : &L->stock, &here);
        for (int iy = 0; iy < g.ny; iy++) {
            int a = above.start[iy], a_end = above.start[iy + 1];       /* positions in above.at */
            int b = here.start[iy], b_end = here.start[iy + 1];         /* and in here.at */
            size_t row = (size_t)iy * (size_t)g.nx;
            bool inside = false;      /* in this layer's section, after the indices taken so far */
            int from = -1;            /* where a stretch of cells that change began, or -1 */
            while (a < a_end || b < b_end) {
                int at;
                bool in_here = inside;        /* before the index taken now: it holds up to that cell */
                if (b == b_end || (a < a_end && above.at[a] <= here.at[b])) at = above.at[a++];
                else { at = here.at[b++]; inside = !inside; }
                if (from < 0) { from = at; continue; }
                /* the cells from..at-1 change; no index lies between them, so all go the same way */
                for (int ix = from; ix < at; ix++) {
                    size_t i = row + (size_t)ix;
                    if (in_here) {
                        if (out->h[i] == out->floor) out->h[i] = z;
                        if (gaps.v && !isnan(gaps.open[i])) gap_close(&gaps, i, z);
                    } else if (gaps.v) {
                        gaps.open[i] = z;
                    }
                }
                from = -1;
            }
        }
        runs_free(&above);
        above = here;
    }
    runs_free(&above);
    if (gaps.v) {
        /* below the last layer nothing holds any cell: the gaps still open go all the way down */
        for (size_t i = 0; i < n; i++) {
            if (isnan(gaps.open[i])) continue;
            if (gaps.open[i] <= (float)layers->stock_bottom) continue;     /* the stock's own bottom */
            gap_close(&gaps, i, -INFINITY);
        }
        free(gaps.last);
        free(gaps.open);
        out->voids = gaps.v;
    }
    for (int k = 0; target && k < layers->surface_count; k++) lower_to_surface(out, &layers->surfaces[k]);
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
