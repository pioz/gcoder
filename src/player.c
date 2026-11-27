#include "player.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct { int x0, y0, x1, y1; } Rect;   /* inclusive cell indices; empty when x0 > x1 */

static const Rect EMPTY = { 0, 0, -1, -1 };

struct Player {
    const HeightMap *stock;       /* the t = 0 snapshot */
    const SegmentList *segs;
    double r, bottom;
    HeightMap cur;                /* committed: the first `done` segments applied */
    HeightMap view;               /* cur plus `frac` of segment `done`: the state at t */
    int done;
    double t, frac;
    Rect partial;                 /* cells where view may differ from cur */
    Rect dirty;
    int interval;
    float **snaps;                /* snaps[k - 1]: state after k * interval segments; NULL until passed */
    int nsnaps;
};

/* ---- rectangles ---- */

static bool rect_empty(Rect r) { return r.x0 > r.x1 || r.y0 > r.y1; }

static Rect rect_union(Rect a, Rect b)
{
    if (rect_empty(a)) return b;
    if (rect_empty(b)) return a;
    Rect u = { a.x0 < b.x0 ? a.x0 : b.x0, a.y0 < b.y0 ? a.y0 : b.y0,
               a.x1 > b.x1 ? a.x1 : b.x1, a.y1 > b.y1 ? a.y1 : b.y1 };
    return u;
}

static Rect full_rect(const Grid *g)
{
    Rect r = { 0, 0, g->nx - 1, g->ny - 1 };
    return r;
}

/* Every cell sim_apply may change for the first `frac` of s (with a one-cell safety margin). */
static Rect segment_rect(const Player *p, const Segment *s, double frac)
{
    const Grid *g = &p->cur.grid;
    double xe = s->x0 + (s->x1 - s->x0) * frac, ye = s->y0 + (s->y1 - s->y0) * frac;
    double lo_x = fmin(s->x0, xe) - p->r, hi_x = fmax(s->x0, xe) + p->r;
    double lo_y = fmin(s->y0, ye) - p->r, hi_y = fmax(s->y0, ye) + p->r;
    double fx0 = floor((lo_x - g->x0) / g->cell) - 1, fx1 = floor((hi_x - g->x0) / g->cell) + 1;
    double fy0 = floor((lo_y - g->y0) / g->cell) - 1, fy1 = floor((hi_y - g->y0) / g->cell) + 1;
    if (fx1 < 0 || fy1 < 0 || fx0 > g->nx - 1 || fy0 > g->ny - 1) return EMPTY;
    Rect r = { fx0 < 0 ? 0 : (int)fx0, fy0 < 0 ? 0 : (int)fy0,
               fx1 > g->nx - 1 ? g->nx - 1 : (int)fx1, fy1 > g->ny - 1 ? g->ny - 1 : (int)fy1 };
    return r;
}

/* Union of the rectangles of segments [a, b). */
static Rect segments_rect(const Player *p, int a, int b)
{
    Rect u = EMPTY;
    for (int i = a; i < b; i++) u = rect_union(u, segment_rect(p, &p->segs->items[i], 1.0));
    return u;
}

static void copy_rect(float *dst, const float *src, const Grid *g, Rect r)
{
    if (rect_empty(r)) return;
    size_t w = (size_t)(r.x1 - r.x0 + 1);
    for (int iy = r.y0; iy <= r.y1; iy++) {
        size_t o = (size_t)iy * (size_t)g->nx + (size_t)r.x0;
        memcpy(dst + o, src + o, w * sizeof *dst);
    }
}

/* ---- life cycle ---- */

Player *player_new(const HeightMap *stock, const SegmentList *segs, double tool_radius, double stock_bottom)
{
    return player_new_with(stock, segs, tool_radius, stock_bottom, PLAYER_SNAPSHOT_SEGMENTS, PLAYER_SNAPSHOT_BUDGET);
}

Player *player_new_with(const HeightMap *stock, const SegmentList *segs, double tool_radius,
                        double stock_bottom, int interval, size_t budget_bytes)
{
    Player *p = calloc(1, sizeof *p);
    if (!p) abort();
    p->stock = stock;
    p->segs = segs;
    p->r = tool_radius;
    p->bottom = stock_bottom;
    heightmap_copy(stock, &p->cur);
    heightmap_copy(stock, &p->view);
    p->partial = EMPTY;
    p->dirty = full_rect(&stock->grid);

    int n = segs->count;
    size_t snap_bytes = (size_t)stock->grid.nx * (size_t)stock->grid.ny * sizeof(float);
    size_t fit = snap_bytes ? budget_bytes / snap_bytes : 0;     /* snapshots after t = 0 that fit */
    p->interval = interval < 1 ? 1 : interval;
    if (n > 0) {
        /* (n - 1) / interval snapshots are needed; at most `fit` are allowed */
        double need = ceil((double)n / ((double)fit + 1));
        if (need > p->interval) p->interval = (int)need;
        p->nsnaps = (n - 1) / p->interval;
    }
    if (p->nsnaps > 0) {
        p->snaps = calloc((size_t)p->nsnaps, sizeof *p->snaps);
        if (!p->snaps) abort();
    }
    return p;
}

void player_free(Player *p)
{
    if (!p) return;
    for (int k = 0; k < p->nsnaps; k++) free(p->snaps[k]);
    free(p->snaps);
    heightmap_free(&p->cur);
    heightmap_free(&p->view);
    free(p);
}

int player_snapshot_interval(const Player *p) { return p->interval; }

/* ---- seeking ---- */

static const float *snapshot(const Player *p, int k) { return k == 0 ? p->stock->h : p->snaps[k - 1]; }

/* Moves the committed state (and view, which equals it: no partial cut) to snapshot k. Only the cells
   of the segments between the two boundaries can differ, so only those are copied. */
static void restore(Player *p, int k)
{
    int b = k * p->interval;
    Rect r = b < p->done ? segments_rect(p, b, p->done) : segments_rect(p, p->done, b);
    copy_rect(p->cur.h, snapshot(p, k), &p->cur.grid, r);
    copy_rect(p->view.h, snapshot(p, k), &p->cur.grid, r);
    p->dirty = rect_union(p->dirty, r);
    p->done = b;
}

/* Applies segments to the committed state until `n` are done, keeping view equal to it. */
static void advance(Player *p, int n)
{
    size_t cells = (size_t)p->cur.grid.nx * (size_t)p->cur.grid.ny;
    while (p->done < n) {
        const Segment *s = &p->segs->items[p->done];
        Rect r = segment_rect(p, s, 1.0);
        sim_apply(&p->cur, s, 1.0, p->r, p->bottom);
        copy_rect(p->view.h, p->cur.h, &p->cur.grid, r);
        p->dirty = rect_union(p->dirty, r);
        p->done++;
        int k = p->done / p->interval;
        if (p->done % p->interval == 0 && k >= 1 && k <= p->nsnaps && !p->snaps[k - 1]) {
            p->snaps[k - 1] = malloc(cells * sizeof(float));
            if (!p->snaps[k - 1]) abort();
            memcpy(p->snaps[k - 1], p->cur.h, cells * sizeof(float));
        }
    }
}

static double seg_start(const Player *p, int i) { return i > 0 ? p->segs->items[i - 1].t_end : 0; }

void player_seek(Player *p, double t)
{
    const SegmentList *s = p->segs;
    double dur = player_duration(p);
    if (!(t > 0)) t = 0;
    if (t > dur) t = dur;
    p->t = t;
    if (s->count == 0) return;

    /* n: segments whose end is at or before t */
    int lo = 0, hi = s->count;
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (s->items[mid].t_end <= t) lo = mid + 1; else hi = mid;
    }
    int n = lo;
    double frac = 0;
    if (n < s->count) {
        double t0 = seg_start(p, n), dt = s->items[n].t_end - t0;
        frac = dt > 0 ? (t - t0) / dt : 0;
    }

    /* drop the partial cut, so that view equals the committed state again */
    copy_rect(p->view.h, p->cur.h, &p->cur.grid, p->partial);
    p->dirty = rect_union(p->dirty, p->partial);
    p->partial = EMPTY;

    int k = n / p->interval;
    if (k > p->nsnaps) k = p->nsnaps;
    if (n < p->done) restore(p, k);                     /* passed on the way here, so it exists */
    else if (k * p->interval > p->done && k > 0 && p->snaps[k - 1]) restore(p, k);
    advance(p, n);

    p->frac = frac;
    if (frac > 0) {
        const Segment *g = &s->items[n];
        p->partial = segment_rect(p, g, frac);
        sim_apply(&p->view, g, frac, p->r, p->bottom);
        p->dirty = rect_union(p->dirty, p->partial);
    }
}

double player_time(const Player *p) { return p->t; }

double player_duration(const Player *p)
{
    return p->segs->count ? p->segs->items[p->segs->count - 1].t_end : 0;
}

const HeightMap *player_surface(const Player *p) { return &p->view; }

void player_tool(const Player *p, double xyz[3])
{
    const SegmentList *s = p->segs;
    if (s->count == 0) { xyz[0] = xyz[1] = xyz[2] = 0; return; }
    if (p->done >= s->count) {
        const Segment *g = &s->items[s->count - 1];
        xyz[0] = g->x1; xyz[1] = g->y1; xyz[2] = g->z1;
        return;
    }
    const Segment *g = &s->items[p->done];
    xyz[0] = g->x0 + (g->x1 - g->x0) * p->frac;
    xyz[1] = g->y0 + (g->y1 - g->y0) * p->frac;
    xyz[2] = g->z0 + (g->z1 - g->z0) * p->frac;
}

int player_segment(const Player *p)
{
    if (p->segs->count == 0) return -1;
    return p->done < p->segs->count ? p->done : p->segs->count - 1;
}

void player_dirty_rect(Player *p, int *ix0, int *iy0, int *ix1, int *iy1)
{
    Rect r = rect_empty(p->dirty) ? EMPTY : p->dirty;
    *ix0 = r.x0; *iy0 = r.y0; *ix1 = r.x1; *iy1 = r.y1;
    p->dirty = EMPTY;
}
