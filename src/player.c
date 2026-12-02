#include "player.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct { int x0, y0, x1, y1; } Rect;   /* inclusive cell indices; empty when x0 > x1 */

static const Rect EMPTY = { 0, 0, -1, -1 };

/* The cells an interval of segments changes, with their value before the interval and after it. Going
   back over the interval puts the old values in, going forward over it the new ones: either costs the
   cells that change, a fraction of a per cent of the map, where a copy of the map costs all of them.
   A log is complete once playback has run through its whole interval. */
typedef struct { int cell; float before, after; } Change;
typedef struct { Change *items; int count, cap; bool complete; Rect rect; } Log;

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
    Log *logs;                    /* logs[j]: what the segments [j * interval, (j + 1) * interval) change */
    int nlogs;
    unsigned char *logged;        /* per cell: already in the log being written */
    size_t budget, used;          /* bytes of log entries allowed and held */
    bool full;                    /* the budget ran out: no further log is written */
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

    p->interval = interval < 1 ? 1 : interval;
    p->budget = budget_bytes;
    p->nlogs = (segs->count + p->interval - 1) / p->interval;
    size_t cells = (size_t)stock->grid.nx * (size_t)stock->grid.ny;
    p->logs = calloc((size_t)(p->nlogs ? p->nlogs : 1), sizeof *p->logs);
    p->logged = calloc(cells ? cells : 1, 1);
    if (!p->logs || !p->logged) abort();
    for (int j = 0; j < p->nlogs; j++) p->logs[j].rect = EMPTY;
    return p;
}

void player_free(Player *p)
{
    if (!p) return;
    for (int j = 0; j < p->nlogs; j++) free(p->logs[j].items);
    free(p->logs);
    free(p->logged);
    heightmap_free(&p->cur);
    heightmap_free(&p->view);
    free(p);
}

int player_snapshot_interval(const Player *p) { return p->interval; }

/* ---- seeking ---- */

/* Forgets what log j holds so far (it is being written and playback goes back before its end). */
static void log_reset(Player *p, int j)
{
    Log *l = &p->logs[j];
    for (int i = 0; i < l->count; i++) p->logged[l->items[i].cell] = 0;
    p->used -= (size_t)l->count * sizeof *l->items;
    l->count = 0;
    l->rect = EMPTY;
}

/* Puts the old (back) or the new values of log j into the committed state and the view. */
static void log_apply(Player *p, int j, bool back)
{
    const Log *l = &p->logs[j];
    for (int i = 0; i < l->count; i++) {
        float v = back ? l->items[i].before : l->items[i].after;
        p->cur.h[l->items[i].cell] = v;
        p->view.h[l->items[i].cell] = v;
    }
    p->dirty = rect_union(p->dirty, l->rect);
}

/* Moves the committed state (and view, which equals it: no partial cut) to the boundary of interval k,
   over the logs in between. Backwards the logs are always there, unless the budget ran out: then the
   state is taken from the stock and the complete logs. Forwards the caller has checked they are. */
static void restore(Player *p, int k)
{
    int b = k * p->interval;
    if (b < p->done) {
        int j = (p->done - 1) / p->interval;
        bool have = true;
        for (int i = k; i <= j && have; i++) have = p->logs[i].complete || (i == j && !p->full);
        if (have) {
            for (; j >= k; j--) {
                log_apply(p, j, true);
                if (!p->logs[j].complete) log_reset(p, j);
            }
        } else {
            for (int i = 0; i < p->nlogs; i++)
                if (!p->logs[i].complete && p->logs[i].count) log_reset(p, i);
            Rect all = full_rect(&p->cur.grid);
            copy_rect(p->cur.h, p->stock->h, &p->cur.grid, all);
            copy_rect(p->view.h, p->stock->h, &p->cur.grid, all);
            p->dirty = all;
            int upto = 0;
            while (upto < k && p->logs[upto].complete) log_apply(p, upto++, false);
            b = upto * p->interval;
        }
    } else {
        for (int j = p->done / p->interval; j < k; j++) log_apply(p, j, false);
    }
    p->done = b;
}

/* Applies segments to the committed state until `n` are done, keeping view equal to it, and writes
   the log of each interval not yet complete. */
static void advance(Player *p, int n)
{
    const Grid *g = &p->cur.grid;
    while (p->done < n) {
        const Segment *s = &p->segs->items[p->done];
        Rect r = segment_rect(p, s, 1.0);
        int j = p->done / p->interval;
        Log *l = &p->logs[j];
        bool write = !l->complete && !p->full;
        sim_apply(&p->cur, s, 1.0, p->r, p->bottom);
        if (write && !rect_empty(r)) {
            /* view still holds the state before this segment */
            for (int iy = r.y0; iy <= r.y1; iy++)
                for (int ix = r.x0; ix <= r.x1; ix++) {
                    int cell = iy * g->nx + ix;
                    if (p->cur.h[cell] == p->view.h[cell] || p->logged[cell]) continue;
                    Change c = { cell, p->view.h[cell], 0 };
                    LIST_PUSH(l, c);
                    p->logged[cell] = 1;
                    p->used += sizeof c;
                    Rect one = { ix, iy, ix, iy };
                    l->rect = rect_union(l->rect, one);
                }
        }
        copy_rect(p->view.h, p->cur.h, g, r);
        p->dirty = rect_union(p->dirty, r);
        p->done++;
        if (write && (p->done % p->interval == 0 || p->done == p->segs->count)) {
            for (int i = 0; i < l->count; i++) {
                l->items[i].after = p->cur.h[l->items[i].cell];
                p->logged[l->items[i].cell] = 0;
            }
            l->complete = true;
            if (p->used > p->budget) p->full = true;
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
    if (n < p->done) restore(p, k);
    else if (k * p->interval > p->done && k > 0 && p->logs[k - 1].complete) restore(p, k);   /* so are all before it */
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
