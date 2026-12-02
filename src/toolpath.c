#include "toolpath.h"

#include <math.h>
#include <string.h>

#define Z_EPS 1e-6               /* two Z levels closer than this are the same level */
#define AREA_EPS 1e-6            /* mm^2: smaller overlaps are touching edges, not overlaps */
#define APPROACH_HEIGHT 1.0      /* rapid descents stop this far above the stock top */
#define REENTRY_HEIGHT 0.3       /* and this far above a depth the same feature has already cut (3D stock) */
#define THIN_FIN 0.1             /* mm: a strip of material no wider than this is nothing to a cutter, however tall */
#define MATERIAL_EPS 0.01        /* mm: outline error accepted where a shape only says "material is here" */

/* ---- ordering ---- */

static int order_group(const Feature *f)
{
    switch (f->kind) {
    case FEAT_DRILL: return 0;
    case FEAT_BORE: return 1;
    case FEAT_POCKET: return 2;
    case FEAT_SLOPE: return 3;
    case FEAT_CONTOUR: return f->outer ? 5 : 4;
    }
    return 5;
}

/* True when `later` must be cut after `first`: it starts at or below first's bottom and its region,
   grown by the reach of its cutter, overlaps first's region. The reach is a tool diameter plus two
   tolerances: a contour entry lies up to r + tolerance outside the (opened) region, and the cutter disc
   reaches a further r. */
static bool must_follow(const Feature *later, const Feature *first, const Shape *later_grown)
{
    if (later->z_top > first->z_bottom + Z_EPS) return false;
    Shape x;
    shape_intersection(later_grown, &first->region, &x);
    bool overlap = shape_area(&x) > AREA_EPS;
    shape_free(&x);
    return overlap;
}

void features_order(FeatureList *features, const Config *cfg)
{
    int n = features->count;
    if (n < 2) return;
    Feature *f = features->items;
    int *preferred = malloc((size_t)n * sizeof *preferred), *order = malloc((size_t)n * sizeof *order);
    bool *taken = calloc((size_t)n, sizeof *taken), *after = calloc((size_t)n * (size_t)n, sizeof *after);
    Feature *sorted = malloc((size_t)n * sizeof *sorted);
    if (!preferred || !order || !taken || !after || !sorted) abort();

    /* Groups in turn; inside a group, nearest neighbour from the origin. */
    int np = 0;
    for (int g = 0; g < 6; g++) {
        double px = 0, py = 0;
        for (;;) {
            int best = -1;
            double best_d = INFINITY;
            for (int i = 0; i < n; i++) {
                if (taken[i] || order_group(&f[i]) != g) continue;
                double d = hypot(f[i].cx - px, f[i].cy - py);
                if (d < best_d) { best_d = d; best = i; }
            }
            if (best < 0) break;
            taken[best] = true;
            preferred[np++] = best;
            px = f[best].cx; py = f[best].cy;
        }
    }

    /* after[i * n + a]: feature i must come after feature a. */
    for (int i = 0; i < n; i++) {
        Shape grown;
        shape_offset(&f[i].region, cfg->tool_diameter + 2 * cfg->tolerance, &grown);
        for (int a = 0; a < n; a++)
            if (a != i) after[(size_t)i * (size_t)n + (size_t)a] = must_follow(&f[i], &f[a], &grown);
        shape_free(&grown);
    }

    /* The first feature of the preferred order whose predecessors are all placed. Every constraint
       goes strictly downwards in Z, so there is no cycle; the fallback only guards against one. */
    memset(taken, 0, (size_t)n * sizeof *taken);
    for (int k = 0; k < n; k++) {
        int pick = -1, first_free = -1;
        for (int p = 0; p < n && pick < 0; p++) {
            int i = preferred[p];
            if (taken[i]) continue;
            if (first_free < 0) first_free = i;
            bool ready = true;
            for (int a = 0; a < n && ready; a++)
                if (after[(size_t)i * (size_t)n + (size_t)a] && !taken[a]) ready = false;
            if (ready) pick = i;
        }
        if (pick < 0) pick = first_free;
        taken[pick] = true;
        order[k] = pick;
    }
    for (int k = 0; k < n; k++) sorted[k] = f[order[k]];
    memcpy(f, sorted, (size_t)n * sizeof *f);

    free(preferred); free(order); free(taken); free(after); free(sorted);
}

/* ---- emission ---- */

typedef struct {
    Toolpath *tp;
    const Config *cfg;
    double approach_z;            /* rapid descents stop here */
    double x, y, z;               /* current position */
} Emit;

static void emit(Emit *e, MoveKind kind, double x, double y, double z, double i, double j, double feed, int feature)
{
    Move m = { kind, x, y, z, i, j, feed, feature };
    LIST_PUSH(e->tp, m);
    e->x = x; e->y = y; e->z = z;
}

static void rapid(Emit *e, double x, double y, double z) { emit(e, MOVE_RAPID, x, y, z, 0, 0, 0, -1); }

/* A straight cutting move: feed_z when it goes down, feed_xy otherwise. Zero-length moves are dropped. */
static void feed_to(Emit *e, double x, double y, double z, int feature)
{
    if (x == e->x && y == e->y && z == e->z) return;
    emit(e, MOVE_FEED, x, y, z, 0, 0, z < e->z ? e->cfg->feed_z : e->cfg->feed_xy, feature);
}

static void arc_to(Emit *e, MoveKind kind, double x, double y, double z, double cx, double cy, int feature)
{
    emit(e, kind, x, y, z, cx - e->x, cy - e->y, z < e->z ? e->cfg->feed_z : e->cfg->feed_xy, feature);
}

static void retract(Emit *e)
{
    if (e->z < e->tp->safe_z) rapid(e, e->x, e->y, e->tp->safe_z);
}

/* To (x, y, z) on a feature's path: up to safe Z, across, rapid down to the approach height above
   the stock, then feed down. */
static void enter(Emit *e, double x, double y, double z, int feature)
{
    if (x != e->x || y != e->y) {
        retract(e);
        rapid(e, x, y, e->tp->safe_z);
    }
    if (e->z > e->approach_z) rapid(e, x, y, e->approach_z);
    feed_to(e, x, y, z, feature);
}

/* To (x, y, z) at a place that is already clear down to z_clear (cut by the depths before when
   cut_before, else never material): like enter(), but the rapid descent goes on to just above
   z_clear. Only for a 3D stock: on a plate no rapid ever ends below the stock top. */
static void enter_slot(Emit *e, double x, double y, double z, double z_clear, bool cut_before, int feature)
{
    if (x != e->x || y != e->y) {
        retract(e);
        rapid(e, x, y, e->tp->safe_z);
    }
    /* above a depth this feature cut itself the margin can be small: the machine repeats its own Z far
       better than the model knows where the stock's surface is */
    double stop = fmin(e->approach_z, z_clear + (cut_before ? REENTRY_HEIGHT : APPROACH_HEIGHT));
    if (e->z > stop) rapid(e, x, y, stop);
    feed_to(e, x, y, z, feature);
}

/* 3D stock: the layer's material to cut inside `within` that is still there when feature number idx
   is cut: what the features before it have cleared away is left out. Simplified: it only says where
   material is. */
static void material_left(const Layer *L, const Shape *within, const FeatureList *ordered, int idx, const Config *cfg,
                          Shape *out)
{
    Shape left;
    shape_intersection(&L->cut, within, &left);
    for (int j = 0; j < idx && !shape_is_empty(&left); j++) {
        const Feature *e = &ordered->items[j];
        if (!feature_clears_layer(e, L, cfg)) continue;
        Shape gone, rest;
        shape_offset(&e->region, cfg->tolerance, &gone);
        shape_difference(&left, &gone, &rest);
        shape_free(&gone);
        shape_free(&left);
        left = rest;
    }
    Shape solid;
    shape_open(&left, cfg->tolerance / 2, &solid);       /* what the subtraction left along the edges */
    shape_simplify(&solid, MATERIAL_EPS, out);
    shape_free(&left);
    shape_free(&solid);
}

/* Cutting levels from top down to bottom: one every `step`, the last exactly at bottom. */
static void pass_levels(double top, double bottom, double step, DoubleList *out)
{
    memset(out, 0, sizeof *out);
    for (int k = 1;; k++) {
        double z = top - k * step;
        if (z <= bottom + Z_EPS) break;
        LIST_PUSH(out, z);
    }
    LIST_PUSH(out, bottom);
}

/* ---- closed loops ---- */

/* A closed loop in travel order (no repeated closing point). */
typedef struct { double *xy; int n; } Loop;

static Loop loop_copy(const double *xy, int n, bool reverse)
{
    Loop l = { malloc((size_t)(n ? n : 1) * 2 * sizeof(double)), n };
    if (!l.xy) abort();
    for (int i = 0; i < n; i++) {
        int s = reverse ? n - 1 - i : i;
        l.xy[2 * i] = xy[2 * s];
        l.xy[2 * i + 1] = xy[2 * s + 1];
    }
    return l;
}

/* The point of the loop nearest (x, y): edge index (from vertex `edge` to the next) and the point. */
static double loop_nearest(const Loop *l, double x, double y, int *edge, double q[2])
{
    double best = INFINITY;
    *edge = 0; q[0] = 0; q[1] = 0;     /* an empty loop: INFINITY, and these */
    for (int i = 0; i < l->n; i++) {
        const double *a = &l->xy[2 * i], *b = &l->xy[2 * ((i + 1) % l->n)];
        double dx = b[0] - a[0], dy = b[1] - a[1], len2 = dx * dx + dy * dy;
        double t = len2 > 0 ? ((x - a[0]) * dx + (y - a[1]) * dy) / len2 : 0;
        t = t < 0 ? 0 : t > 1 ? 1 : t;
        double px = a[0] + t * dx, py = a[1] + t * dy, d = hypot(x - px, y - py);
        if (d < best) {
            best = d;
            *edge = i;
            /* the end points exactly, so that no near-zero move is emitted */
            if (t == 0) { q[0] = a[0]; q[1] = a[1]; }
            else if (t == 1) { q[0] = b[0]; q[1] = b[1]; }
            else { q[0] = px; q[1] = py; }
        }
    }
    return best;
}

/* The midpoint of the loop's longest edge. */
static void loop_longest_edge_middle(const Loop *l, int *edge, double q[2])
{
    double best = -1;
    for (int i = 0; i < l->n; i++) {
        const double *a = &l->xy[2 * i], *b = &l->xy[2 * ((i + 1) % l->n)];
        double len = hypot(b[0] - a[0], b[1] - a[1]);
        if (len > best) { best = len; *edge = i; q[0] = (a[0] + b[0]) / 2; q[1] = (a[1] + b[1]) / 2; }
    }
}

/* Once around the loop at the current Z, from the point q on edge `edge` (where the tool is) back to q. */
static void cut_loop(Emit *e, const Loop *l, int edge, const double q[2], int feature)
{
    for (int k = 1; k <= l->n; k++) {
        const double *p = &l->xy[2 * ((edge + k) % l->n)];
        feed_to(e, p[0], p[1], e->z, feature);
    }
    feed_to(e, q[0], q[1], e->z, feature);
}

/* ---- segment tests ---- */

static double cross2(double ax, double ay, double bx, double by) { return ax * by - ay * bx; }

/* True when the segment a-b stays inside the shape (its boundary included). The parameters where
   the segment meets any ring edge (crossings, vertices on it, collinear overlaps) split it into
   pieces that are each wholly inside or wholly outside; the midpoint of each piece decides. */
static bool segment_inside(const Shape *s, const double a[2], const double b[2])
{
    DoubleList ts = { 0 };
    LIST_PUSH(&ts, 0.0);
    LIST_PUSH(&ts, 1.0);
    double dx = b[0] - a[0], dy = b[1] - a[1], len2 = dx * dx + dy * dy;
    for (int r = 0; r < s->count && len2 > 0; r++) {
        const Ring *ring = &s->items[r];
        for (int i = 0; i < ring->n; i++) {
            const double *p = &ring->xy[2 * i], *q = &ring->xy[2 * ((i + 1) % ring->n)];
            double ex = q[0] - p[0], ey = q[1] - p[1], den = cross2(dx, dy, ex, ey);
            double px = p[0] - a[0], py = p[1] - a[1];
            if (fabs(den) > 1e-18) {
                double t = cross2(px, py, ex, ey) / den, u = cross2(px, py, dx, dy) / den;
                if (t > 0 && t < 1 && u >= -1e-12 && u <= 1 + 1e-12) LIST_PUSH(&ts, t);
            }
            /* edge end points lying on the segment */
            for (int k = 0; k < 2; k++) {
                const double *v = k ? q : p;
                double vx = v[0] - a[0], vy = v[1] - a[1], t = (vx * dx + vy * dy) / len2;
                if (t > 0 && t < 1 && fabs(cross2(dx, dy, vx, vy)) / sqrt(len2) <= 1e-9) LIST_PUSH(&ts, t);
            }
        }
    }
    qsort(ts.items, (size_t)ts.count, sizeof *ts.items, cmp_double);
    bool inside = true;
    for (int k = 0; k < ts.count && inside; k++) {
        double t = ts.items[k];
        for (int half = 0; half < 2 && inside; half++) {
            if (half) {
                if (k + 1 >= ts.count || ts.items[k + 1] - t <= 1e-12) continue;
                t = (t + ts.items[k + 1]) / 2;
            }
            double x = a[0] + t * dx, y = a[1] + t * dy;
            if (!shape_contains(s, x, y) && shape_boundary_distance(s, x, y) > 1e-6) inside = false;
        }
    }
    free(ts.items);
    return inside;
}

/* First parameter t in [0, 1] where a + t (b - a) is closer than `reach` to the segment p-q, or -1.
   The set of such points is the open capsule around p-q: a band along the edge and a disc at each end. */
static double capsule_entry(const double a[2], const double b[2], const double p[2], const double q[2], double reach)
{
    double dx = b[0] - a[0], dy = b[1] - a[1], best = INFINITY;
    /* discs */
    for (int k = 0; k < 2; k++) {
        const double *c = k ? q : p;
        double fx = a[0] - c[0], fy = a[1] - c[1];
        double A = dx * dx + dy * dy, B = 2 * (fx * dx + fy * dy), C = fx * fx + fy * fy - reach * reach;
        if (C < 0) return 0;
        if (A == 0) continue;
        double disc = B * B - 4 * A * C;
        if (disc <= 0) continue;
        double t1 = (-B - sqrt(disc)) / (2 * A), t2 = (-B + sqrt(disc)) / (2 * A);
        if (t2 <= 0 || t1 >= 1) continue;
        if (t1 < best) best = t1 < 0 ? 0 : t1;
    }
    /* band: 0 < u < len and |v| < reach in the edge's frame */
    double ex = q[0] - p[0], ey = q[1] - p[1], len = hypot(ex, ey);
    if (len > 0) {
        ex /= len; ey /= len;
        double u0 = (a[0] - p[0]) * ex + (a[1] - p[1]) * ey, du = dx * ex + dy * ey;
        double v0 = cross2(ex, ey, a[0] - p[0], a[1] - p[1]), dv = cross2(ex, ey, dx, dy);
        double lo = 0, hi = 1;
        double bounds[2][3] = { { u0, du, 0 }, { v0, dv, 0 } };
        double lims[2][2] = { { 0, len }, { -reach, reach } };
        for (int k = 0; k < 2 && lo < hi; k++) {
            double x0 = bounds[k][0], dxk = bounds[k][1];
            if (dxk == 0) {
                if (!(x0 > lims[k][0] && x0 < lims[k][1])) hi = lo;
                continue;
            }
            double ta = (lims[k][0] - x0) / dxk, tb = (lims[k][1] - x0) / dxk;
            if (ta > tb) { double t = ta; ta = tb; tb = t; }
            if (ta > lo) lo = ta;
            if (tb < hi) hi = tb;
        }
        if (lo < hi && lo < best) best = lo;
    }
    return best == INFINITY ? -1 : best;
}

/* The first point of segment a-b closer than `reach` to the region `s` (inside it counts), if any.
   Distance-based, so a segment passing exactly through polygon vertices is not missed. */
static bool segment_first_hit(const Shape *s, double reach, const double a[2], const double b[2], double hit[2])
{
    double best = shape_contains(s, a[0], a[1]) ? 0 : INFINITY;
    for (int r = 0; r < s->count && best > 0; r++) {
        const Ring *ring = &s->items[r];
        for (int i = 0; i < ring->n; i++) {
            double t = capsule_entry(a, b, &ring->xy[2 * i], &ring->xy[2 * ((i + 1) % ring->n)], reach);
            if (t >= 0 && t < best) best = t;
        }
    }
    if (best == INFINITY) return false;
    hit[0] = a[0] + best * (b[0] - a[0]);
    hit[1] = a[1] + best * (b[1] - a[1]);
    return true;
}

/* ---- features ---- */

static double cut_bottom(const Feature *f, const Config *cfg)
{
    return f->through ? f->z_bottom - cfg->through_extra : f->z_bottom;
}

/* Pecks at the centre, retracting to 1 mm above the feature after each pass. */
static void cut_drill(Emit *e, const Feature *f, int idx, const DoubleList *levels)
{
    double up = fmin(f->z_top + 1.0, e->tp->safe_z);
    enter(e, f->cx, f->cy, levels->items[0], idx);
    feed_to(e, f->cx, f->cy, up, idx);
    for (int k = 1; k < levels->count; k++) {
        feed_to(e, f->cx, f->cy, levels->items[k], idx);
        feed_to(e, f->cx, f->cy, up, idx);
    }
}

/* A helix of half-circle arcs, one turn per pass, then a flat circle at the bottom. */
static void cut_bore(Emit *e, const Feature *f, int idx, const DoubleList *levels)
{
    const Config *cfg = e->cfg;
    double R = (f->diameter - cfg->tool_diameter) / 2, cx = f->cx, cy = f->cy;
    MoveKind kind = cfg->direction == DIR_CLIMB ? MOVE_ARC_CCW : MOVE_ARC_CW;
    enter(e, cx + R, cy, f->z_top, idx);
    for (int k = 0; k < levels->count; k++) {
        double z = levels->items[k];
        arc_to(e, kind, cx - R, cy, (e->z + z) / 2, cx, cy, idx);
        arc_to(e, kind, cx + R, cy, z, cx, cy, idx);
    }
    arc_to(e, kind, cx - R, cy, e->z, cx, cy, idx);
    arc_to(e, kind, cx + R, cy, e->z, cx, cy, idx);
}

/* The target outline grown by the tool radius, where it borders the material. Closed loops are cut
   at every depth without leaving the cut; an open piece is cut one way per depth and re-entered
   from safe Z. */
static void cut_contour(Emit *e, const Feature *f, int idx, const DoubleList *levels)
{
    const Config *cfg = e->cfg;
    double r = tool_radius(cfg);
    Shape grown, clip;
    shape_offset(&f->keepout, r, &grown);
    shape_offset(&f->region, r + cfg->tolerance, &clip);
    PolylineList pieces;
    shape_clip_rings(&grown, &clip, &pieces);
    shape_free(&grown);
    shape_free(&clip);

    /* The grown keepout's rings have the kept part (the target, not the waste) on their left; climb
       wants the kept part on the right, so it reverses them. */
    bool reverse = cfg->direction == DIR_CLIMB;
    bool *done = calloc((size_t)(pieces.count ? pieces.count : 1), sizeof *done);
    if (!done) abort();
    for (int left = pieces.count; left > 0; left--) {
        /* Nearest piece start from where the tool is. */
        int best = -1, edge = 0;
        double best_d = INFINITY, q[2] = { 0, 0 };
        Loop best_loop = { NULL, 0 };
        for (int i = 0; i < pieces.count; i++) {
            if (done[i]) continue;
            const Polyline *p = &pieces.items[i];
            Loop l = loop_copy(p->xy, p->n, reverse);
            int ed = 0;
            double s[2] = { l.xy[0], l.xy[1] };
            if (p->closed) loop_longest_edge_middle(&l, &ed, s);
            double d = hypot(s[0] - e->x, s[1] - e->y);
            if (d < best_d) {
                free(best_loop.xy);
                best_d = d; best = i; best_loop = l; edge = ed; q[0] = s[0]; q[1] = s[1];
            } else {
                free(l.xy);
            }
        }
        done[best] = true;
        const Loop *l = &best_loop;
        if (pieces.items[best].closed) {
            enter(e, q[0], q[1], levels->items[0], idx);
            for (int k = 0; k < levels->count; k++) {
                feed_to(e, q[0], q[1], levels->items[k], idx);
                cut_loop(e, l, edge, q, idx);
            }
        } else {
            for (int k = 0; k < levels->count; k++) {
                enter(e, l->xy[0], l->xy[1], levels->items[k], idx);
                for (int i = 1; i < l->n; i++) feed_to(e, l->xy[2 * i], l->xy[2 * i + 1], e->z, idx);
                retract(e);
            }
        }
        retract(e);
        free(best_loop.xy);
    }
    free(done);
    polylinelist_free(&pieces);
}

/* Moves the tool from where it is to q at depth z inside a pocket: across the cleared floor when
   the straight line stays among the allowed tool positions, else out through safe Z and back down;
   with `fast` (a 3D stock) the descent is rapid as far as the depth before (z_clear), which the
   whole pocket has been cleared to. */
static void pocket_link(Emit *e, const Shape *allowed, const double q[2], double z, double z_clear, bool fast,
                        bool cut_before, int idx, bool first)
{
    double here[2] = { e->x, e->y };
    if (!first && segment_inside(allowed, here, q)) {
        feed_to(e, q[0], q[1], e->z, idx);
        feed_to(e, q[0], q[1], z, idx);
        return;
    }
    retract(e);
    if (fast) enter_slot(e, q[0], q[1], z, z_clear, cut_before, idx);
    else enter(e, q[0], q[1], z, idx);
}

/* One stage of a pocket in a 3D stock, at depth z: only the stretches of its rings that pass material
   (`grown` is the material of this depth grown by the tool radius), nearest first. A ring that is
   all in material is cut whole, from its point nearest the tool. */
static void cut_pocket_pieces(Emit *e, const Shape *stage, const Shape *grown, const Shape *allowed, bool reverse,
                              double z, double z_clear, bool cut_before, int idx, bool *first)
{
    PolylineList pieces;
    shape_clip_rings(stage, grown, &pieces);
    bool *done = calloc((size_t)(pieces.count ? pieces.count : 1), sizeof *done);
    if (!done) abort();
    for (int left = pieces.count; left > 0; left--) {
        int best = -1, best_edge = 0;
        double best_d = INFINITY, best_q[2] = { 0, 0 };
        for (int i = 0; i < pieces.count; i++) {
            const Polyline *p = &pieces.items[i];
            if (done[i] || p->n < 2) continue;
            Loop l = loop_copy(p->xy, p->n, reverse);
            int edge = 0;
            double q[2] = { l.xy[0], l.xy[1] }, d;
            if (p->closed) d = loop_nearest(&l, e->x, e->y, &edge, q);
            else d = hypot(q[0] - e->x, q[1] - e->y);
            free(l.xy);
            if (d < best_d) { best_d = d; best = i; best_edge = edge; best_q[0] = q[0]; best_q[1] = q[1]; }
        }
        if (best < 0) break;
        done[best] = true;
        const Polyline *p = &pieces.items[best];
        Loop l = loop_copy(p->xy, p->n, reverse);
        pocket_link(e, allowed, best_q, z, z_clear, true, cut_before, idx, *first);
        *first = false;
        if (p->closed) cut_loop(e, &l, best_edge, best_q, idx);
        else for (int i = 1; i < l.n; i++) feed_to(e, l.xy[2 * i], l.xy[2 * i + 1], e->z, idx);
        free(l.xy);
    }
    free(done);
    polylinelist_free(&pieces);
}

/* At every depth: the offsets of the allowed tool-centre area from the innermost outwards, then its
   boundary as the finishing ring. The tool centre may be anywhere within a tool radius of the region
   that is the region itself or empty space (a hole or the outside of the stock), and no closer than
   a tool radius to the keepout. Empty space counts so that a region narrower than the tool beside
   it, such as a counterbore around a hole the stock already has, is still cut. The region is grown
   by the tolerance before the rest of the stock is taken away, because its edge follows the stock's
   only within the tolerance.
   In a 3D stock the material is not at every height: at each depth only the stretches of ring that
   pass some of it (between this depth and the one before) are cut. */
static void cut_pocket(Emit *e, const Layers *layers, const FeatureList *ordered, int idx, const DoubleList *levels)
{
    const Feature *f = &ordered->items[idx];
    const Config *cfg = e->cfg;
    double r = tool_radius(cfg), step = cfg->stepover * cfg->tool_diameter;
    Shape grown, c0, near, own, other, reachable;
    shape_offset(&f->region, r, &near);
    shape_offset(&f->region, cfg->tolerance, &own);
    shape_difference(&f->material, &own, &other);
    shape_difference(&near, &other, &reachable);
    shape_offset(&f->keepout, r, &grown);
    shape_difference(&reachable, &grown, &c0);
    shape_free(&near); shape_free(&own); shape_free(&other); shape_free(&reachable);
    shape_free(&grown);
    if (shape_is_empty(&c0)) { shape_free(&c0); return; }

    ShapeList stages = { 0 };       /* innermost first, c0 last */
    ShapeList offsets = { 0 };
    for (int k = 1;; k++) {
        Shape s;
        shape_offset(&c0, -k * step, &s);
        if (shape_is_empty(&s)) { shape_free(&s); break; }
        LIST_PUSH(&offsets, s);
    }
    for (int k = offsets.count - 1; k >= 0; k--) LIST_PUSH(&stages, offsets.items[k]);
    LIST_PUSH(&stages, c0);
    free(offsets.items);

    /* Shape rings keep their inside on the left, so the walls (and islands) are on the right: climb as is. */
    bool reverse = cfg->direction != DIR_CLIMB;
    bool first = true;
    Shape within;                   /* 3D stock: where material matters to this pocket */
    memset(&within, 0, sizeof within);
    if (layers->stock_is_3d) shape_offset(&f->region, cfg->tool_diameter + cfg->tolerance, &within);
    for (int lv = 0; lv < levels->count; lv++) {
        double z = levels->items[lv], z_prev = lv ? levels->items[lv - 1] : f->z_top;
        Shape grown;                /* 3D stock: the material of this depth, grown by the tool radius */
        memset(&grown, 0, sizeof grown);
        if (layers->stock_is_3d) {
            Shape material = { 0 };
            for (int i = 0; i < layers->count; i++) {
                const Layer *L = &layers->items[i];
                if (L->z_top <= z + Z_EPS || L->z_bottom >= z_prev - Z_EPS || shape_is_empty(&L->cut)) continue;
                Shape part;
                material_left(L, &within, ordered, idx, cfg, &part);
                shape_union_into(&material, &part);
                shape_free(&part);
            }
            shape_offset(&material, r + cfg->tolerance, &grown);
            shape_free(&material);
            if (shape_is_empty(&grown)) continue;      /* nothing to cut at this depth */
        }
        for (int s = 0; s < stages.count; s++) {
            const Shape *st = &stages.items[s];
            if (layers->stock_is_3d) {
                cut_pocket_pieces(e, st, &grown, &c0, reverse, z, z_prev, lv > 0, idx, &first);
                continue;
            }
            bool *done = calloc((size_t)st->count, sizeof *done);
            if (!done) abort();
            for (int left = st->count; left > 0; left--) {
                int best = -1, edge = 0;
                double best_d = INFINITY, q[2] = { 0, 0 };
                for (int i = 0; i < st->count; i++) {
                    if (done[i]) continue;
                    Loop l = { st->items[i].xy, st->items[i].n };
                    int ed = 0;
                    double p[2] = { 0, 0 }, d = loop_nearest(&l, e->x, e->y, &ed, p);
                    if (d < best_d) { best_d = d; best = i; edge = ed; q[0] = p[0]; q[1] = p[1]; }
                }
                if (best < 0) break;         /* only empty rings are left */
                done[best] = true;
                const Ring *ring = &st->items[best];
                Loop l = loop_copy(ring->xy, ring->n, reverse);
                if (reverse) edge = ring->n - 2 - edge < 0 ? ring->n - 1 : ring->n - 2 - edge;
                pocket_link(e, &c0, q, z, z_prev, layers->stock_is_3d, lv > 0, idx, first);
                first = false;
                cut_loop(e, &l, edge, q, idx);
                free(l.xy);
            }
            free(done);
        }
        shape_free(&grown);
    }
    retract(e);
    shape_free(&within);
    for (int s = 0; s < stages.count; s++) shape_free(&stages.items[s]);
    free(stages.items);
}

/* ---- slopes ---- */

#define SLOPE_SAMPLE 0.05        /* mm between tool-height samples along a path */
#define SLOPE_Z_EPS 1e-3         /* mm: a sample this close to the line through its neighbours is dropped */
#define SLOPE_MIN_STEP 0.05      /* mm: passes are never closer than this */

typedef struct { double x, y, z; } P3;
typedef struct { P3 *items; int count, cap; } Path3;
typedef struct { Path3 *items; int count, cap; } Path3List;

static void path3list_free(Path3List *l)
{
    for (int i = 0; i < l->count; i++) free(l->items[i].items);
    free(l->items);
    memset(l, 0, sizeof *l);
}

/* The Z of the tool tip when the tool, centred at (x, y), rests on the surface; the feature's bottom
   where the tool is clear of it. */
static double slope_height(const Feature *f, double r, double x, double y)
{
    double h = surface_tool_height(f->surface, x, y, r);
    return h > f->z_bottom ? h : f->z_bottom;
}

/* A straight cutting move in space. Going down, the feed is lowered until its vertical part is no
   more than feed_z. */
static void slope_feed(Emit *e, double x, double y, double z, int feature)
{
    if (x == e->x && y == e->y && z == e->z) return;
    double feed = e->cfg->feed_xy, drop = e->z - z;
    if (drop > 0) {
        double len = sqrt((x - e->x) * (x - e->x) + (y - e->y) * (y - e->y) + drop * drop);
        feed = fmin(feed, floor(e->cfg->feed_z * len / drop));
        if (feed < 1) feed = 1;
    }
    emit(e, MOVE_FEED, x, y, z, 0, 0, feed, feature);
}

/* Marks the samples between i0 and i1 that the straight line through the kept ones misses by more
   than SLOPE_Z_EPS in Z. The samples are evenly spaced. */
static void keep_bends(const P3 *p, int i0, int i1, bool *keep)
{
    int worst = -1;
    double worst_d = SLOPE_Z_EPS;
    for (int i = i0 + 1; i < i1; i++) {
        double line = p[i0].z + (p[i1].z - p[i0].z) * (i - i0) / (i1 - i0), d = fabs(p[i].z - line);
        if (d > worst_d) { worst_d = d; worst = i; }
    }
    if (worst < 0) return;
    keep[worst] = true;
    keep_bends(p, i0, worst, keep);
    keep_bends(p, worst, i1, keep);
}

/* Appends the tool-tip path over the straight segment a-b of tool centres: the tool height sampled
   every SLOPE_SAMPLE (closer on a steep surface), without the samples a straight move reproduces. Between two samples the tool
   moves in a straight line, which is only safe while the height changes as gently as the surface
   slopes (`steepest`). Where it jumps (the tool's disc gains or loses a higher bit of surface, as
   beside a hole) the lower sample is raised to the higher one, and where the disc is clear of the
   surface the tool keeps the height it had. The first point is left out when the path already ends
   there. */
static void path_add_segment(Path3 *out, const Feature *f, double r, double steepest, const double a[2],
                             const double b[2])
{
    double len = hypot(b[0] - a[0], b[1] - a[1]);
    /* where the disc comes over an edge of the surface the height bends sharply: the steeper the
       surface, the closer the samples */
    int n = (int)ceil(len / (SLOPE_SAMPLE / fmin(8, fmax(1, 2 * steepest))));
    if (n < 1) n = 1;
    P3 *p = malloc((size_t)(n + 1) * sizeof *p);
    double *h = malloc((size_t)(n + 1) * sizeof *h);
    bool *keep = calloc((size_t)(n + 1), sizeof *keep);
    if (!p || !h || !keep) abort();
    for (int i = 0; i <= n; i++) {
        double t = (double)i / n;
        p[i].x = i == n ? b[0] : a[0] + t * (b[0] - a[0]);
        p[i].y = i == n ? b[1] : a[1] + t * (b[1] - a[1]);
        h[i] = surface_tool_height(f->surface, p[i].x, p[i].y, r);
    }
    /* clear of the surface: the height of the nearer side that is not, the higher one in between */
    for (int i = 0; i <= n; i++) {
        if (!isinf(h[i])) continue;
        int j = i;
        while (j <= n && isinf(h[j])) j++;
        double before = i > 0 ? h[i - 1] : -INFINITY, after = j <= n ? h[j] : -INFINITY;
        double fill = fmax(before, after);
        if (isinf(fill)) fill = f->z_bottom;
        for (int k = i; k < j; k++) h[k] = fill;
        i = j - 1;
    }
    double jump = 2 * steepest * len / n + Z_EPS;
    for (int i = 0; i <= n; i++) {
        double z = h[i];
        if (i > 0 && h[i - 1] - h[i] > jump) z = fmax(z, h[i - 1]);
        if (i < n && h[i + 1] - h[i] > jump) z = fmax(z, h[i + 1]);
        p[i].z = fmax(z, f->z_bottom);
    }
    free(h);
    keep[0] = keep[n] = true;
    keep_bends(p, 0, n, keep);
    for (int i = 0; i <= n; i++) {
        if (!keep[i]) continue;
        if (i == 0 && out->count) {
            const P3 *last = &out->items[out->count - 1];
            if (last->x == p[0].x && last->y == p[0].y) continue;
        }
        LIST_PUSH(out, p[i]);
    }
    free(p);
    free(keep);
}

/* What one depth level cuts along a tool-tip path: the stretches where the surface lies below the
   previous level (above it the earlier levels already reached the surface), followed at the surface
   or at this level's Z, whichever is higher. One run per stretch. */
static void level_runs(const Path3 *path, double z_prev, double z, Path3List *out)
{
    memset(out, 0, sizeof *out);
    double limit = z_prev - Z_EPS;
    Path3 *run = NULL;
    for (int i = 0; i + 1 < path->count; i++) {
        const P3 *a = &path->items[i], *b = &path->items[i + 1];
        if (a->z >= limit && b->z >= limit) { run = NULL; continue; }
        double t0 = a->z < limit ? 0 : (a->z - limit) / (a->z - b->z);
        double t1 = b->z < limit ? 1 : (limit - a->z) / (b->z - a->z);
        double ts[3] = { t0, t1, t1 };
        int nt = 2;
        if ((a->z - z) * (b->z - z) < 0) {
            double tc = (z - a->z) / (b->z - a->z);
            if (tc > t0 && tc < t1) { ts[1] = tc; nt = 3; }
        }
        if (!(run && t0 == 0)) {
            Path3 fresh = { 0 };
            LIST_PUSH(out, fresh);
            run = &out->items[out->count - 1];
        }
        for (int k = 0; k < nt; k++) {
            double t = ts[k];
            P3 q = { a->x + t * (b->x - a->x), a->y + t * (b->y - a->y), fmax(a->z + t * (b->z - a->z), z) };
            if (t == 0) q = (P3){ a->x, a->y, fmax(a->z, z) };
            if (t == 1) q = (P3){ b->x, b->y, fmax(b->z, z) };
            if (k == 0 && run->count) continue;           /* the previous piece ended here */
            LIST_PUSH(run, q);
        }
        if (t1 < 1) run = NULL;
    }
}

/* The height of the ridge left between two passes `step` apart, at most, on these triangles: across
   the passes a flat tool leaves a stair of the slope times the step; along them only the sag of its
   round edge. */
static double slope_ridge(const SlopeTri *tri, int count, const double d[2], double r, double step)
{
    double sag = r - sqrt(fmax(0, r * r - step * step / 4)), worst = 0;
    for (int i = 0; i < count; i++) {
        const SlopeTri *t = &tri[i];
        double along = fabs(t->gx * d[0] + t->gy * d[1]), across = fabs(t->gy * d[0] - t->gx * d[1]);
        worst = fmax(worst, across * step + along * sag);
    }
    return worst;
}

/* The widest distance between passes, up to the pocket stepover, whose ridges stay within the
   finishing precision; never below SLOPE_MIN_STEP, even when that leaves higher ridges. */
static double slope_step(const SlopeTri *tri, int count, const double d[2], double r, const Config *cfg)
{
    double hi = cfg->stepover * cfg->tool_diameter, lo = 0;
    if (slope_ridge(tri, count, d, r, hi) <= FINISH_PRECISION) return hi;
    for (int k = 0; k < 40; k++) {
        double mid = (lo + hi) / 2;
        if (slope_ridge(tri, count, d, r, mid) <= FINISH_PRECISION) lo = mid; else hi = mid;
    }
    return fmin(fmax(lo, SLOPE_MIN_STEP), cfg->stepover * cfg->tool_diameter);
}

/* Parallel passes over one connected area of tool positions. */
typedef struct {
    Path3List passes;             /* line by line, each line's passes in order along it */
    int *line_start;              /* nlines + 1 indices into passes */
    int nlines;
    double spacing;               /* between lines */
} PassSet;
typedef struct { PassSet *items; int count, cap; } PassSetList;

static void pass_set_free(PassSet *ps)
{
    path3list_free(&ps->passes);
    free(ps->line_start);
    memset(ps, 0, sizeof *ps);
}

/* Lines along d, at most `step` apart, clipped to the area by the crossings of its ring edges
   (even-odd), in the frame u = along d, v = across it. */
static void pass_set_build(PassSet *ps, const Shape *area, const Feature *f, double r, double steepest,
                           const double d[2], double step)
{
    memset(ps, 0, sizeof *ps);
    double vmin = INFINITY, vmax = -INFINITY;
    int nedges = 0;
    for (int k = 0; k < area->count; k++) {
        nedges += area->items[k].n;
        for (int i = 0; i < area->items[k].n; i++) {
            double v = -area->items[k].xy[2 * i] * d[1] + area->items[k].xy[2 * i + 1] * d[0];
            vmin = fmin(vmin, v);
            vmax = fmax(vmax, v);
        }
    }
    if (nedges == 0) { vmin = vmax = 0; }
    ps->nlines = (int)ceil((vmax - vmin) / step - 1e-9);
    if (ps->nlines < 1) ps->nlines = 1;
    ps->spacing = (vmax - vmin) / ps->nlines;
    ps->line_start = calloc((size_t)ps->nlines + 1, sizeof *ps->line_start);
    double *us = malloc((size_t)(nedges ? nedges : 1) * sizeof *us);
    if (!ps->line_start || !us) abort();
    for (int li = 0; li < ps->nlines; li++) {
        double v = vmin + (li + 0.5) * ps->spacing;
        int n = 0;
        ps->line_start[li] = ps->passes.count;
        for (int k = 0; k < area->count; k++) {
            const Ring *ring = &area->items[k];
            for (int i = 0; i < ring->n; i++) {
                const double *a = &ring->xy[2 * i], *b = &ring->xy[2 * ((i + 1) % ring->n)];
                double va = -a[0] * d[1] + a[1] * d[0], vb = -b[0] * d[1] + b[1] * d[0];
                if ((va <= v) == (vb <= v)) continue;
                double ua = a[0] * d[0] + a[1] * d[1], ub = b[0] * d[0] + b[1] * d[1];
                us[n++] = ua + (v - va) * (ub - ua) / (vb - va);
            }
        }
        qsort(us, (size_t)n, sizeof *us, cmp_double);
        for (int k = 0; k + 1 < n; k += 2) {
            if (us[k + 1] - us[k] < 1e-6) continue;
            double a[2] = { us[k] * d[0] - v * d[1], us[k] * d[1] + v * d[0] };
            double b[2] = { us[k + 1] * d[0] - v * d[1], us[k + 1] * d[1] + v * d[0] };
            Path3 pass = { 0 };
            path_add_segment(&pass, f, r, steepest, a, b);
            LIST_PUSH(&ps->passes, pass);
        }
    }
    ps->line_start[ps->nlines] = ps->passes.count;
    free(us);
}

#define SLOPE_BINS 12             /* fall-line directions are grouped in sectors of 180 / SLOPE_BINS degrees */

/* The passes for a surface. A flat tool leaves far smaller ridges moving along a slope than across
   it, so the triangles are grouped by the direction they fall in (opposite directions are the same
   line), and each group gets its own passes, along its mean fall line, over the tool positions that
   reach it: within a tool radius of its triangles, inside the allowed area, one set per connected
   piece. A plain ramp is one group; a chamfer all round a part is two, with two pieces each. */
static void slope_pass_sets(const Feature *f, const Shape *allowed, double r, double steepest, const Config *cfg,
                            PassSetList *out)
{
    const SlopeSurface *sf = f->surface;
    memset(out, 0, sizeof *out);
    SlopeTri *tri = malloc((size_t)(sf->count ? sf->count : 1) * sizeof *tri);
    if (!tri) abort();
    for (int bin = 0; bin < SLOPE_BINS; bin++) {
        int n = 0;
        double c2 = 0, s2 = 0;
        Mesh m;
        memset(&m, 0, sizeof m);
        for (int i = 0; i < sf->count; i++) {
            const SlopeTri *t = &sf->tri[i];
            double angle = atan2(t->gy, t->gx);
            if (angle < 0) angle += PI;
            /* sectors centred on 0, 15, 30... degrees: faces that fall along X or Y share one */
            int b = (int)floor(angle / (PI / SLOPE_BINS) + 0.5) % SLOPE_BINS;
            if (b != bin) continue;
            double area = fabs(cross2(t->p[1][0] - t->p[0][0], t->p[1][1] - t->p[0][1],
                                      t->p[2][0] - t->p[0][0], t->p[2][1] - t->p[0][1])) / 2;
            c2 += area * cos(2 * angle);
            s2 += area * sin(2 * angle);
            tri[n++] = *t;
            m.v = realloc(m.v, (size_t)(m.nv + 3) * sizeof *m.v);
            m.t = realloc(m.t, (size_t)(m.nt + 1) * sizeof *m.t);
            if (!m.v || !m.t) abort();
            for (int k = 0; k < 3; k++) {
                memcpy(m.v[m.nv + k], t->p[k], sizeof m.v[0]);
                m.t[m.nt][k] = m.nv + k;
            }
            m.nv += 3;
            m.nt++;
        }
        if (n == 0) continue;
        double mean = atan2(s2, c2) / 2, d[2] = { cos(mean), sin(mean) };
        double step = slope_step(tri, n, d, r, cfg);
        Shape foot, near, area;
        ShapeList pieces;
        shape_from_triangles_xy(&m, &foot);
        mesh_free(&m);
        shape_offset(&foot, r, &near);
        shape_intersection(&near, allowed, &area);
        shape_split(&area, &pieces);
        shape_free(&foot);
        shape_free(&near);
        shape_free(&area);
        for (int k = 0; k < pieces.count; k++) {
            PassSet ps;
            pass_set_build(&ps, &pieces.items[k], f, r, steepest, d, step);
            if (ps.passes.count) LIST_PUSH(out, ps); else pass_set_free(&ps);
        }
        shapelist_free(&pieces);
    }
    free(tri);
}

/* Cuts one run, entering from where the tool is: straight across at the highest tool height on the
   way when the start is near and the way stays among the allowed tool positions, else through safe Z. */
static void slope_run(Emit *e, const Shape *allowed, const Feature *f, const Path3 *run, bool reversed,
                      double reach, int idx, bool *first)
{
    int n = run->count;
    if (n < 2) return;
    double r = tool_radius(e->cfg);
    const P3 *s = &run->items[reversed ? n - 1 : 0];
    double here[2] = { e->x, e->y }, q[2] = { s->x, s->y }, len = hypot(q[0] - here[0], q[1] - here[1]);
    if (!*first && e->z < e->tp->safe_z && len <= reach && segment_inside(allowed, here, q)) {
        double top = fmax(e->z, s->z);
        int m = (int)ceil(len / SLOPE_SAMPLE);
        for (int k = 1; k < m; k++) {
            double t = (double)k / m;
            top = fmax(top, slope_height(f, r, here[0] + t * (q[0] - here[0]), here[1] + t * (q[1] - here[1])));
        }
        slope_feed(e, e->x, e->y, top, idx);
        slope_feed(e, q[0], q[1], top, idx);
        slope_feed(e, q[0], q[1], s->z, idx);
    } else {
        retract(e);
        enter(e, q[0], q[1], s->z, idx);
    }
    *first = false;
    for (int k = 1; k < n; k++) {
        const P3 *p = &run->items[reversed ? n - 1 - k : k];
        slope_feed(e, p->x, p->y, p->z, idx);
    }
}

/* A sloped surface, cut with the flat end of the tool. The tool centre may be anywhere within a tool
   radius of the region and no closer than that to the walls around it; its tip follows the highest
   surface point under the tool, so it never cuts into the surface. At every depth level: straight
   passes along the slope, back and forth, then the boundary of the allowed area, which cleans the
   walls. A level only cuts where the surface is still below the level before it. */
static void cut_slope(Emit *e, const Feature *f, int idx, const DoubleList *levels)
{
    const Config *cfg = e->cfg;
    const SlopeSurface *sf = f->surface;
    double r = tool_radius(cfg);
    Shape near, grown, c0;
    shape_offset(&f->region, r, &near);
    shape_offset(&f->keepout, r, &grown);
    shape_difference(&near, &grown, &c0);
    shape_free(&near);
    shape_free(&grown);
    if (shape_is_empty(&c0)) { shape_free(&c0); return; }

    double steepest = 0;
    for (int i = 0; i < sf->count; i++) steepest = fmax(steepest, hypot(sf->tri[i].gx, sf->tri[i].gy));
    PassSetList sets;
    slope_pass_sets(f, &c0, r, steepest, cfg, &sets);

    /* Shape rings keep their inside on the left, so the walls are on the right: climb as is. */
    Path3List rings = { 0 };
    for (int k = 0; k < c0.count; k++) {
        const Ring *ring = &c0.items[k];
        if (ring->n < 2) continue;
        Loop l = loop_copy(ring->xy, ring->n, cfg->direction != DIR_CLIMB);
        Path3 path = { 0 };
        for (int i = 0; i < l.n; i++)
            path_add_segment(&path, f, r, steepest, &l.xy[2 * i], &l.xy[2 * ((i + 1) % l.n)]);
        free(l.xy);
        LIST_PUSH(&rings, path);
    }

    bool first = true;
    for (int lv = 0; lv < levels->count; lv++) {
        double z = levels->items[lv], z_prev = lv ? levels->items[lv - 1] : f->z_top;
        for (int si = 0; si < sets.count; si++) {
            const PassSet *ps = &sets.items[si];
            double reach = fmax(2 * cfg->tool_diameter, 3 * ps->spacing);
            for (int k = 0; k < ps->nlines; k++) {
                int li = lv % 2 ? ps->nlines - 1 - k : k;
                bool reversed = (li + lv) % 2;
                int n = ps->line_start[li + 1] - ps->line_start[li];
                for (int j = 0; j < n; j++) {
                    const Path3 *pass = &ps->passes.items[ps->line_start[li] + (reversed ? n - 1 - j : j)];
                    Path3List runs;
                    level_runs(pass, z_prev, z, &runs);
                    for (int q = 0; q < runs.count; q++)
                        slope_run(e, &c0, f, &runs.items[reversed ? runs.count - 1 - q : q], reversed, reach, idx,
                                  &first);
                    path3list_free(&runs);
                }
            }
        }
        for (int k = 0; k < rings.count; k++) {
            Path3List runs;
            level_runs(&rings.items[k], z_prev, z, &runs);
            for (int q = 0; q < runs.count; q++)
                slope_run(e, &c0, f, &runs.items[q], false, 2 * cfg->tool_diameter, idx, &first);
            path3list_free(&runs);
        }
    }
    retract(e);
    for (int si = 0; si < sets.count; si++) pass_set_free(&sets.items[si]);
    free(sets.items);
    path3list_free(&rings);
    shape_free(&c0);
}

/* ---- through cuts in a 3D stock ---- */


/* The index of the lowest layer whose top is above z: the tool tip at z has the material of the
   layers up to that one beside it. -1 when z is at or above the stock top. */
static int layer_above(const Layers *layers, double z)
{
    int li = -1;
    for (int i = 0; i < layers->count && layers->items[i].z_top > z + Z_EPS; i++) li = i;
    return li;
}

/* Cuts one piece of an outline at depth z and records it in `cut`. A closed piece starts in the
   middle of its longest edge. */
static void cut_piece(Emit *e, const Polyline *p, bool reverse, double z, double z_clear, bool cut_before, int idx,
                      SegList *cut)
{
    Loop l = loop_copy(p->xy, p->n, reverse);
    if (l.n >= 2) {
        if (p->closed) {
            int edge = 0;
            double q[2] = { l.xy[0], l.xy[1] };
            loop_longest_edge_middle(&l, &edge, q);
            enter_slot(e, q[0], q[1], z, z_clear, cut_before, idx);
            cut_loop(e, &l, edge, q, idx);
        } else {
            enter_slot(e, l.xy[0], l.xy[1], z, z_clear, cut_before, idx);
            for (int i = 1; i < l.n; i++) feed_to(e, l.xy[2 * i], l.xy[2 * i + 1], e->z, idx);
        }
        for (int i = 0; i + (p->closed ? 0 : 1) < l.n; i++) {
            const double *a = &l.xy[2 * i], *b = &l.xy[2 * ((i + 1) % l.n)];
            Seg2 s = { a[0], a[1], b[0], b[1] };
            LIST_PUSH(cut, s);
        }
    }
    free(l.xy);
}

/* What cut_contour_3d works out before it cuts. Filled in this order: near and own, then
   through_layers, through_levels (it reads wall_area), through_outlines (it needs the final levels). */
typedef struct {
    const Layers *layers;
    const FeatureList *ordered;
    int idx;                      /* the feature being cut, in `ordered` */
    const Feature *f;
    const Config *cfg;
    Shape near;                   /* the region grown by the reach of everything below: walls farther off do not matter */
    Shape own;                    /* the region grown by the cutter's reach: material to cut in there is this cut's */
    double *wall_area;            /* per layer: area of the target above its bottom, inside `near` (it tells when the walls change) */
    Shape *part;                  /* per layer: the material to cut in `own` that is still there */
    DoubleList levels;            /* the depths, descending */
    int *wall;                    /* per depth: the layer whose keepout is the target above it, or -1 */
    int *outline;                 /* per depth: the first depth with the same walls, hence the same outline */
    Shape *grown;                 /* per depth that is its own outline: the walls grown by the tool radius */
} Through;

static void through_free(Through *t)
{
    for (int k = 0; k < t->levels.count; k++) shape_free(&t->grown[k]);
    for (int i = 0; i < t->layers->count; i++) shape_free(&t->part[i]);
    free(t->part);
    free(t->grown);
    free(t->wall);
    free(t->outline);
    free(t->wall_area);
    free(t->levels.items);
    shape_free(&t->near);
    shape_free(&t->own);
}

/* Per layer: how much target stands near the cut, and the material that is this cut's to take. */
static void through_layers(Through *t)
{
    const Layers *layers = t->layers;
    int n = layers->count;
    t->wall_area = malloc((size_t)(n ? n : 1) * sizeof *t->wall_area);
    t->part = calloc((size_t)(n ? n : 1), sizeof *t->part);
    if (!t->wall_area || !t->part) abort();
    double lo[2], hi[2];
    shape_bounds(&t->own, lo, hi);
    for (int i = 0; i < n; i++) {
        const Layer *L = &layers->items[i];
        Shape k;
        shape_intersection(&L->keepout, &t->near, &k);
        t->wall_area[i] = shape_area(&k);
        shape_free(&k);
        double a[2], b[2];
        shape_bounds(&L->cut, a, b);
        if (shape_is_empty(&L->cut) || a[0] > hi[0] || b[0] < lo[0] || a[1] > hi[1] || b[1] < lo[1]) continue;
        /* only used to tell where there is material: a coarse outline does, and is far cheaper to grow */
        material_left(L, &t->own, t->ordered, t->idx, t->cfg, &t->part[i]);
    }
}

/* The depths: one every depth_per_pass, plus the ledges that change the walls of this cut. */
static void through_levels(Through *t)
{
    const Layers *layers = t->layers;
    double tol = t->cfg->tolerance, bottom = cut_bottom(t->f, t->cfg);
    pass_levels(t->f->z_top, bottom, t->cfg->depth_per_pass, &t->levels);
    for (int k = 0; k < layers->stock3d.ledge_count; k++) {
        double z = layers->stock3d.ledges[k];
        if (z >= t->f->z_top - Z_EPS || z <= bottom + Z_EPS) continue;
        int above = layer_above(layers, z + tol), below = layer_above(layers, z - tol);
        if (below < 0 || (above >= 0 && t->wall_area[below] - t->wall_area[above] < 0.02)) continue;
        LIST_PUSH(&t->levels, z);
    }
    for (int i = 1; i < t->levels.count; i++)                 /* descending */
        for (int j = i; j > 0 && t->levels.items[j] > t->levels.items[j - 1]; j--) {
            double z = t->levels.items[j];
            t->levels.items[j] = t->levels.items[j - 1];
            t->levels.items[j - 1] = z;
        }
}

/* Per depth: the walls above it, and their grown outline where it differs from the depth before. */
static void through_outlines(Through *t)
{
    const Layers *layers = t->layers;
    double r = tool_radius(t->cfg);
    int n = t->levels.count;
    t->outline = malloc((size_t)(n ? n : 1) * sizeof *t->outline);
    t->wall = malloc((size_t)(n ? n : 1) * sizeof *t->wall);
    t->grown = calloc((size_t)(n ? n : 1), sizeof *t->grown);
    if (!t->wall || !t->outline || !t->grown) abort();
    for (int k = 0; k < n; k++) {
        t->wall[k] = layer_above(layers, t->levels.items[k]);
        t->outline[k] = k;
        if (k > 0 && t->wall[k] >= 0 && t->wall[k - 1] >= 0
            && (t->wall[k] == t->wall[k - 1] || fabs(t->wall_area[t->wall[k]] - t->wall_area[t->wall[k - 1]]) < 0.002))
            t->outline[k] = t->outline[k - 1];
        if (t->wall[k] < 0 || t->outline[k] != k) continue;
        Shape kn;
        shape_intersection(&layers->items[t->wall[k]].keepout, &t->near, &kn);
        shape_offset(&kn, r, &t->grown[k]);
        shape_free(&kn);
    }
}

/* The material this cut has to take between the depth before k and depth k. */
static void through_material(const Through *t, int k, Shape *out)
{
    double z = t->levels.items[k], z_prev = k ? t->levels.items[k - 1] : t->f->z_top;
    Shape material = { 0 };
    for (int i = 0; i < t->layers->count; i++) {
        const Layer *L = &t->layers->items[i];
        if (L->z_top <= z + Z_EPS || L->z_bottom >= z_prev - Z_EPS || shape_is_empty(&t->part[i])) continue;
        shape_union_into(&material, &t->part[i]);
    }
    memset(out, 0, sizeof *out);
    if (!shape_is_empty(&material)) shape_simplify(&material, MATERIAL_EPS, out);
    shape_free(&material);
}

/* At depth k, follows the outline held by depth g where `material` calls for it, nearest piece first,
   and takes what the cutter swept out of `material`. g is outline[k], this depth's own outline (held
   by an earlier depth when the walls have not changed since), or that of a deeper depth.
   This depth's own outline is followed wherever material is within the cutter's reach. A deeper one
   runs a hair further out, mostly through the kerf just cut: it is followed only where the cutter
   would take more than a fin off what is left. The fin goes with the deeper pass. */
static void through_follow(Emit *e, const Through *t, int k, int g, Shape *material)
{
    double r = tool_radius(t->cfg), tol = t->cfg->tolerance;
    double z = t->levels.items[k], z_prev = k ? t->levels.items[k - 1] : t->f->z_top;
    /* The grown outline's rings have the target on their left; climb wants it on the right. */
    bool reverse = t->cfg->direction == DIR_CLIMB;
    Shape clip;
    PolylineList pieces;
    bool own = g == t->outline[k];
    shape_offset(material, own ? r + tol : r - THIN_FIN, &clip);
    shape_clip_rings(&t->grown[g], &clip, &pieces);
    shape_free(&clip);
    SegList cut = { 0 };
    bool *done = calloc((size_t)(pieces.count ? pieces.count : 1), sizeof *done);
    if (!done) abort();
    for (int left = pieces.count; left > 0; left--) {
        int best = -1;
        double best_d = INFINITY;
        for (int i = 0; i < pieces.count; i++) {
            const Polyline *p = &pieces.items[i];
            if (done[i] || p->n < 2) continue;
            const double *s = reverse ? &p->xy[2 * (p->n - 1)] : p->xy;
            double d = hypot(s[0] - e->x, s[1] - e->y);
            if (d < best_d) { best_d = d; best = i; }
        }
        if (best < 0) break;
        done[best] = true;
        cut_piece(e, &pieces.items[best], reverse, z, z_prev, k > 0, t->idx, &cut);
    }
    free(done);
    polylinelist_free(&pieces);
    if (cut.count) {
        Shape swept, rest, solid;
        shape_from_swept_segments(&cut, r, &swept);
        shape_difference(material, &swept, &rest);
        shape_open(&rest, tol / 2, &solid);
        shape_free(&swept);
        shape_free(&rest);
        shape_free(material);
        shape_simplify(&solid, MATERIAL_EPS, material);
        shape_free(&solid);
    }
    seglist_free(&cut);
}

/* A cut that goes all the way through a 3D stock, along the outline of the target. Two things
   differ from a flat stock.
   The material is not at every height: at each depth only the stretches of outline that have
   material to cut beside them, between this depth and the one before, are followed.
   The target is not the same at every height either: at each depth the outline is that of the
   target above the tool tip. A part of the target that ends lower down is no wall up here, so the
   tool may pass over it; further down it is, and the outline steps away from it. Whatever a deeper
   outline will pass through is cleared at this depth as well, so that no pass ever takes more than
   depth_per_pass. Extra depths are added where the target has a horizontal face beside the cut: the
   pass that ends on a ledge is exactly at its height. */
static void cut_contour_3d(Emit *e, const Layers *layers, const FeatureList *ordered, int idx)
{
    Through t;
    memset(&t, 0, sizeof t);
    t.layers = layers;
    t.ordered = ordered;
    t.idx = idx;
    t.f = &ordered->items[idx];
    t.cfg = e->cfg;
    double r = tool_radius(t.cfg), tol = t.cfg->tolerance;
    shape_offset(&t.f->region, 2 * r + 4 * tol, &t.near);
    shape_offset(&t.f->region, r + tol, &t.own);       /* the cutter reaches a radius beyond the region */
    through_layers(&t);
    through_levels(&t);
    through_outlines(&t);

    for (int k = 0; k < t.levels.count; k++) {
        if (t.wall[k] < 0) continue;
        Shape material;
        through_material(&t, k, &material);
        /* this depth's outline, then each different outline of the depths below */
        for (int j = k; j < t.levels.count && !shape_is_empty(&material); j++) {
            int g = t.outline[j];
            if (j > k && (g <= k || g != j)) continue;     /* this depth's own, or done at the depth that holds it */
            through_follow(e, &t, k, g, &material);
        }
        shape_free(&material);
    }
    retract(e);
    through_free(&t);
}

/* ---- fixtures ---- */

#define MIN_FOOTPRINT 1e-3        /* mm2: a fixture projecting to less has no usable footprint */

/* A "fixture_footprint" error when the fixture projects to (almost) nothing. Otherwise one
   fixture_collision error per feature whose cutting moves come closer than tool radius + fixture
   clearance to the fixture's footprint, located at the first point that does. */
static void check_fixture(const Toolpath *tp, const FeatureList *features, const Mesh *fixture,
                          const Config *cfg, IssueList *issues)
{
    Shape foot;
    shape_from_triangles_xy(fixture, &foot);
    if (shape_area(&foot) < MIN_FOOTPRINT) {     /* walls only, or flat: it could not be checked */
        issue_add(issues, SEV_ERROR, "fixture_footprint", NULL,
                  "fixture '%s' has no footprint; export it as a closed solid", fixture->name);
        shape_free(&foot);
        return;
    }
    /* Exactly at the limit is not a collision. */
    double reach = tool_radius(cfg) + cfg->fixture_clearance - 1e-6;
    bool *reported = calloc((size_t)(features->count ? features->count : 1), sizeof *reported);
    if (!reported) abort();
    for (int m = 1; m < tp->count && !shape_is_empty(&foot); m++) {
        const Move *mv = &tp->items[m], *pv = &tp->items[m - 1];
        if (mv->feature < 0 || reported[mv->feature]) continue;
        double hit[2];
        bool found = false;
        if (mv->kind == MOVE_ARC_CW || mv->kind == MOVE_ARC_CCW) {
            /* chords of at most 1 degree; they lie inside the arc by at most the sagitta, which is
               added to the reach so that the arc is never judged farther than it is */
            double cx = pv->x + mv->i, cy = pv->y + mv->j, rad = hypot(mv->i, mv->j);
            double a0 = atan2(pv->y - cy, pv->x - cx), a1 = atan2(mv->y - cy, mv->x - cx), sweep = a1 - a0;
            if (mv->kind == MOVE_ARC_CCW) { while (sweep <= 0) sweep += 2 * PI; }
            else { while (sweep >= 0) sweep -= 2 * PI; }
            int n = (int)ceil(fabs(sweep) / (PI / 180));
            double sagitta = rad * (1 - cos(fabs(sweep) / n / 2));
            double a[2] = { pv->x, pv->y };
            for (int k = 1; k <= n && !found; k++) {
                double t = a0 + sweep * k / n, b[2] = { cx + rad * cos(t), cy + rad * sin(t) };
                if (k == n) { b[0] = mv->x; b[1] = mv->y; }
                found = segment_first_hit(&foot, reach + sagitta, a, b, hit);
                a[0] = b[0]; a[1] = b[1];
            }
        } else {
            double a[2] = { pv->x, pv->y }, b[2] = { mv->x, mv->y };
            found = segment_first_hit(&foot, reach, a, b, hit);
        }
        if (!found) continue;
        reported[mv->feature] = true;
        issue_add(issues, SEV_ERROR, "fixture_collision", hit, "%s at (%.3f, %.3f) hits fixture '%s'",
                  feature_kind_name(features->items[mv->feature].kind), hit[0], hit[1], fixture->name);
    }
    free(reported);
    shape_free(&foot);
}

/* ---- toolpath ---- */

bool toolpath_build(const Layers *layers, const FeatureList *ordered, const MeshList *fixtures,
                    const Config *cfg, Toolpath *out, IssueList *issues, Error *err)
{
    memset(out, 0, sizeof *out);
    if (!(cfg->depth_per_pass > 0)) return fail(err, "depth per pass must be positive, got %g", cfg->depth_per_pass);
    if (!(cfg->tool_diameter > 0)) return fail(err, "tool diameter must be positive, got %g", cfg->tool_diameter);

    double top = layers->stock_top;
    for (int i = 0; i < fixtures->count; i++) {
        double lo[3], hi[3];
        mesh_bounds(&fixtures->items[i], lo, hi);
        if (fixtures->items[i].nv > 0 && hi[2] > top) top = hi[2];
    }
    out->safe_z = top + cfg->safe_clearance;

    Emit e = { out, cfg, fmin(out->safe_z, layers->stock_top + APPROACH_HEIGHT), 0, 0, out->safe_z };
    rapid(&e, 0, 0, out->safe_z);
    for (int i = 0; i < ordered->count; i++) {
        const Feature *f = &ordered->items[i];
        DoubleList levels;
        pass_levels(f->z_top, cut_bottom(f, cfg), cfg->depth_per_pass, &levels);
        switch (f->kind) {
        case FEAT_DRILL: cut_drill(&e, f, i, &levels); break;
        case FEAT_BORE: cut_bore(&e, f, i, &levels); break;
        case FEAT_CONTOUR:
            if (layers->stock_is_3d) cut_contour_3d(&e, layers, ordered, i); else cut_contour(&e, f, i, &levels);
            break;
        case FEAT_POCKET: cut_pocket(&e, layers, ordered, i, &levels); break;
        case FEAT_SLOPE: cut_slope(&e, f, i, &levels); break;
        }
        retract(&e);
        free(levels.items);
    }
    for (int i = 0; i < fixtures->count; i++) check_fixture(out, ordered, &fixtures->items[i], cfg, issues);
    return true;
}

void toolpath_free(Toolpath *tp)
{
    free(tp->items);
    memset(tp, 0, sizeof *tp);
}

/* ---- ignored differences that are cut anyway ---- */

#define ARC_CHORD 0.002          /* mm: chord error when an arc move is turned into segments */
#define IGNORED_LEFT 1e-3        /* mm2 of a piece outside the swept area that keeps its warning */

/* The feed moves that stay at or below z and pass within `reach` of the box, as segments. */
static void deep_segments(const Toolpath *tp, double z, const double lo[2], const double hi[2], double reach,
                          SegList *out)
{
    double px = 0, py = 0, pz = tp->safe_z;
    for (int m = 0; m < tp->count; m++) {
        const Move *mv = &tp->items[m];
        if (mv->kind != MOVE_RAPID && fmax(pz, mv->z) <= z + Z_EPS) {
            int steps = 1;
            double cx = px + mv->i, cy = py + mv->j, radius = 0, a0 = 0, sweep = 0;
            if (mv->kind != MOVE_FEED) {
                radius = hypot(mv->i, mv->j);
                a0 = atan2(py - cy, px - cx);
                double a1 = atan2(mv->y - cy, mv->x - cx);
                sweep = a1 - a0;
                bool ccw = mv->kind == MOVE_ARC_CCW;
                if (ccw && sweep <= 1e-12) sweep += 2 * PI;       /* same start and end: a full turn */
                if (!ccw && sweep >= -1e-12) sweep -= 2 * PI;
                double step = radius > ARC_CHORD ? 2 * acos(1 - ARC_CHORD / radius) : PI / 4;
                steps = (int)ceil(fabs(sweep) / step);
                if (steps < 1) steps = 1;
            }
            double ax = px, ay = py;
            for (int k = 1; k <= steps; k++) {
                double bx = mv->x, by = mv->y;
                if (mv->kind != MOVE_FEED && k < steps) {
                    double a = a0 + sweep * k / steps;
                    bx = cx + radius * cos(a); by = cy + radius * sin(a);
                }
                if (fmax(ax, bx) >= lo[0] - reach && fmin(ax, bx) <= hi[0] + reach
                    && fmax(ay, by) >= lo[1] - reach && fmin(ay, by) <= hi[1] + reach) {
                    Seg2 s = { ax, ay, bx, by };
                    LIST_PUSH(out, s);
                }
                ax = bx; ay = by;
            }
        }
        px = mv->x; py = mv->y; pz = mv->z;
    }
}

void toolpath_report_ignored(const Layers *layers, const Toolpath *tp, const Config *cfg, IssueList *issues, int at)
{
    int groups = layers->ignored_groups;
    if (groups == 0) return;
    /* per group: its first piece (the one the warning names), and whether any piece went uncut */
    int *first = malloc((size_t)groups * sizeof *first);
    bool *keep = calloc((size_t)groups, sizeof *keep);
    if (!first || !keep) abort();
    for (int g = 0; g < groups; g++) first[g] = -1;
    bool check = tp != NULL && !layers->stock_is_3d;
    double reach = tool_radius(cfg) + cfg->tolerance / 2;
    for (int p = 0; p < layers->ignored_count; p++) {
        const IgnoredPiece *ip = &layers->ignored[p];
        if (first[ip->group] < 0) first[ip->group] = p;
        if (!check) { keep[ip->group] = true; continue; }
        if (keep[ip->group]) continue;
        double lo[2], hi[2];
        shape_bounds(&ip->region, lo, hi);
        SegList segs = { 0 };
        deep_segments(tp, ip->z_bottom, lo, hi, reach, &segs);
        Shape swept, left;
        shape_from_swept_segments(&segs, reach, &swept);
        shape_difference(&ip->region, &swept, &left);
        if (shape_area(&left) > IGNORED_LEFT) keep[ip->group] = true;
        shape_free(&swept); shape_free(&left);
        seglist_free(&segs);
    }
    IssueList found = { 0 };
    for (int g = 0; g < groups; g++) {
        if (!keep[g] || first[g] < 0) continue;
        const IgnoredPiece *ip = &layers->ignored[first[g]];
        double c[2] = { ip->x, ip->y };
        issue_add(&found, SEV_WARNING, ISSUE_IGNORED_DIFFERENCE, c,
                  "difference thinner than %g mm ignored near (%.3f, %.3f) (%.3g mm2)", cfg->tolerance,
                  print_mm(c[0]), print_mm(c[1]), ip->area);
    }
    free(first);
    free(keep);
    if (layers->stock_is_3d && found.count > MAX_IGNORED_WARNINGS) {
        const Issue *head = &found.items[0];
        double c[2] = { head->x, head->y };
        issue_add(issues, SEV_WARNING, ISSUE_IGNORED_DIFFERENCE, c,
                  "%d differences thinner than the tolerance ignored (the first near (%.3f, %.3f))", found.count,
                  head->x, head->y);
    } else if (found.count) {
        if (at < 0 || at > issues->count) at = issues->count;
        int tail = issues->count - at;
        for (int i = 0; i < found.count; i++) LIST_PUSH(issues, found.items[i]);       /* room for them */
        memmove(&issues->items[at + found.count], &issues->items[at], (size_t)tail * sizeof *issues->items);
        memcpy(&issues->items[at], found.items, (size_t)found.count * sizeof *issues->items);
    }
    issues_free(&found);
}
