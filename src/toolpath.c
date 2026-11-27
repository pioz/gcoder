#include "toolpath.h"

#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846
#define Z_EPS 1e-6               /* two Z levels closer than this are the same level */
#define AREA_EPS 1e-6            /* mm^2: smaller overlaps are touching edges, not overlaps */
#define APPROACH_HEIGHT 1.0      /* rapid descents stop this far above the stock top */

typedef struct { double *items; int count, cap; } DoubleList;

/* ---- ordering ---- */

static int order_group(const Feature *f)
{
    switch (f->kind) {
    case FEAT_DRILL: return 0;
    case FEAT_BORE: return 1;
    case FEAT_POCKET: return 2;
    case FEAT_CONTOUR: return f->outer ? 4 : 3;
    }
    return 4;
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
    for (int g = 0; g < 5; g++) {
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

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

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
   the straight line stays among the allowed tool positions, else out through safe Z. */
static void pocket_link(Emit *e, const Shape *allowed, const double q[2], double z, int idx, bool first)
{
    double here[2] = { e->x, e->y };
    if (!first && segment_inside(allowed, here, q)) {
        feed_to(e, q[0], q[1], e->z, idx);
        feed_to(e, q[0], q[1], z, idx);
        return;
    }
    retract(e);
    enter(e, q[0], q[1], z, idx);
}

/* At every depth: the offsets of the allowed tool-centre area from the innermost outwards, then its
   boundary as the finishing ring. The tool centre may be anywhere within a tool radius of the region
   that is the region itself or empty space (a hole or the outside of the stock), and no closer than
   a tool radius to the keepout. Empty space counts so that a region narrower than the tool beside
   it, such as a counterbore around a hole the stock already has, is still cut. The region is grown
   by the tolerance before the rest of the stock is taken away, because its edge follows the stock's
   only within the tolerance. */
static void cut_pocket(Emit *e, const Feature *f, int idx, const DoubleList *levels)
{
    const Config *cfg = e->cfg;
    double r = tool_radius(cfg), step = cfg->stepover * cfg->tool_diameter;
    Shape grown, c0, near, own, other, reachable;
    shape_offset(&f->region, r, &near);
    shape_offset(&f->region, cfg->tolerance, &own);
    shape_difference(&f->stock, &own, &other);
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
    for (int lv = 0; lv < levels->count; lv++) {
        double z = levels->items[lv];
        for (int s = 0; s < stages.count; s++) {
            const Shape *st = &stages.items[s];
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
                pocket_link(e, &c0, q, z, idx, first);
                first = false;
                cut_loop(e, &l, edge, q, idx);
                free(l.xy);
            }
            free(done);
        }
    }
    retract(e);
    for (int s = 0; s < stages.count; s++) shape_free(&stages.items[s]);
    free(stages.items);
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
        case FEAT_CONTOUR: cut_contour(&e, f, i, &levels); break;
        case FEAT_POCKET: cut_pocket(&e, f, i, &levels); break;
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
                if (ccw && sweep <= 1e-12) sweep += 2 * M_PI;       /* same start and end: a full turn */
                if (!ccw && sweep >= -1e-12) sweep -= 2 * M_PI;
                double step = radius > ARC_CHORD ? 2 * acos(1 - ARC_CHORD / radius) : M_PI / 4;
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

void toolpath_drop_cut_differences(const Layers *layers, const Toolpath *tp, const Config *cfg, IssueList *issues)
{
    if (layers->ignored_count == 0) return;
    bool *keep = calloc((size_t)issues->count, sizeof *keep), *named = calloc((size_t)issues->count, sizeof *named);
    if (!keep || !named) abort();
    double reach = tool_radius(cfg) + cfg->tolerance / 2;
    for (int p = 0; p < layers->ignored_count; p++) {
        const IgnoredPiece *ip = &layers->ignored[p];
        if (ip->issue < 0 || ip->issue >= issues->count) continue;
        named[ip->issue] = true;
        if (keep[ip->issue]) continue;
        double lo[2], hi[2];
        shape_bounds(&ip->region, lo, hi);
        SegList segs = { 0 };
        deep_segments(tp, ip->z_bottom, lo, hi, reach, &segs);
        Shape swept, left;
        shape_from_swept_segments(&segs, reach, &swept);
        shape_difference(&ip->region, &swept, &left);
        if (shape_area(&left) > IGNORED_LEFT) keep[ip->issue] = true;
        shape_free(&swept); shape_free(&left);
        seglist_free(&segs);
    }
    int n = 0;
    for (int i = 0; i < issues->count; i++)
        if (!named[i] || keep[i]) issues->items[n++] = issues->items[i];
    issues->count = n;
    free(keep); free(named);
}
