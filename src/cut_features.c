#include "cut_features.h"

#include <math.h>
#include <string.h>

typedef struct { double cx, cy, r; } Circle;
typedef struct { Circle *items; int count, cap; } CircleList;

/* A feature while it is still growing downwards. */
typedef struct {
    Feature f;
    bool is_circle;
    bool is_slope;                /* made from a sloped surface, not from the layers' removal */
    bool is_through;              /* 3D stock: a piece of the layers' `through` */
    int last_layer;
    bool matched;                 /* extended by a region of the layer being processed */
} Work;
typedef struct { Work *items; int count, cap; } WorkList;

/* A region found in one layer, before it is matched with the layer above. */
typedef struct {
    Shape region;
    bool is_circle;
    Circle circle;
} Candidate;
typedef struct { Candidate *items; int count, cap; } CandidateList;

const char *feature_kind_name(FeatureKind k)
{
    switch (k) {
    case FEAT_DRILL: return "drill";
    case FEAT_BORE: return "bore";
    case FEAT_CONTOUR: return "contour";
    case FEAT_POCKET: return "pocket";
    case FEAT_SLOPE: return "slope";
    }
    return "?";
}

void features_free(FeatureList *f)
{
    for (int i = 0; i < f->count; i++) {
        shape_free(&f->items[i].region);
        shape_free(&f->items[i].keepout);
        shape_free(&f->items[i].stock);
    }
    free(f->items);
    memset(f, 0, sizeof *f);
}

/* Distance below which a vertex counts as lying on the chord between its neighbours. The sections
   of a triangulated wall cross the quads' diagonals, which adds a vertex at mid chord that is not on
   the circle; Clipper's 1e-5 mm grid moves such a vertex by up to about 7e-6. */
#define COLLINEAR_EPS 1.5e-5

/* Fits a circle to a ring ignoring the vertices that sit on the chord between their neighbours. */
static bool fit_ring_circle(const Ring *r, double tol, Circle *c)
{
    Ring kept = { malloc((size_t)r->n * 2 * sizeof(double)), 0 };
    if (!kept.xy) abort();
    for (int i = 0; i < r->n; i++) {
        const double *p = &r->xy[2 * ((i + r->n - 1) % r->n)], *q = &r->xy[2 * i], *s = &r->xy[2 * ((i + 1) % r->n)];
        double len = hypot(s[0] - p[0], s[1] - p[1]);
        double off = len > 0 ? fabs((s[0] - p[0]) * (q[1] - p[1]) - (s[1] - p[1]) * (q[0] - p[0])) / len : 0;
        if (off <= COLLINEAR_EPS) continue;
        kept.xy[2 * kept.n] = q[0];
        kept.xy[2 * kept.n + 1] = q[1];
        kept.n++;
    }
    bool ok = ring_fit_circle(&kept, tol, &c->cx, &c->cy, &c->r);
    free(kept.xy);
    return ok;
}

/* The circles among the hole rings of a layer's target section. */
static void find_circles(const Shape *target, double tol, CircleList *out)
{
    for (int i = 0; i < target->count; i++) {
        const Ring *r = &target->items[i];
        Circle c;
        if (ring_area(r) < 0 && fit_ring_circle(r, tol, &c)) LIST_PUSH(out, c);
    }
}

/* True when the piece's outer ring lies inside the circle grown by tol (a disc is convex, so the
   vertices decide). */
static bool piece_in_circle(const Shape *piece, const Circle *c, double tol)
{
    if (piece->count == 0) return false;
    const Ring *r = &piece->items[0];
    for (int i = 0; i < r->n; i++)
        if (hypot(r->xy[2 * i] - c->cx, r->xy[2 * i + 1] - c->cy) > c->r + tol) return false;
    return true;
}

/* True when a and b differ by nothing thicker than tol (the opening radius is tol / 2). */
static bool same_region(const Shape *a, const Shape *b, double tol)
{
    Shape d, o;
    bool same = true;
    for (int k = 0; k < 2 && same; k++) {
        if (k == 0) shape_difference(a, b, &d); else shape_difference(b, a, &d);
        shape_open(&d, tol / 2, &o);
        same = shape_is_empty(&o);
        shape_free(&d);
        shape_free(&o);
    }
    return same;
}

static void candidates_free(CandidateList *l)
{
    for (int i = 0; i < l->count; i++) shape_free(&l->items[i].region);
    free(l->items);
    memset(l, 0, sizeof *l);
}

/* Splits a layer's removal into candidates: one per target circle that holds pieces, one per other
   piece. `through` (3D stock; else NULL) is left out: it is the same in every layer and has its own
   features. */
static void layer_candidates(const Layer *L, const Shape *through, double tol, CandidateList *out)
{
    ShapeList pieces;
    if (through) {
        Shape rest, solid;
        shape_difference(&L->removal, through, &rest);
        shape_open(&rest, tol / 2, &solid);
        shape_split(&solid, &pieces);
        shape_free(&rest);
        shape_free(&solid);
    } else {
        shape_split(&L->removal, &pieces);
    }
    CircleList circles = { 0 };
    find_circles(&L->target, tol, &circles);
    int first_circle = out->count;
    for (int c = 0; c < circles.count; c++) {
        Candidate cand = { { 0 }, true, circles.items[c] };
        LIST_PUSH(out, cand);
    }
    for (int i = 0; i < pieces.count; i++) {
        int home = -1;
        for (int c = 0; c < circles.count && home < 0; c++)
            if (piece_in_circle(&pieces.items[i], &circles.items[c], tol)) home = first_circle + c;
        if (home < 0) {
            Candidate cand = { { 0 }, false, { 0, 0, 0 } };
            shape_copy(&pieces.items[i], &cand.region);
            LIST_PUSH(out, cand);
        } else {
            Shape u;
            shape_union(&out->items[home].region, &pieces.items[i], &u);
            shape_free(&out->items[home].region);
            out->items[home].region = u;
        }
    }
    /* Circles that received no piece are not removal: drop them. */
    int w = first_circle;
    for (int i = first_circle; i < out->count; i++) {
        if (out->items[i].is_circle && shape_is_empty(&out->items[i].region)) { shape_free(&out->items[i].region); continue; }
        out->items[w++] = out->items[i];
    }
    out->count = w;
    shapelist_free(&pieces);
    free(circles.items);
}

static bool reaches_outside(const Shape *region, const Shape *stock, double tol)
{
    Shape grown, filled, rest;
    shape_offset(region, 2 * tol, &grown);
    shape_fill_holes(stock, &filled);
    shape_difference(&grown, &filled, &rest);
    bool outer = shape_area(&rest) > 1e-6;
    shape_free(&grown); shape_free(&filled); shape_free(&rest);
    return outer;
}

/* The Z range of the layers that hold material to cut inside the region; false when none does. */
static bool cut_extent(const Layers *layers, const Shape *region, double *top, double *bottom)
{
    double lo[2], hi[2];
    shape_bounds(region, lo, hi);
    bool any = false;
    for (int i = 0; i < layers->count; i++) {
        const Layer *L = &layers->items[i];
        if (shape_is_empty(&L->cut)) continue;
        double a[2], b[2];
        shape_bounds(&L->cut, a, b);
        if (a[0] > hi[0] || b[0] < lo[0] || a[1] > hi[1] || b[1] < lo[1]) continue;
        Shape x;
        shape_intersection(&L->cut, region, &x);
        bool here = shape_area(&x) > 1e-6;
        shape_free(&x);
        if (!here) continue;
        if (!any) *top = L->z_top;
        *bottom = L->z_bottom;
        any = true;
    }
    return any;
}

/* True when the piece of a 3D stock's through cuts is a round hole in the target: its outline is a
   whole circle (not a sliver that follows an arc) and the target stands all around it (not a round
   bit of stock beside the part). The stock may already have a smaller hole in it. */
static bool is_round_hole(const Shape *piece, const Shape *target, double tol, double *cx, double *cy, double *radius)
{
    if (piece->count < 1 || !ring_fit_circle(&piece->items[0], tol, cx, cy, radius)) return false;
    if (fabs(ring_area(&piece->items[0])) < 0.95 * 3.14159265358979323846 * *radius * *radius) return false;
    Shape filled, grown, rim, open;
    shape_fill_holes(piece, &filled);
    shape_offset(&filled, 2 * tol, &grown);
    shape_difference(&grown, &filled, &rim);
    shape_difference(&rim, target, &open);
    bool enclosed = shape_area(&open) <= 0.1 * shape_area(&rim);
    shape_free(&filled); shape_free(&grown); shape_free(&rim); shape_free(&open);
    return enclosed;
}

/* True when cutting `earlier` leaves nothing of the layer's material inside its region: a pocket, a
   drill or a hole that one helix clears, down to its bottom. A contour only cuts a kerf. */
static bool clears_layer(const Feature *earlier, const Layer *L, const Config *cfg)
{
    bool clears = earlier->kind == FEAT_POCKET || earlier->kind == FEAT_DRILL
               || (earlier->kind == FEAT_BORE && earlier->diameter <= 2 * cfg->tool_diameter + 2 * FINISH_PRECISION);
    return clears && L->z_bottom >= earlier->z_bottom - 1e-6;
}

/* Everywhere the cutter can be while it cuts the feature with no pass above `start`.
   A drill or a bore stays in its hole. A pocket's tool centre may stand a radius outside its region
   (in empty space) but no nearer than a radius to its walls. A contour's centre runs a radius off
   the target that stands above the tool tip, beside its region; the higher the passes start, the
   less of the target is above them. The cutter itself reaches a radius beyond its centre. */
static void cutter_reach(const Layers *layers, const Feature *f, double start, const Config *cfg, Shape *out)
{
    double tol = cfg->tolerance, r = cfg->tool_diameter / 2;
    if (f->kind == FEAT_DRILL || f->kind == FEAT_BORE) {
        shape_offset(&f->region, tol, out);
        return;
    }
    const Shape *walls = &f->keepout;
    if (f->kind == FEAT_CONTOUR) {
        walls = NULL;
        for (int k = 0; k < layers->count && layers->items[k].z_top > start - 1e-3; k++) walls = &layers->items[k].keepout;
    }
    Shape centres, near, beside, grown, clear;
    shape_offset(&f->region, f->kind == FEAT_POCKET ? r : r + tol, &centres);
    memset(&clear, 0, sizeof clear);
    if (walls) {
        shape_offset(&f->region, cfg->tool_diameter + 2 * tol, &near);
        shape_intersection(walls, &near, &beside);
        shape_offset(&beside, r - tol, &grown);
        shape_difference(&centres, &grown, &clear);
        shape_free(&near); shape_free(&beside); shape_free(&grown);
        shape_free(&centres);
        centres = clear;
    }
    shape_offset(&centres, r, out);
    shape_free(&centres);
}

/* The top of the highest layer above z that still holds material to cut within `reach` when feature
   number `i` is cut, not counting what an earlier feature has cleared. z when there is none. */
static double material_above(const Layers *layers, const FeatureList *ordered, int i, const Shape *reach, double z,
                             const Config *cfg)
{
    double lo[2], hi[2];
    shape_bounds(reach, lo, hi);
    for (int k = 0; k < layers->count; k++) {
        const Layer *L = &layers->items[k];
        if (L->z_top <= z + 1e-6) break;
        if (shape_is_empty(&L->cut) || shape_is_empty(reach)) continue;
        double a[2], b[2];
        shape_bounds(&L->cut, a, b);
        if (a[0] > hi[0] || b[0] < lo[0] || a[1] > hi[1] || b[1] < lo[1]) continue;
        Shape left, solid;
        shape_intersection(&L->cut, reach, &left);
        for (int j = 0; j < i && !shape_is_empty(&left); j++) {
            const Feature *e = &ordered->items[j];
            if (!clears_layer(e, L, cfg)) continue;
            Shape gone, rest;
            shape_offset(&e->region, cfg->tolerance, &gone);
            shape_difference(&left, &gone, &rest);
            shape_free(&gone);
            shape_free(&left);
            left = rest;
        }
        shape_open(&left, cfg->tolerance / 2, &solid);      /* what the subtraction left along the edges */
        bool here = !shape_is_empty(&solid);
        shape_free(&left);
        shape_free(&solid);
        if (here) return L->z_top;
    }
    return z;
}

/* The top of the highest layer above z whose target stands within a tool radius of the region: the
   walls the tool runs along. z when there is none. */
static double wall_above(const Layers *layers, const Feature *f, double z, const Config *cfg)
{
    Shape beside;
    shape_offset(&f->region, cfg->tool_diameter / 2 + cfg->tolerance, &beside);
    double lo[2], hi[2], top = z;
    shape_bounds(&beside, lo, hi);
    for (int k = 0; k < layers->count && layers->items[k].z_top > z + 1e-6; k++) {
        const Layer *L = &layers->items[k];
        double a[2], b[2];
        if (shape_is_empty(&L->target)) continue;
        shape_bounds(&L->target, a, b);
        if (a[0] > hi[0] || b[0] < lo[0] || a[1] > hi[1] || b[1] < lo[1]) continue;
        Shape x;
        shape_intersection(&L->target, &beside, &x);
        bool here = shape_area(&x) > 1e-3;
        shape_free(&x);
        if (here) { top = L->z_top; break; }
    }
    shape_free(&beside);
    return top;
}

bool features_settle(const Layers *layers, FeatureList *ordered, const Config *cfg, Error *err)
{
    if (!layers->stock_is_3d) return true;
    for (int i = 0; i < ordered->count; i++) {
        Feature *f = &ordered->items[i];
        if (f->kind == FEAT_SLOPE) continue;
        /* Starting higher may put less of the target above the tool, which lets the cutter reach
           further, which may find higher material still: repeat until it settles. */
        for (int pass = 0; pass < 8; pass++) {
            Shape reach;
            cutter_reach(layers, f, f->z_top, cfg, &reach);
            double top = material_above(layers, ordered, i, &reach, f->z_top, cfg);
            shape_free(&reach);
            if (top <= f->z_top) break;
            f->z_top = top;
        }
        double bottom = f->through ? f->z_bottom - cfg->through_extra : f->z_bottom;
        double depth = wall_above(layers, f, f->z_top, cfg) - bottom;
        if (depth > cfg->flute_length)
            return fail(err, "%s at (%.3f, %.3f) needs %.4g mm of cutting depth, more than the %.4g-mm flute length",
                        feature_kind_name(f->kind), f->cx, f->cy, depth, cfg->flute_length);
    }
    return true;
}

bool features_find(const Layers *layers, const Config *cfg, FeatureList *out, Error *err)
{
    memset(out, 0, sizeof *out);
    double tol = cfg->tolerance;
    WorkList work = { 0 };
    int *top_layer = NULL;        /* parallel to work: layer where each feature starts */
    int top_cap = 0;
    bool solid = layers->stock_is_3d;
    Shape holes = { 0 };          /* 3D stock: the round holes among the through cuts */

    /* 3D stock: one feature per piece of the cuts that go all the way, over the heights that hold
       material to cut there. Its walls are the target at any height. */
    if (solid && layers->count) {
        ShapeList pieces;
        shape_split(&layers->through, &pieces);
        for (int k = 0; k < pieces.count; k++) {
            Work nw;
            memset(&nw, 0, sizeof nw);
            if (!cut_extent(layers, &pieces.items[k], &nw.f.z_top, &nw.f.z_bottom)) continue;
            shape_copy(&pieces.items[k], &nw.f.region);
            shape_copy(&layers->items[layers->count - 1].keepout, &nw.f.keepout);
            shape_copy(&layers->stock_footprint, &nw.f.stock);
            nw.is_through = true;
            nw.last_layer = -2;                   /* never extended by a layer's candidate */
            double cx, cy, radius;
            if (is_round_hole(&nw.f.region, &layers->items[layers->count - 1].keepout, tol, &cx, &cy, &radius)) {
                nw.is_circle = true;
                nw.f.cx = cx; nw.f.cy = cy; nw.f.diameter = 2 * radius;
                Shape u;
                shape_union(&holes, &nw.f.region, &u);
                shape_free(&holes);
                holes = u;
            }
            if (work.count == top_cap) {
                top_cap = top_cap ? top_cap * 2 : 8;
                top_layer = realloc(top_layer, (size_t)top_cap * sizeof *top_layer);
                if (!top_layer) abort();
            }
            top_layer[work.count] = 0;
            LIST_PUSH(&work, nw);
        }
        shapelist_free(&pieces);
    }

    for (int i = 0; i < layers->count; i++) {
        const Layer *L = &layers->items[i];
        CandidateList cands = { 0 };
        layer_candidates(L, solid ? &layers->through : NULL, tol, &cands);
        for (int c = 0; c < work.count; c++) work.items[c].matched = false;
        for (int k = 0; k < cands.count; k++) {
            Candidate *cd = &cands.items[k];
            Work *hit = NULL;
            for (int w = 0; w < work.count && !hit; w++) {
                Work *x = &work.items[w];
                if (x->matched || x->last_layer != i - 1 || x->is_circle != cd->is_circle) continue;
                if (same_region(&x->f.region, &cd->region, tol)) hit = x;
            }
            if (hit) {
                shape_free(&hit->f.region);
                shape_free(&hit->f.keepout);
                shape_free(&hit->f.stock);
                hit->f.region = cd->region;
                shape_copy(&L->keepout, &hit->f.keepout);
                shape_copy(&L->stock, &hit->f.stock);
                hit->f.z_bottom = L->z_bottom;
                hit->last_layer = i;
                hit->matched = true;
            } else {
                Work nw;
                memset(&nw, 0, sizeof nw);
                nw.f.region = cd->region;
                shape_copy(&L->keepout, &nw.f.keepout);
                shape_copy(&L->stock, &nw.f.stock);
                nw.f.z_top = L->z_top;
                nw.f.z_bottom = L->z_bottom;
                nw.is_circle = cd->is_circle;
                nw.last_layer = i;
                nw.matched = true;
                if (cd->is_circle) { nw.f.cx = cd->circle.cx; nw.f.cy = cd->circle.cy; nw.f.diameter = 2 * cd->circle.r; }
                if (work.count == top_cap) {
                    top_cap = top_cap ? top_cap * 2 : 8;
                    top_layer = realloc(top_layer, (size_t)top_cap * sizeof *top_layer);
                    if (!top_layer) abort();
                }
                top_layer[work.count] = i;
                LIST_PUSH(&work, nw);
            }
            memset(&cd->region, 0, sizeof cd->region);   /* ownership moved */
        }
        candidates_free(&cands);
    }

    /* One slope per sloped surface. The walls around it are the target material of every layer that
       reaches above its lowest point, its own region excepted. */
    for (int k = 0; k < layers->surface_count; k++) {
        const SlopeSurface *sf = &layers->surfaces[k];
        int low = -1;
        for (int i = 0; i < layers->count; i++)
            if (layers->items[i].z_top > sf->z_min + tol) low = i;
        if (low < 0) continue;
        const Layer *L = &layers->items[low];
        Work nw;
        memset(&nw, 0, sizeof nw);
        shape_intersection(&sf->region, &L->stock, &nw.f.region);
        if (shape_area(&nw.f.region) <= 1e-6) { shape_free(&nw.f.region); continue; }
        /* opened: where the region meets a hole or a wall, the two outlines differ by a hair */
        Shape around;
        shape_difference(&L->keepout, &sf->region, &around);
        shape_open(&around, tol / 2, &nw.f.keepout);
        shape_free(&around);
        shape_copy(&L->stock, &nw.f.stock);
        nw.f.kind = FEAT_SLOPE;
        nw.f.surface = sf;
        nw.f.z_top = fmin(sf->z_max, layers->stock_top);
        nw.f.z_bottom = fmax(sf->z_min, layers->stock_bottom);
        nw.is_slope = true;
        if (work.count == top_cap) {
            top_cap = top_cap ? top_cap * 2 : 8;
            top_layer = realloc(top_layer, (size_t)top_cap * sizeof *top_layer);
            if (!top_layer) abort();
        }
        top_layer[work.count] = low;
        LIST_PUSH(&work, nw);
    }

    bool ok = true;
    for (int w = 0; w < work.count && ok; w++) {
        Work *x = &work.items[w];
        Feature *f = &x->f;
        f->through = solid ? x->is_through : !x->is_slope && fabs(f->z_bottom - layers->stock_bottom) <= tol;
        if (solid && !x->is_through && !x->is_slope) {
            /* cleared from the top of the stock down; the material starts where it starts */
            double top, bottom;
            if (cut_extent(layers, &f->region, &top, &bottom) && top < f->z_top) f->z_top = top;
            /* The round holes are bored before any pocket: to a pocket they are empty space, and the
               tool centre may stand in them, as in a hole the stock already has. */
            shape_free(&f->stock);
            shape_difference(&layers->stock_footprint, &holes, &f->stock);
        }
        if (!x->is_circle) {
            double c[2];
            shape_centroid(&f->region, c);
            f->cx = c[0]; f->cy = c[1];
        }
        f->outer = reaches_outside(&f->region, solid ? &layers->stock_footprint : &layers->items[top_layer[w]].stock, tol);
        double tool = cfg->tool_diameter;
        if (x->is_slope) {
            /* kind set above */
        } else if (x->is_circle) {
            double d = f->diameter;
            /* Pecking cuts a hole of the tool's diameter: only a drill when that is within the
               finishing precision of the modelled wall (2 x radial precision on the diameter). */
            if (fabs(d - tool) <= 2 * FINISH_PRECISION) f->kind = FEAT_DRILL;
            else if (d < tool - 2 * FINISH_PRECISION)
                ok = fail(err, "hole at (%.3f, %.3f) has diameter %.4g, smaller than the %.4g-mm tool", f->cx, f->cy, d, tool);
            /* One helix clears a blind hole up to twice the tool wide; the fitted diameter of a hole
               modelled at exactly that size may come out a hair above it. */
            else if (f->through || d <= 2 * tool + 2 * FINISH_PRECISION) f->kind = FEAT_BORE;
            else f->kind = FEAT_POCKET;
        } else {
            f->kind = f->through ? FEAT_CONTOUR : FEAT_POCKET;
        }
        if (!ok) break;
        double reach = f->through ? f->z_bottom - cfg->through_extra : f->z_bottom;
        double depth = layers->stock_top - reach;
        if (!solid && depth > cfg->flute_length)      /* a 3D stock: features_settle, once the order is known */
            ok = fail(err, "%s at (%.3f, %.3f) needs %.4g mm of cutting depth, more than the %.4g-mm flute length",
                      feature_kind_name(f->kind), f->cx, f->cy, depth, cfg->flute_length);
    }
    if (ok) {
        for (int w = 0; w < work.count; w++) LIST_PUSH(out, work.items[w].f);
    } else {
        for (int w = 0; w < work.count; w++) {
            shape_free(&work.items[w].f.region);
            shape_free(&work.items[w].f.keepout);
            shape_free(&work.items[w].f.stock);
        }
    }
    free(work.items);
    free(top_layer);
    shape_free(&holes);
    return ok;
}
