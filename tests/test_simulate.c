#include "test.h"
#include "pipeline_helper.h"
#include "simulate.h"

#include <stdlib.h>

#define TEST(name) static void name(void)
#define PI 3.14159265358979323846

/* ---- helpers ---- */

/* The height of the cell containing (x, y); NAN outside the grid. */
static double at(const HeightMap *h, double x, double y)
{
    int ix = (int)floor((x - h->grid.x0) / h->grid.cell), iy = (int)floor((y - h->grid.y0) / h->grid.cell);
    if (ix < 0 || iy < 0 || ix >= h->grid.nx || iy >= h->grid.ny) return NAN;
    return h->h[(size_t)iy * (size_t)h->grid.nx + (size_t)ix];
}

static int count_issues(const IssueList *l, const char *code, Severity s)
{
    int n = 0;
    for (int i = 0; i < l->count; i++)
        if (strcmp(l->items[i].code, code) == 0 && l->items[i].severity == s) n++;
    return n;
}

static const Issue *find_issue(const IssueList *l, const char *code, Severity s)
{
    for (int i = 0; i < l->count; i++)
        if (strcmp(l->items[i].code, code) == 0 && l->items[i].severity == s) return &l->items[i];
    return NULL;
}

static void dump_issues(const IssueList *l)
{
    for (int i = 0; i < l->count; i++)
        fprintf(stderr, "  %s %s: %s\n", l->items[i].severity == SEV_ERROR ? "error" : "warning",
                l->items[i].code, l->items[i].message);
}

/* CHECK that also lists the issues when it fails. */
#define CHECK_ISSUES(cond, list) do { if (!(cond)) dump_issues(list); CHECK(cond); } while (0)

/* Layers of the two meshes, zeroed at the stock top; the meshes are freed. */
static bool build_layers(Mesh stock, Mesh target, const Config *cfg, Layers *out)
{
    double lo[3], hi[3];
    mesh_bounds(&stock, lo, hi);
    shape_translate(&stock, 0, 0, -hi[2]);
    shape_translate(&target, 0, 0, -hi[2]);
    Error err = { { 0 } };
    bool ok = layers_build_one(&stock, &target, cfg, out, &err);
    if (!ok) fprintf(stderr, "%s\n", err.msg);
    CHECK(ok);
    mesh_free(&stock);
    mesh_free(&target);
    return ok;
}

typedef struct { Case c; HeightMap stock, target, result; } Run;

static void run_verify(Run *r, const Config *cfg)
{
    heightmap_from_layers(&r->c.layers, false, tool_radius(cfg), &r->stock);
    heightmap_from_layers(&r->c.layers, true, tool_radius(cfg), &r->target);
    sim_verify(&r->stock, &r->target, &r->c.segments, r->c.layers.stock_bottom, cfg, &r->result, &r->c.issues);
}

/* The whole chain on the two meshes (freed), then verification into r.c.issues. */
static Run verify_job(Mesh stock, Mesh target, const Config *cfg)
{
    Run r;
    memset(&r, 0, sizeof r);
    r.c = run_case(&stock, &target, NULL, cfg);
    mesh_free(&stock);
    mesh_free(&target);
    if (!r.c.ok) { fprintf(stderr, "%s\n", r.c.err.msg); CHECK(0); return r; }
    run_verify(&r, cfg);
    return r;
}

/* Plans the plate (nothing to cut), then replaces the segments with hand-written gcode. */
/* Plans the two meshes (freed), then replaces the segments with hand-written gcode. */
static Run verify_gcode_on(Mesh stock, Mesh target, const char *text, const Config *cfg)
{
    Run r;
    memset(&r, 0, sizeof r);
    bool ok = case_plan(&stock, &target, NULL, cfg, &r.c);
    mesh_free(&stock);
    mesh_free(&target);
    CHECK(ok);
    if (!ok) return r;
    ok = gcode_parse(text, cfg->rapid_rate, &r.c.segments, &r.c.err);
    if (!ok) fprintf(stderr, "%s\n", r.c.err.msg);
    CHECK(ok);
    /* hand-written programs cut at full depth in one pass: that is not what they are about */
    Config deep = *cfg;
    deep.depth_per_pass = 100;
    if (ok) run_verify(&r, &deep);
    return r;
}

static Run verify_gcode(const char *text, const Config *cfg) { return verify_gcode_on(plate(), plate(), text, cfg); }

/* The thickness a leftover issue reports ("up to X mm thick"); -1 if absent. */
static double leftover_mm(const Issue *is)
{
    const char *p = strstr(is->message, "up to ");
    double v = -1;
    if (!p || sscanf(p, "up to %lf mm thick", &v) != 1) return -1;
    return v;
}

/* Full-depth G1 passes along x = xs[k] (or y when vertical is false) across the plate. */
static char *passes_gcode(const double *v, int n, bool vertical)
{
    StrBuf sb = { 0 };
    sb_printf(&sb, "G21 G90 G17 G94\nG0 Z5\nM3 S18000\n");
    for (int k = 0; k < n; k++) {
        if (vertical) sb_printf(&sb, "G0 X%.3f Y-5\nG0 Z1\nG1 Z-3.3 F100\nG1 Y35 F300\nG0 Z5\n", v[k]);
        else sb_printf(&sb, "G0 X-5 Y%.3f\nG0 Z1\nG1 Z-3.3 F100\nG1 X65 F300\nG0 Z5\n", v[k]);
    }
    sb_printf(&sb, "M5\nM2\n");
    return sb.data;
}

static void run_free(Run *r)
{
    case_free(&r->c);
    heightmap_free(&r->stock);
    heightmap_free(&r->target);
    heightmap_free(&r->result);
}

static Segment seg(double x0, double y0, double z0, double x1, double y1, double z1, bool cutting)
{
    Segment s = { x0, y0, z0, x1, y1, z1, cutting, 1, 0 };
    return s;
}

/* ---- heightmaps ---- */

TEST(heightmap_of_plate_with_hole)
{
    Config cfg = make_cfg();
    double hole[1][3] = { { 20, 15, 6 } };
    Mesh target = shape_plate(60, 30, 3, hole, 1, 64);
    add_rect_hole(&target, 40, 10, 50, 20, 2, 3);       /* a 1 mm deep pocket */
    Layers L;
    if (!build_layers(plate(), target, &cfg, &L)) return;
    HeightMap s, t;
    heightmap_from_layers(&L, false, 1.0, &s);
    heightmap_from_layers(&L, true, 1.0, &t);
    CHECK_NEAR(t.floor, -4.0, 1e-6);
    CHECK_NEAR(t.grid.cell, 0.05, 1e-12);                /* sim_cell(2.0) */
    CHECK_NEAR(t.grid.x0, -3.0, 1e-9);                   /* margin: tool radius + 2 */
    CHECK_NEAR(t.grid.y0, -3.0, 1e-9);
    CHECK(t.grid.nx == 1320 && t.grid.ny == 720);
    CHECK(s.grid.nx == t.grid.nx && s.grid.ny == t.grid.ny);
    CHECK_NEAR(at(&t, 5, 5), 0.0, 1e-6);                 /* on the plate */
    CHECK_NEAR(at(&t, 59.9, 29.9), 0.0, 1e-6);
    CHECK_NEAR(at(&t, 20, 15), -4.0, 1e-6);              /* in the hole */
    CHECK_NEAR(at(&t, 22.9, 15), -4.0, 1e-6);
    CHECK_NEAR(at(&t, 23.1, 15), 0.0, 1e-6);
    CHECK_NEAR(at(&t, 45, 15), -1.0, 1e-6);              /* pocket floor */
    CHECK_NEAR(at(&t, -0.1, 15), -4.0, 1e-6);            /* outside */
    CHECK_NEAR(at(&t, 60.1, 15), -4.0, 1e-6);
    CHECK_NEAR(at(&t, 30, -2.9), -4.0, 1e-6);
    CHECK_NEAR(at(&s, 20, 15), 0.0, 1e-6);               /* the stock has no hole */
    CHECK_NEAR(at(&s, 45, 15), 0.0, 1e-6);
    CHECK_NEAR(at(&s, 60.1, 15), -4.0, 1e-6);
    heightmap_free(&s);
    heightmap_free(&t);
    layers_free(&L);
}

TEST(heightmap_negative_coordinates)
{
    Config cfg = make_cfg();
    double hole[1][3] = { { 20, 15, 6 } };
    Mesh stock = plate(), target = shape_plate(60, 30, 3, hole, 1, 64);
    shape_translate(&stock, -100, -50, -7);
    shape_translate(&target, -100, -50, -7);
    Layers L;
    if (!build_layers(stock, target, &cfg, &L)) return;
    HeightMap t;
    heightmap_from_layers(&L, true, 1.5, &t);
    CHECK_NEAR(t.grid.x0, -103.5, 1e-9);
    CHECK_NEAR(t.grid.y0, -53.5, 1e-9);
    CHECK_NEAR(t.grid.x0 + t.grid.nx * t.grid.cell, -36.5, 1e-6);
    CHECK_NEAR(t.grid.y0 + t.grid.ny * t.grid.cell, -16.5, 1e-6);
    CHECK_NEAR(at(&t, -95, -45), 0.0, 1e-6);
    CHECK_NEAR(at(&t, -80, -35), -4.0, 1e-6);
    CHECK_NEAR(at(&t, -100.1, -45), -4.0, 1e-6);
    CHECK_NEAR(at(&t, -99.9, -45), 0.0, 1e-6);
    CHECK_NEAR(at(&t, -40.1, -20.1), 0.0, 1e-6);
    CHECK_NEAR(at(&t, -39.9, -20.1), -4.0, 1e-6);
    heightmap_free(&t);
    layers_free(&L);
}

TEST(apply_lowers_only_cells_under_the_tool)
{
    Config cfg = make_cfg();
    Layers L;
    if (!build_layers(plate(), plate(), &cfg, &L)) return;
    HeightMap h;
    heightmap_from_layers(&L, false, 1.0, &h);
    double bottom = L.stock_bottom;

    Segment a = seg(10, 10, -1, 20, 10, -1, true);
    CHECK(!sim_apply(&h, &a, 1.0, 1.0, bottom));         /* cutting moves never report */
    CHECK_NEAR(at(&h, 15, 10), -1, 1e-6);
    CHECK_NEAR(at(&h, 15, 10.9), -1, 1e-6);
    CHECK_NEAR(at(&h, 15, 9.1), -1, 1e-6);
    CHECK_NEAR(at(&h, 15, 11.1), 0, 1e-6);
    CHECK_NEAR(at(&h, 15, 8.9), 0, 1e-6);
    CHECK_NEAR(at(&h, 9.1, 10), -1, 1e-6);               /* the round ends */
    CHECK_NEAR(at(&h, 8.8, 10), 0, 1e-6);
    CHECK_NEAR(at(&h, 20.9, 10), -1, 1e-6);
    CHECK_NEAR(at(&h, 21.2, 10), 0, 1e-6);
    CHECK_NEAR(at(&h, 20.8, 10.8), 0, 1e-6);             /* outside the end disc */

    /* sloped: each cell gets the lowest tip Z of the moves that reach it */
    Segment b = seg(10, 20, 0, 20, 20, -2, true);
    sim_apply(&h, &b, 1.0, 1.0, bottom);
    /* cell centre (15.025, 20.025): reached up to x = 15.025 + sqrt(1 - 0.025^2), where z = -1.20494 */
    CHECK_NEAR(at(&h, 15.025, 20.025), -1.20494, 1e-4);
    /* (9.525, 20.025) is reached up to x = 10.5247, where z = -0.10494 */
    CHECK_NEAR(at(&h, 9.525, 20.025), -0.10494, 1e-4);

    /* below the stock bottom: no material left */
    Segment c = seg(30, 10, -5, 40, 10, -5, true);
    sim_apply(&h, &c, 1.0, 1.0, bottom);
    CHECK(at(&h, 35, 10) == h.floor);
    Segment c2 = seg(30, 25, bottom, 40, 25, bottom, true);    /* exactly at the bottom: through_extra 0 */
    sim_apply(&h, &c2, 1.0, 1.0, bottom);
    CHECK(at(&h, 35, 25) == h.floor);

    /* rapids report touching material, unless they stay above it */
    Segment d = seg(30, 20, 1, 40, 20, 1, false);
    CHECK(!sim_apply(&h, &d, 1.0, 1.0, bottom));
    Segment e = seg(30, 20, -1, 40, 20, -1, false);
    CHECK(sim_apply(&h, &e, 1.0, 1.0, bottom));
    CHECK_NEAR(at(&h, 35, 20), -1, 1e-6);
    CHECK(!sim_apply(&h, &e, 1.0, 1.0, bottom));         /* now the slot is empty */
    heightmap_free(&h);
    layers_free(&L);
}

TEST(apply_fraction_stops_midway)
{
    Config cfg = make_cfg();
    Layers L;
    if (!build_layers(plate(), plate(), &cfg, &L)) return;
    HeightMap h;
    heightmap_from_layers(&L, false, 1.0, &h);
    Segment a = seg(10, 10, -1, 20, 10, -1, true);
    sim_apply(&h, &a, 0.5, 1.0, L.stock_bottom);
    CHECK_NEAR(at(&h, 12, 10), -1, 1e-6);
    CHECK_NEAR(at(&h, 15.9, 10), -1, 1e-6);
    CHECK_NEAR(at(&h, 16.1, 10), 0, 1e-6);
    CHECK_NEAR(at(&h, 19, 10), 0, 1e-6);
    Segment b = seg(10, 20, 0, 20, 20, -2, true);
    sim_apply(&h, &b, 0.5, 1.0, L.stock_bottom);
    CHECK_NEAR(at(&h, 15.025, 20.025), -1, 1e-6);        /* the tip stops at (15, 20, -1) */
    CHECK_NEAR(at(&h, 16.1, 20), 0, 1e-6);
    Segment c = seg(30, 10, 1, 40, 10, -1, false);
    CHECK(!sim_apply(&h, &c, 0.4, 1.0, L.stock_bottom));  /* stops at z = 0.2, above the stock */
    CHECK(sim_apply(&h, &c, 0.6, 1.0, L.stock_bottom));
    heightmap_free(&h);
    layers_free(&L);
}

/* ---- verification of generated jobs ---- */

TEST(drilled_hole_verifies_clean)
{
    Config cfg = make_cfg();
    double hole[1][3] = { { 20, 15, 2 } };
    Run r = verify_job(plate(), shape_plate(60, 30, 3, hole, 1, 64), &cfg);
    if (r.c.ok) {
        CHECK(r.c.features.count == 1 && r.c.features.items[0].kind == FEAT_DRILL);
        CHECK_ISSUES(r.c.issues.count == 0, &r.c.issues);
        CHECK(at(&r.result, 20, 15) == r.result.floor);
    }
    run_free(&r);
}

/* Plate with two drills, a bore, a through slot, a blind pocket and a trimmed corner. */
TEST(bore_slot_trim_and_pocket_have_no_errors)
{
    Config cfg = make_cfg();
    Mesh target = trimmed_plate();
    add_circle_hole(&target, 30, 5, 2, 0, 3);
    add_circle_hole(&target, 50, 22, 5, 0, 3);
    add_rect_hole(&target, 20, 12, 32, 15, 0, 3);
    add_rect_hole(&target, 40, 5, 50, 11, 2, 3);
    add_circle_hole(&target, 5, 5, 2, 0, 3);
    Run r = verify_job(plate(), target, &cfg);
    if (r.c.ok) {
        int kinds[4] = { 0 };
        for (int i = 0; i < r.c.features.count; i++) kinds[r.c.features.items[i].kind]++;
        CHECK(kinds[FEAT_DRILL] == 2 && kinds[FEAT_BORE] == 1 && kinds[FEAT_CONTOUR] == 2 && kinds[FEAT_POCKET] == 1);
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK(count_issues(&r.c.issues, "gouge", SEV_ERROR) == 0);
        CHECK(count_issues(&r.c.issues, "rapid_in_material", SEV_ERROR) == 0);
        /* the trimmed corner's offcut, and the 1 mm core the 5 mm bore leaves (helix radius 1.5,
           tool radius 1): both through, so both come free */
        CHECK_ISSUES(count_issues(&r.c.issues, "loose_piece", SEV_WARNING) == 2, &r.c.issues);
        bool offcut = false, core = false;
        for (int i = 0; i < r.c.issues.count; i++) {
            const Issue *p = &r.c.issues.items[i];
            if (strcmp(p->code, "loose_piece") != 0) continue;
            if (strstr(p->message, "8.0 x 8.0") && fabs(p->x - 4) < 0.1 && fabs(p->y - 26) < 0.1) offcut = true;
            if (strstr(p->message, "1.0 x 1.0") && fabs(p->x - 50) < 0.1 && fabs(p->y - 22) < 0.1) core = true;
        }
        CHECK(offcut);
        CHECK(core);
        CHECK(at(&r.result, 4, 26) == r.result.floor);   /* the offcut counts as removed */
        CHECK_NEAR(at(&r.result, 45, 8), -1, 1e-6);      /* pocket floor */
        CHECK(at(&r.result, 50, 22) == r.result.floor);  /* bore */
        CHECK(at(&r.result, 26, 13.5) == r.result.floor);   /* slot */
    }
    run_free(&r);
}

/* A counterbore around a hole the stock already has: the ring to remove is narrower than the tool,
   so the tool centre has to run in the hole. Twice the tool wide it is one helix, wider a pocket. */
static void check_counterbore(double hole, double d, FeatureKind kind)
{
    Config cfg = make_cfg();
    double holes[1][3] = { { 30, 15, hole } };
    Mesh target = plate();
    add_circle_hole(&target, 30, 15, hole, 0, 1.5);
    add_circle_hole(&target, 30, 15, d, 1.5, 3);
    Run r = verify_job(shape_plate(60, 30, 3, holes, 1, 64), target, &cfg);
    if (r.c.ok) {
        CHECK(r.c.features.count == 1 && r.c.features.items[0].kind == kind);
        CHECK_ISSUES(r.c.issues.count == 0, &r.c.issues);
        double mid = (hole + d) / 4;                                  /* radius at the middle of the ring */
        CHECK_NEAR(at(&r.result, 30 + mid, 15), -1.5, 1e-6);
        CHECK_NEAR(at(&r.result, 30, 15 - mid), -1.5, 1e-6);
        CHECK_NEAR(at(&r.result, 30 + d / 2 + 0.2, 15), 0, 1e-6);     /* the wall is untouched */
    }
    run_free(&r);
}

TEST(counterbore_around_a_stock_hole_is_cut)
{
    check_counterbore(2.1, 4, FEAT_BORE);
    check_counterbore(3.4, 5, FEAT_POCKET);
}

/* A ramp across the whole plate, 2 mm deep over 12 mm: one slope, cut in passes that move in Y and Z
   together, leaving the surface within the finishing precision and nothing to report. */
TEST(open_ramp_is_cut_to_the_surface)
{
    Config cfg = make_cfg();
    Run r = verify_job(plate(), shape_ramp_plate(60, 30, 3, 0, 60, 12, 1), &cfg);
    if (r.c.ok) {
        CHECK(r.c.features.count == 1 && r.c.features.items[0].kind == FEAT_SLOPE);
        if (r.c.features.count == 1) {
            CHECK_NEAR(r.c.features.items[0].z_top, 0, 1e-9);
            CHECK_NEAR(r.c.features.items[0].z_bottom, -2, 1e-9);
        }
        CHECK_ISSUES(r.c.issues.count == 0, &r.c.issues);
        /* the ramp is z = -2 + y / 6 from the stock top */
        double ys[4] = { 0.5, 3, 6, 11 };
        for (int k = 0; k < 4; k++) {
            double want = -2 + ys[k] / 6;
            CHECK(at(&r.result, 30, ys[k]) >= want - 1e-3);
            CHECK(at(&r.result, 30, ys[k]) <= want + 0.01);
            CHECK(at(&r.result, 2.3, ys[k]) <= want + 0.01);
        }
        CHECK_NEAR(at(&r.result, 30, 13.5), 0, 1e-6);         /* the flat top behind the ramp */
        bool sloped_move = false;
        double deepest_pass = 0;
        for (int i = 0; i < r.c.toolpath.count; i++) {
            const Move *m = &r.c.toolpath.items[i], *p = i ? &r.c.toolpath.items[i - 1] : m;
            if (m->kind == MOVE_FEED && m->y != p->y && m->z != p->z) sloped_move = true;
            if (m->kind == MOVE_FEED && m->z < deepest_pass) deepest_pass = m->z;
        }
        CHECK(sloped_move);
        CHECK(deepest_pass >= -2 - 1e-9);
    }
    run_free(&r);
}

/* With a wall at each side the flat tool cannot follow the slope right up to the wall: it leaves a
   thin wedge there, which is reported but is no error. Nothing is gouged. */
TEST(ramp_between_walls_leaves_a_wedge_at_each_wall)
{
    Config cfg = make_cfg();
    Run r = verify_job(plate(), shape_ramp_plate(60, 30, 3, 20, 40, 12, 1), &cfg);
    if (r.c.ok) {
        CHECK(r.c.features.count == 1 && r.c.features.items[0].kind == FEAT_SLOPE);
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_WARNING) == 2, &r.c.issues);
        CHECK(count_issues(&r.c.issues, "gouge", SEV_ERROR) == 0);
        CHECK(at(&r.result, 30, 6) <= -1 + 0.01);
        CHECK(at(&r.result, 30, 6) >= -1 - 1e-3);
        CHECK_NEAR(at(&r.result, 19.5, 6), 0, 1e-6);          /* the walls are untouched */
        CHECK_NEAR(at(&r.result, 40.5, 6), 0, 1e-6);
    }
    run_free(&r);
}

/* A groove with sloped sides running along X: the passes run up and down each side (in Y and Z),
   not along the groove, where a flat tool would leave a stair at every pass. */
TEST(groove_sides_are_cut_along_their_own_slope)
{
    Config cfg = make_cfg();
    double groove[6][2] = { { 0, 3 }, { 4, 3 }, { 8, 1 }, { 12, 1 }, { 16, 3 }, { 20, 3 } };
    Run r = verify_job(shape_plate(40, 20, 3, NULL, 0, 0), shape_profile_plate(40, groove, 6), &cfg);
    if (r.c.ok) {
        int slopes = 0, pockets = 0, along = 0, across = 0;
        for (int i = 0; i < r.c.features.count; i++) {
            slopes += r.c.features.items[i].kind == FEAT_SLOPE;
            pockets += r.c.features.items[i].kind == FEAT_POCKET;
        }
        CHECK(slopes == 2 && pockets == 1);
        for (int i = 1; i < r.c.toolpath.count; i++) {
            const Move *m = &r.c.toolpath.items[i], *p = &r.c.toolpath.items[i - 1];
            if (m->kind != MOVE_FEED || m->z == p->z) continue;
            if (m->y != p->y && m->x == p->x) along++;
            if (m->x != p->x) across++;
        }
        /* the few sloped moves in X are the rounded corners of the pass along the boundary */
        CHECK(along > 1000);
        CHECK(along > 5 * across);
        CHECK(count_issues(&r.c.issues, "gouge", SEV_ERROR) == 0);
        CHECK_NEAR(at(&r.result, 20, 10), -2, 1e-6);           /* the flat bottom, not deeper */
        CHECK(at(&r.result, 20, 6) <= -1 + 0.02 && at(&r.result, 20, 6) >= -1 - 0.02);
        CHECK(at(&r.result, 20, 14) <= -1 + 0.02 && at(&r.result, 20, 14) >= -1 - 0.02);
    }
    run_free(&r);
}

/* A second target body standing on the ramp: the ramp's face continues inside it, but there it is
   not the top of the part. The body is kept, and is a wall for the slope. */
TEST(body_standing_on_a_slope_is_kept)
{
    Config cfg = make_cfg();
    Mesh stock = plate();
    Mesh bodies[2] = { shape_ramp_plate(60, 30, 3, 0, 60, 12, 1), box("pin", 25, 2, 0, 35, 6, 3) };
    shape_translate(&stock, 0, 0, -3);
    for (int i = 0; i < 2; i++) shape_translate(&bodies[i], 0, 0, -3);
    MeshList s = { &stock, 1, 1 }, t = { bodies, 2, 2 }, none = { 0 };
    Layers L; FeatureList F = { 0 }; Toolpath tp = { 0 }; IssueList issues = { 0 }; Error err = { { 0 } };
    StrBuf g = { 0 }; SegmentList segs = { 0 };
    bool ok = layers_build(&s, &t, &cfg, &L, &issues, &err) && features_find(&L, &cfg, &F, &err);
    CHECK(ok);
    if (ok) {
        features_order(&F, &cfg);
        CHECK(toolpath_build(&L, &F, &none, &cfg, &tp, &issues, &err));
        gcode_write(&tp, &F, &cfg, &g);
        CHECK(gcode_parse(g.data, cfg.rapid_rate, &segs, &err));
        HeightMap st, tg, res;
        heightmap_from_layers(&L, false, 1, &st);
        heightmap_from_layers(&L, true, 1, &tg);
        sim_verify(&st, &tg, &segs, L.stock_bottom, &cfg, &res, &issues);
        CHECK_NEAR(at(&tg, 30, 4), 0, 1e-6);                  /* the pin's top, not the ramp under it */
        CHECK_NEAR(at(&res, 30, 4), 0, 1e-6);
        CHECK(at(&res, 10, 4) < -1);                          /* the ramp beside it is cut */
        CHECK(count_issues(&issues, "gouge", SEV_ERROR) == 0);
        heightmap_free(&st); heightmap_free(&tg); heightmap_free(&res);
        segments_free(&segs); sb_free(&g); toolpath_free(&tp); features_free(&F); layers_free(&L);
    }
    issues_free(&issues);
    mesh_free(&stock); mesh_free(&bodies[0]); mesh_free(&bodies[1]);
}

/* A cut 0.5 mm into a ramp is a gouge whatever the ramp's angle: on a steep one the nearest lower
   bit of target is only a cell away, which must not make the cut look like a graze. */
TEST(cut_into_a_slope_is_a_gouge_at_any_angle)
{
    double runs[3] = { 12, 1.9, 1.0 };                       /* slopes of 0.17, 1.05 and 2 */
    for (int k = 0; k < 3; k++) {
        Config cfg = make_cfg();
        Layers L;
        bool ok = build_layers(plate(), shape_ramp_plate(60, 30, 3, 0, 60, runs[k], 1), &cfg, &L);
        if (!ok) continue;
        HeightMap tg, surf, res;
        heightmap_from_layers(&L, true, tool_radius(&cfg), &tg);
        heightmap_copy(&tg, &surf);
        for (int iy = 0; iy < tg.grid.ny; iy++)
            for (int ix = 0; ix < tg.grid.nx; ix++) {
                double x = tg.grid.x0 + (ix + 0.5) * tg.grid.cell, y = tg.grid.y0 + (iy + 0.5) * tg.grid.cell;
                if (x > 10 && x < 50 && y > 0.25 * runs[k] && y < 0.75 * runs[k])
                    surf.h[(size_t)iy * (size_t)tg.grid.nx + (size_t)ix] -= 0.5f;
            }
        SegmentList none = { 0 };
        IssueList issues = { 0 };
        sim_verify(&surf, &tg, &none, L.stock_bottom, &cfg, &res, &issues);
        CHECK_ISSUES(count_issues(&issues, "gouge", SEV_ERROR) == 1, &issues);
        issues_free(&issues);
        heightmap_free(&tg); heightmap_free(&surf); heightmap_free(&res);
        layers_free(&L);
    }
}

static const double GROOVE[6][2] = { { 0, 3 }, { 4, 3 }, { 8, 1 }, { 12, 1 }, { 16, 3 }, { 20, 3 } };

/* A grooved 3D stock cut shorter: one through contour along the new end, the offcut comes free, the
   groove (the stock's own sloped faces) is not touched, and no pass runs where the groove is empty. */
TEST(trim_of_a_3d_stock_is_cut_and_verified)
{
    Config cfg = make_cfg();
    Run r = verify_job(shape_profile_plate(40, GROOVE, 6), shape_profile_plate(30, GROOVE, 6), &cfg);
    if (r.c.ok) {
        CHECK(r.c.features.count == 1);
        if (r.c.features.count == 1) {
            const Feature *f = &r.c.features.items[0];
            CHECK(f->kind == FEAT_CONTOUR && f->through);
            CHECK_NEAR(f->z_top, 0, 1e-9);
            CHECK_NEAR(f->z_bottom, -3, 1e-9);
        }
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK_ISSUES(count_issues(&r.c.issues, "loose_piece", SEV_WARNING) == 1, &r.c.issues);
        CHECK(at(&r.result, 35, 2) == r.result.floor);           /* the offcut */
        CHECK(at(&r.result, 31, 10) == r.result.floor);          /* the kerf */
        CHECK_NEAR(at(&r.result, 20, 2), 0, 1e-6);               /* the part: top, groove bottom */
        CHECK_NEAR(at(&r.result, 20, 10), -2, 1e-6);
        /* above the groove's bottom (z -2) the cut only runs where the plate is, not across the groove */
        bool in_groove = false, at_bottom = false;
        for (int i = 1; i < r.c.toolpath.count; i++) {
            const Move *m = &r.c.toolpath.items[i], *p = &r.c.toolpath.items[i - 1];
            if (m->kind != MOVE_FEED) continue;
            double y = (m->y + p->y) / 2;
            if (m->z > -1.9 && p->z > -1.9 && m->z < 0 && y > 9 && y < 11 && fabs(m->y - p->y) < 1) in_groove = true;
            if (m->z < -2.1 && y > 9 && y < 11) at_bottom = true;
        }
        CHECK(!in_groove);
        CHECK(at_bottom);
    }
    run_free(&r);
}

/* A tall ramp trimmed at its side: the cut runs straight along the new end from the first pass to the
   last, at every depth, and never comes nearer the part than the tool radius, although the ramp is a
   single layer. */
TEST(trim_across_a_tall_slope_stays_off_the_part)
{
    Config cfg = make_cfg();
    cfg.flute_length = 20;
    Run r = verify_job(shape_ramp_plate(60, 30, 12, 0, 60, 30, 2), shape_ramp_plate(50, 30, 12, 0, 50, 30, 2), &cfg);
    if (r.c.ok) {
        CHECK(r.c.features.count == 1 && r.c.features.items[0].kind == FEAT_CONTOUR);
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        double nearest = INFINITY, deepest_step = 0, last_z = 0;
        for (int i = 1; i < r.c.toolpath.count; i++) {
            const Move *m = &r.c.toolpath.items[i], *p = &r.c.toolpath.items[i - 1];
            if (m->kind != MOVE_FEED) continue;
            if (m->z < 0 && m->y > 0 && m->y < 30) nearest = fmin(nearest, fmin(m->x, p->x));
            if (m->z < last_z) { deepest_step = fmax(deepest_step, last_z - m->z); last_z = m->z; }
        }
        CHECK(nearest >= 50 + tool_radius(&cfg) - 1e-6);          /* the part ends at x = 50 */
        CHECK(deepest_step <= cfg.depth_per_pass + 1e-6);
    }
    run_free(&r);
}

/* A hole of the tool's size where the 3D stock already has a smaller one: still a drill. */
TEST(hole_over_a_pilot_hole_in_a_3d_stock_is_a_drill)
{
    Config cfg = make_cfg();
    Mesh stock = shape_profile_plate(40, GROOVE, 6), target = shape_profile_plate(40, GROOVE, 6);
    add_circle_hole(&stock, 20, 2, 1.0, 0, 3);
    add_circle_hole(&target, 20, 2, 2.0, 0, 3);
    Run r = verify_job(stock, target, &cfg);
    if (r.c.ok) {
        CHECK(r.c.features.count == 1 && r.c.features.items[0].kind == FEAT_DRILL);
        CHECK_ISSUES(r.c.issues.count == 0, &r.c.issues);
        CHECK(at(&r.result, 20.6, 2) == r.result.floor);
    }
    run_free(&r);
}

/* A stock with a closed cavity: when a cut breaks through the cavity's roof, the surface there is the
   cavity's floor, not the tool tip. */
TEST(cut_into_a_hollow_drops_to_the_material_below)
{
    Config cfg = make_cfg();
    Mesh stock = shape_profile_plate(40, GROOVE, 6), target = shape_profile_plate(30, GROOVE, 6);
    Loop cavity = loop_rect(5, 16.5, 15, 19.5);
    shape_add_walls(&stock, cavity, 1, 2);
    shape_add_walls(&target, cavity, 1, 2);
    loop_free(&cavity);
    Layers L;
    if (build_layers(stock, target, &cfg, &L)) {
        HeightMap h;
        heightmap_from_layers(&L, false, tool_radius(&cfg), &h);
        CHECK(h.voids != NULL);
        CHECK_NEAR(at(&h, 10, 18), 0, 1e-6);
        Segment above = seg(8, 18, -0.9, 12, 18, -0.9, true), through = seg(8, 18, -1.0, 12, 18, -1.0, true);
        sim_apply(&h, &above, 1.0, 0.4, L.stock_bottom);
        CHECK_NEAR(at(&h, 10, 18), -0.9, 1e-6);                  /* a skin of the roof is left */
        sim_apply(&h, &through, 1.0, 0.4, L.stock_bottom);
        CHECK_NEAR(at(&h, 10, 18), -2, 1e-6);                    /* through the roof: the cavity's floor */
        CHECK_NEAR(at(&h, 10, 17.2), 0, 1e-6);                   /* beside the cut nothing changed */
        HeightMap copy;
        heightmap_copy(&h, &copy);
        CHECK(copy.voids == h.voids);
        heightmap_free(&copy);
        heightmap_free(&h);
        layers_free(&L);
    }
}

TEST(window_slug_is_loose_piece_warning)
{
    Config cfg = make_cfg();
    Mesh target = plate();
    add_rect_hole(&target, 20, 10, 40, 20, 0, 3);
    Run r = verify_job(plate(), target, &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(count_issues(&r.c.issues, "loose_piece", SEV_WARNING) == 1, &r.c.issues);
        const Issue *p = find_issue(&r.c.issues, "loose_piece", SEV_WARNING);
        if (p) {
            CHECK_CONTAINS(p->message, "16.0 x 6.0");
            CHECK(p->has_location);
            CHECK_NEAR(p->x, 30, 0.05);
            CHECK_NEAR(p->y, 15, 0.05);
        }
        CHECK(count_issues(&r.c.issues, "leftover", SEV_ERROR) == 0);
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK(at(&r.result, 30, 15) == r.result.floor);
        /* four sharp corners: corner to tool arc is (sqrt(2) - 1) r = 0.41 */
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_WARNING) == 4, &r.c.issues);
        for (int i = 0; i < r.c.issues.count; i++)
            if (strcmp(r.c.issues.items[i].code, "leftover") == 0) CHECK_NEAR(leftover_mm(&r.c.issues.items[i]), 0.41, 0.06);
    }
    run_free(&r);
}

TEST(sharp_inner_corners_are_leftover_warnings)
{
    Config cfg = make_cfg();
    Mesh target = plate();
    add_rect_hole(&target, 20, 10, 30, 16, 2, 3);       /* 1 mm deep pocket, square corners */
    Run r = verify_job(plate(), target, &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_WARNING) == 4, &r.c.issues);
        double corners[4][2] = { { 20, 10 }, { 30, 10 }, { 30, 16 }, { 20, 16 } };
        for (int i = 0; i < r.c.issues.count; i++) {
            const Issue *is = &r.c.issues.items[i];
            if (strcmp(is->code, "leftover") != 0) continue;
            CHECK(is->has_location);
            bool near = false;
            for (int k = 0; k < 4; k++) near = near || hypot(is->x - corners[k][0], is->y - corners[k][1]) < 0.5;
            CHECK(near);
            CHECK_NEAR(leftover_mm(is), 0.41, 0.06);
        }
    }
    run_free(&r);
}

TEST(slot_narrower_than_tool_is_leftover_error)
{
    Config cfg = make_cfg();
    Mesh target = plate();
    add_rect_hole(&target, 20, 10, 40, 11.5, 0, 3);
    Run r = verify_job(plate(), target, &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_ERROR) == 1, &r.c.issues);
        const Issue *e = find_issue(&r.c.issues, "leftover", SEV_ERROR);
        if (e) {
            CHECK(e->has_location);
            CHECK(e->x > 20 && e->x < 40 && e->y > 10 && e->y < 11.5);
        }
        CHECK(count_issues(&r.c.issues, "gouge", SEV_ERROR) == 0);
    }
    run_free(&r);
}

TEST(gouging_gcode_is_error)
{
    Config cfg = make_cfg();
    /* plunges with a feed into the plate at x = 5, then cuts across it */
    Run r = verify_gcode("G21 G90 G17 G94\nG0 Z5\nM3 S18000\nG0 X5 Y15\nG0 Z1\nG1 Z-1 F100\n"
                         "G1 X65 F300\nG0 Z5\nM5\nM2\n", &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(count_issues(&r.c.issues, "gouge", SEV_ERROR) == 1, &r.c.issues);
        const Issue *g = find_issue(&r.c.issues, "gouge", SEV_ERROR);
        if (g) {
            CHECK_CONTAINS(g->message, "1.00 mm");
            CHECK(g->has_location);
            CHECK_NEAR(g->x, 32.107, 0.05);                /* [5, 60] x [14, 16] and the half disc at x = 5 */
            CHECK_NEAR(g->y, 15, 0.1);
        }
        CHECK(count_issues(&r.c.issues, "rapid_in_material", SEV_ERROR) == 0);   /* the plunge is a feed */
    }
    run_free(&r);
}

TEST(skipped_feature_is_leftover_error)
{
    Config cfg = make_cfg();
    double hole[1][3] = { { 5, 5, 2 } };
    Mesh stock = plate(), target = shape_plate(60, 30, 3, hole, 1, 64);
    add_rect_hole(&target, 20, 12, 32, 15, 0, 3);
    Run r;
    memset(&r, 0, sizeof r);
    bool ok = case_plan(&stock, &target, NULL, &cfg, &r.c);
    mesh_free(&stock);
    mesh_free(&target);
    CHECK(ok);
    if (ok) {
        int slot = -1;
        for (int i = 0; i < r.c.features.count; i++) if (r.c.features.items[i].kind == FEAT_CONTOUR) slot = i;
        CHECK(slot >= 0);
        int n = 0;
        for (int m = 0; m < r.c.toolpath.count; m++)
            if (r.c.toolpath.items[m].feature != slot) r.c.toolpath.items[n++] = r.c.toolpath.items[m];
        CHECK(n < r.c.toolpath.count);
        r.c.toolpath.count = n;
        ok = case_write(&r.c, &cfg);
        CHECK(ok);
    }
    if (ok) {
        run_verify(&r, &cfg);
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_ERROR) == 1, &r.c.issues);
        const Issue *e = find_issue(&r.c.issues, "leftover", SEV_ERROR);
        if (e) {
            CHECK_NEAR(e->x, 26, 0.1);
            CHECK_NEAR(e->y, 13.5, 0.1);
        }
        CHECK(count_issues(&r.c.issues, "gouge", SEV_ERROR) == 0);
        CHECK(count_issues(&r.c.issues, "rapid_in_material", SEV_ERROR) == 0);
        CHECK(at(&r.result, 5, 5) == r.result.floor);    /* the drill still ran */
    }
    run_free(&r);
}

/* A pass that takes more than depth_per_pass of material at once is an error, wherever it comes from:
   here a hand-written slot cut 2 mm deep in one go, with 0.5 mm allowed. */
TEST(pass_deeper_than_depth_per_pass_is_error)
{
    Config cfg = make_cfg();
    Mesh stock = plate(), target = plate();
    Case c;
    CHECK(case_plan(&stock, &target, NULL, &cfg, &c));
    mesh_free(&stock); mesh_free(&target);
    const char *deep = "G21 G90 G17 G94\nG0 Z5.000\nM3 S10000\nG0 X10.000 Y15.000\nG1 Z-2.000 F100\nG1 X20.000 F300\nG0 Z5.000\nM5\nM2\n";
    const char *fine = "G21 G90 G17 G94\nG0 Z5.000\nM3 S10000\nG0 X10.000 Y15.000\nG1 Z-0.500 F100\nG1 X20.000 F300\n"
                       "G1 Z-1.000 F100\nG1 X10.000 F300\nG0 Z5.000\nM5\nM2\n";
    const char *texts[2] = { deep, fine };
    for (int k = 0; k < 2; k++) {
        SegmentList segs = { 0 };
        IssueList issues = { 0 };
        HeightMap st, tg, res;
        CHECK(gcode_parse(texts[k], cfg.rapid_rate, &segs, &c.err));
        heightmap_from_layers(&c.layers, false, tool_radius(&cfg), &st);
        heightmap_from_layers(&c.layers, true, tool_radius(&cfg), &tg);
        sim_verify(&st, &tg, &segs, c.layers.stock_bottom, &cfg, &res, &issues);
        CHECK_ISSUES(count_issues(&issues, "deep_cut", SEV_ERROR) == (k == 0 ? 1 : 0), &issues);
        if (k == 0) {
            const Issue *is = find_issue(&issues, "deep_cut", SEV_ERROR);
            CHECK(is && strstr(is->message, "2.00 mm") != NULL);
        }
        heightmap_free(&st); heightmap_free(&tg); heightmap_free(&res);
        segments_free(&segs);
        issues_free(&issues);
    }
    case_free(&c);
}

TEST(rapid_through_material_is_error)
{
    Config cfg = make_cfg();
    Run r = verify_gcode("G21 G90 G17 G94\nG0 Z5\nM3 S18000\nG0 X-5 Y15\nG0 Z-1\nG0 X65\n"
                         "G0 X65 Y25\nG0 X-5\nG0 Z5\nM5\nM2\n", &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(count_issues(&r.c.issues, "rapid_in_material", SEV_ERROR) == 1, &r.c.issues);
        const Issue *e = find_issue(&r.c.issues, "rapid_in_material", SEV_ERROR);
        if (e) {
            CHECK_CONTAINS(e->message, "line 6");
            CHECK(e->has_location);
            CHECK(e->x >= 0 && e->x < 0.1);              /* where the tool first meets the plate edge */
            CHECK_NEAR(e->y, 15, 0.1);
        }
    }
    run_free(&r);
}

TEST(spoilboard_overcut_is_not_a_gouge)
{
    Config cfg = make_cfg();
    cfg.through_extra = 1.0;
    Mesh target = plate();
    add_rect_hole(&target, 20, 12, 32, 15, 0, 3);
    Run r = verify_job(plate(), target, &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK(at(&r.result, 26, 13.5) == r.result.floor);
    }
    run_free(&r);

    /* no overcut at all: the cut stops exactly at the stock bottom */
    cfg.through_extra = 0;
    target = plate();
    add_rect_hole(&target, 20, 12, 32, 15, 0, 3);
    r = verify_job(plate(), target, &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK(at(&r.result, 26, 13.5) == r.result.floor);
    }
    run_free(&r);

    /* far below the stock, just outside it */
    r = verify_gcode("G21 G90 G17 G94\nG0 Z5\nM3 S18000\nG0 X-5 Y-1.5\nG0 Z1\nG1 Z-5 F100\n"
                     "G1 X65 F300\nG0 Z5\nM5\nM2\n", &cfg);
    if (r.c.ok) CHECK_ISSUES(r.c.issues.count == 0, &r.c.issues);
    run_free(&r);
}

/* A through cut along the plate's top edge, d mm into it. */
static void check_wall_overcut(double d, bool gouge)
{
    Config cfg = make_cfg();
    double y = 31 - d;
    char *text = passes_gcode(&y, 1, false);
    Run r = verify_gcode(text, &cfg);
    free(text);
    if (r.c.ok) {
        if (gouge) {
            CHECK_ISSUES(count_issues(&r.c.issues, "gouge", SEV_ERROR) == 1, &r.c.issues);
            const Issue *g = find_issue(&r.c.issues, "gouge", SEV_ERROR);
            if (g) { CHECK_NEAR(g->y, 30, 0.1); CHECK_CONTAINS(g->message, "3.00 mm"); }
        } else {
            CHECK_ISSUES(r.c.issues.count == 0, &r.c.issues);
        }
    }
    run_free(&r);
}

TEST(wall_overcut_of_two_cells_is_gouge)
{
    check_wall_overcut(0.10, true);
    check_wall_overcut(0.15, true);
    check_wall_overcut(0.02, false);      /* within tolerance */
}

/* Stock 60 wide, target 55 wide; the strip beyond x = 55 + skin is cut away. */
/* Stock 60 wide, target 55 wide; the strip beyond x = 55 + skin is cut away by full-depth passes of
   a tool of diameter d. */
static Run skin_run(double skin, double d)
{
    Config cfg = make_cfg();
    cfg.tool_diameter = d;
    cfg.max_residue = 0.25 * d;
    double xs[16];
    int n = 0;
    for (double x = 55 + skin + d / 2; x < 61 + d / 2 && n < 16; x += 0.75 * d) xs[n++] = x;
    char *text = passes_gcode(xs, n, true);
    Run r = verify_gcode_on(plate(), shape_plate(55, 30, 3, NULL, 0, 0), text, &cfg);
    free(text);
    return r;
}

static void check_skin(double skin, double d, bool error)
{
    Run r = skin_run(skin, d);
    if (r.c.ok) {
        CHECK_NEAR(r.result.grid.cell, sim_cell(d), 1e-12);
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", error ? SEV_ERROR : SEV_WARNING) == 1, &r.c.issues);
        CHECK_ISSUES(r.c.issues.count == 1, &r.c.issues);
        const Issue *e = find_issue(&r.c.issues, "leftover", error ? SEV_ERROR : SEV_WARNING);
        if (e) {
            CHECK_CONTAINS(e->message, "thick");
            CHECK_NEAR(leftover_mm(e), skin, sim_cell(d) + 0.01);
            CHECK_NEAR(e->x, 55 + skin / 2, 0.1);
        }
    }
    run_free(&r);
}

TEST(skin_along_a_wall_is_measured_by_thickness)
{
    check_skin(1.0, 2.0, true);
    check_skin(0.4, 2.0, false);
    check_skin(0.5, 1.0, true);           /* max_residue 0.25 */
    check_skin(0.15, 1.0, false);
}

TEST(edge_strip_never_cut_is_leftover_error)
{
    Config cfg = make_cfg();
    Run r = verify_gcode_on(plate(), shape_plate(59, 30, 3, NULL, 0, 0),
                            "G21 G90 G17 G94\nG0 Z5\nM3 S18000\nM5\nM2\n", &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_ERROR) == 1, &r.c.issues);
        const Issue *e = find_issue(&r.c.issues, "leftover", SEV_ERROR);
        if (e) { CHECK_NEAR(leftover_mm(e), 1.0, 0.06); CHECK_NEAR(e->x, 59.5, 0.1); }
    }
    run_free(&r);
}

/* 3.0004 mm stock, through_extra 0: the gcode writes Z-3.000, 0.0004 above the bottom. */
TEST(rounding_film_at_the_bottom_is_no_material)
{
    Config cfg = make_cfg();
    cfg.through_extra = 0;
    Mesh target = shape_plate(60, 30, 3.0004, NULL, 0, 0);
    add_rect_hole(&target, 20, 10, 40, 20, 0, 3.0004);
    Run r = verify_job(shape_plate(60, 30, 3.0004, NULL, 0, 0), target, &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK_ISSUES(count_issues(&r.c.issues, "loose_piece", SEV_WARNING) == 1, &r.c.issues);
    }
    run_free(&r);
}

TEST(verify_with_negative_coordinates)
{
    Config cfg = make_cfg();
    Mesh stock = plate(), target = plate();
    add_rect_hole(&target, 20, 10, 40, 20, 0, 3);
    shape_translate(&stock, -30, -15, 0);
    shape_translate(&target, -30, -15, 0);
    Run r = verify_job(stock, target, &cfg);
    if (r.c.ok) {
        CHECK_NEAR(r.stock.grid.x0, -33, 1e-9);
        CHECK_NEAR(r.stock.grid.y0, -18, 1e-9);
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK_ISSUES(count_issues(&r.c.issues, "loose_piece", SEV_WARNING) == 1, &r.c.issues);
        const Issue *p = find_issue(&r.c.issues, "loose_piece", SEV_WARNING);
        if (p) { CHECK_CONTAINS(p->message, "16.0 x 6.0"); CHECK_NEAR(p->x, 0, 0.05); CHECK_NEAR(p->y, 0, 0.05); }
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_WARNING) == 4, &r.c.issues);
        CHECK(at(&r.result, 0, 0) == r.result.floor);
    }
    run_free(&r);
}

/* Three blind pockets: twelve sharp corners collapse into one warning. */
TEST(many_leftover_warnings_collapse_into_one)
{
    Config cfg = make_cfg();
    Mesh target = plate();
    for (int k = 0; k < 3; k++) add_rect_hole(&target, 5 + 18 * k, 10, 15 + 18 * k, 16, 2, 3);
    Run r = verify_job(plate(), target, &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_WARNING) == 1, &r.c.issues);
        const Issue *w = find_issue(&r.c.issues, "leftover", SEV_WARNING);
        if (w) {
            CHECK_CONTAINS(w->message, "12 places");
            CHECK_NEAR(leftover_mm(w), 0.41, 0.06);
            CHECK(w->has_location);
        }
    }
    run_free(&r);
}

/* ---- hand-made 10 x 6 blind pocket, rotated: tool and grid only, no generator ---- */

typedef struct { double c, s, cx, cy; } Frame;

static bool in_pocket(const Frame *f, double x, double y)
{
    double dx = x - f->cx, dy = y - f->cy, u = dx * f->c + dy * f->s, v = -dx * f->s + dy * f->c;
    return fabs(u) < 5 && fabs(v) < 3;
}

/* Stock [22, 38] x [7, 23], 3 thick and zeroed at its top; the target has the pocket 1 deep. */
static void pocket_map(HeightMap *h, const Frame *f, double cell, bool target)
{
    Grid g = { 20, 5, cell, (int)ceil(20 / cell - 1e-9), (int)ceil(20 / cell - 1e-9) };
    h->grid = g;
    h->floor = -4;
    h->voids = NULL;
    h->h = malloc((size_t)g.nx * (size_t)g.ny * sizeof *h->h);
    if (!h->h) abort();
    for (int iy = 0; iy < g.ny; iy++)
        for (int ix = 0; ix < g.nx; ix++) {
            double x = g.x0 + (ix + 0.5) * cell, y = g.y0 + (iy + 0.5) * cell;
            float v = x > 22 && x < 38 && y > 7 && y < 23 ? 0 : -4;
            if (target && v == 0 && in_pocket(f, x, y)) v = -1;
            h->h[(size_t)iy * (size_t)g.nx + (size_t)ix] = v;
        }
}

static Segment pocket_seg(const Frame *f, double u0, double v0, double u1, double v1, double z)
{
    Segment s;
    memset(&s, 0, sizeof s);
    s.x0 = f->cx + u0 * f->c - v0 * f->s; s.y0 = f->cy + u0 * f->s + v0 * f->c;
    s.x1 = f->cx + u1 * f->c - v1 * f->s; s.y1 = f->cy + u1 * f->s + v1 * f->c;
    s.z0 = s.z1 = z;
    s.cutting = true;
    return s;
}

/* Clears the pocket at angle deg with a tool of diameter d: a finishing rectangle `overcut` closer to
   the walls than one radius, and zigzag lines. Verification issues go to *issues. */
static void verify_pocket(double d, double deg, double overcut, double z, IssueList *issues)
{
    Frame f = { cos(deg * PI / 180), sin(deg * PI / 180), 30.013, 15.007 };
    double r = d / 2, inset = r - overcut, a = 5 - inset, b = 3 - inset;
    Segment segs[64];
    int n = 0;
    segs[n++] = pocket_seg(&f, -a, -b, a, -b, z);
    segs[n++] = pocket_seg(&f, a, -b, a, b, z);
    segs[n++] = pocket_seg(&f, a, b, -a, b, z);
    segs[n++] = pocket_seg(&f, -a, b, -a, -b, z);
    for (double v = -b; v <= b && n < 64; v += r) segs[n++] = pocket_seg(&f, -a, v, a, v, z);
    Config cfg = make_cfg();
    cfg.tool_diameter = d;
    cfg.max_residue = 0.25 * d;
    cfg.depth_per_pass = 100;                    /* one pass at full depth: not what this is about */
    HeightMap st, tg, res;
    double cell = sim_cell(d);
    pocket_map(&st, &f, cell, false);
    pocket_map(&tg, &f, cell, true);
    SegmentList sl = { segs, n, n };
    sim_verify(&st, &tg, &sl, -3, &cfg, &res, issues);
    heightmap_free(&st);
    heightmap_free(&tg);
    heightmap_free(&res);
}

TEST(cell_scales_with_the_tool)
{
    CHECK_NEAR(sim_cell(2.0), 0.05, 1e-12);
    CHECK_NEAR(sim_cell(3.0), 0.05, 1e-12);
    CHECK_NEAR(sim_cell(1.0), 0.025, 1e-12);
    CHECK_NEAR(sim_cell(0.8), 0.02, 1e-12);
    CHECK_NEAR(sim_cell(0.6), 0.02, 1e-12);
}

/* Sharp 90-degree corners leave (sqrt(2) - 1) r = 0.207 d, under the default max_residue 0.25 d. */
TEST(small_tool_corners_are_warnings_at_any_angle)
{
    double ds[4] = { 2.0, 1.0, 0.8, 0.6 };
    for (int k = 0; k < 4; k++) {
        int errors = 0, without_warnings = 0;
        double worst = 0;
        for (double deg = 0; deg < 90; deg += 3) {
            IssueList is = { 0 };
            verify_pocket(ds[k], deg, 0, -1, &is);
            if (issues_have_error(&is)) { if (errors++ == 0) { fprintf(stderr, "  d = %.1f at %.0f deg:\n", ds[k], deg); dump_issues(&is); } }
            if (count_issues(&is, "leftover", SEV_WARNING) == 0) without_warnings++;
            for (int i = 0; i < is.count; i++) worst = fmax(worst, leftover_mm(&is.items[i]));
            issues_free(&is);
        }
        if (errors) fprintf(stderr, "  d = %.1f: %d angles with errors, worst reading %.3f\n", ds[k], errors, worst);
        CHECK(errors == 0);
        CHECK(without_warnings == 0);
    }
}

/* Within tolerance on walls at any angle is not a gouge; 0.12 always is. */
TEST(gouge_threshold_follows_the_tolerance_at_any_angle)
{
    int false_gouges = 0, missed = 0;
    for (double deg = 0; deg < 90; deg += 3) {
        IssueList is = { 0 };
        verify_pocket(2.0, deg, 0.04, -1, &is);
        if (count_issues(&is, "gouge", SEV_ERROR) != 0) { if (false_gouges++ == 0) dump_issues(&is); }
        issues_free(&is);
        verify_pocket(2.0, deg, 0.12, -1, &is);
        if (count_issues(&is, "gouge", SEV_ERROR) != 1) missed++;
        issues_free(&is);
    }
    if (false_gouges) fprintf(stderr, "  overcut 0.04: gouge at %d angles\n", false_gouges);
    CHECK(false_gouges == 0);
    CHECK(missed == 0);
}

/* The floor cut 0.5 too high: the number is the height over the area, not a lateral distance. */
TEST(pocket_floor_too_high_reports_height_and_area)
{
    IssueList is = { 0 };
    verify_pocket(2.0, 0, 0, -0.5, &is);
    CHECK_ISSUES(is.count == 1, &is);
    CHECK_ISSUES(count_issues(&is, "leftover", SEV_ERROR) == 1, &is);
    const Issue *e = find_issue(&is, "leftover", SEV_ERROR);
    if (e) {
        /* the floor is 0.5 high; the uncut corner cusps of the same piece stand the full 1.0 */
        CHECK_CONTAINS(e->message, "up to 1.00 mm high over a 10.0 x 6.0 mm area");
        CHECK_NEAR(e->x, 30.013, 0.05);
        CHECK_NEAR(e->y, 15.007, 0.05);
    }
    issues_free(&is);
}

/* ---- per-cell classification (the verifier's rules, for the viewer's Compare) ---- */

/* The stock with every segment applied, loose pieces still in place (what playback shows). */
static void replay(const Run *r, const Config *cfg, HeightMap *out)
{
    heightmap_copy(&r->stock, out);
    for (int i = 0; i < r->c.segments.count; i++)
        sim_apply(out, &r->c.segments.items[i], 1.0, tool_radius(cfg), r->c.layers.stock_bottom);
}

static unsigned char *classify(const Run *r, const Config *cfg, const HeightMap *surface)
{
    unsigned char *cls = malloc((size_t)surface->grid.nx * (size_t)surface->grid.ny);
    if (!cls) abort();
    sim_classify(surface, &r->target, r->c.layers.stock_bottom, cfg, cls);
    return cls;
}

static int count_class(const HeightMap *h, const unsigned char *cls, int k)
{
    int n = 0;
    for (size_t i = 0; i < (size_t)h->grid.nx * (size_t)h->grid.ny; i++) n += cls[i] == k;
    return n;
}

/* Every cell of class k lies within `radius` of a `code` issue's location, and every such issue has a
   cell of class k within `radius`. */
static bool class_matches_issues(const HeightMap *h, const unsigned char *cls, int k, const IssueList *l,
                                 const char *code, double radius)
{
    const Grid *g = &h->grid;
    int nissues = 0, found[64] = { 0 };
    for (int iy = 0; iy < g->ny; iy++)
        for (int ix = 0; ix < g->nx; ix++) {
            if (cls[(size_t)iy * (size_t)g->nx + (size_t)ix] != k) continue;
            double x = g->x0 + (ix + 0.5) * g->cell, y = g->y0 + (iy + 0.5) * g->cell;
            bool near = false;
            nissues = 0;
            for (int i = 0; i < l->count && nissues < 64; i++) {
                if (strcmp(l->items[i].code, code) != 0) continue;
                if (hypot(x - l->items[i].x, y - l->items[i].y) <= radius) { near = true; found[nissues] = 1; }
                nissues++;
            }
            if (!near) { fprintf(stderr, "  class %d cell at (%.3f, %.3f) near no %s issue\n", k, x, y, code); return false; }
        }
    for (int i = 0; i < nissues; i++) if (!found[i]) return false;
    return true;
}

TEST(classify_correct_job_leaves_only_warned_corners)
{
    Config cfg = make_cfg();
    Mesh target = plate();
    add_rect_hole(&target, 20, 10, 30, 16, 2, 3);       /* 1 mm deep pocket, square corners */
    add_rect_hole(&target, 40, 10, 50, 20, 0, 3);       /* a window: slug and four corners */
    Run r = verify_job(plate(), target, &cfg);
    if (r.c.ok) {
        CHECK_ISSUES(!issues_have_error(&r.c.issues), &r.c.issues);
        CHECK_ISSUES(count_issues(&r.c.issues, "leftover", SEV_WARNING) == 8, &r.c.issues);
        HeightMap s;
        replay(&r, &cfg, &s);
        unsigned char *cls = classify(&r, &cfg, &s);
        CHECK(count_class(&s, cls, SIM_CLASS_GOUGED) == 0);
        CHECK(count_class(&s, cls, SIM_CLASS_LEFT) > 0);
        CHECK(class_matches_issues(&s, cls, SIM_CLASS_LEFT, &r.c.issues, "leftover", 0.6));
        /* the slug comes free: not material left */
        CHECK(cls[(size_t)((15 - s.grid.y0) / s.grid.cell) * (size_t)s.grid.nx + (size_t)((45 - s.grid.x0) / s.grid.cell)]
              == SIM_CLASS_OK);
        /* the verified result classifies the same way */
        unsigned char *cr = classify(&r, &cfg, &r.result);
        CHECK(memcmp(cls, cr, (size_t)s.grid.nx * (size_t)s.grid.ny) == 0);
        free(cr);
        free(cls);
        heightmap_free(&s);
    }
    run_free(&r);
}

TEST(classify_gouge_where_verify_reports_it)
{
    Config cfg = make_cfg();
    Run r = verify_gcode("G21 G90 G17 G94\nG0 Z5\nM3 S18000\nG0 X5 Y15\nG0 Z1\nG1 Z-1 F100\n"
                         "G1 X65 F300\nG0 Z5\nM5\nM2\n", &cfg);
    if (r.c.ok) {
        const Issue *g = find_issue(&r.c.issues, "gouge", SEV_ERROR);
        CHECK(g != NULL);
        HeightMap s;
        replay(&r, &cfg, &s);
        unsigned char *cls = classify(&r, &cfg, &s);
        const Grid *gr = &s.grid;
        double sx = 0, sy = 0;
        int n = 0, outside = 0;
        for (int iy = 0; iy < gr->ny; iy++)
            for (int ix = 0; ix < gr->nx; ix++) {
                if (cls[(size_t)iy * (size_t)gr->nx + (size_t)ix] != SIM_CLASS_GOUGED) continue;
                double x = gr->x0 + (ix + 0.5) * gr->cell, y = gr->y0 + (iy + 0.5) * gr->cell;
                sx += x; sy += y; n++;
                outside += x < 3.9 || x > 60.1 || y < 13.9 || y > 16.1;
            }
        CHECK(n > 0);
        CHECK(outside == 0);
        if (n && g) {
            CHECK_NEAR(sx / n, g->x, 0.01);
            CHECK_NEAR(sy / n, g->y, 0.01);
        }
        CHECK(count_class(&s, cls, SIM_CLASS_LEFT) == 0);
        free(cls);
        heightmap_free(&s);
    }
    run_free(&r);
}

TEST(classify_skipped_feature_is_left)
{
    Config cfg = make_cfg();
    Mesh stock = plate(), target = plate();
    add_rect_hole(&target, 20, 12, 32, 15, 0, 3);
    Run r;
    memset(&r, 0, sizeof r);
    bool ok = case_plan(&stock, &target, NULL, &cfg, &r.c);
    mesh_free(&stock);
    mesh_free(&target);
    CHECK(ok);
    if (!ok) { run_free(&r); return; }
    r.c.toolpath.count = 0;                               /* nothing cut at all */
    ok = case_write(&r.c, &cfg);
    CHECK(ok);
    if (ok) {
        run_verify(&r, &cfg);
        unsigned char *cls = classify(&r, &cfg, &r.stock);
        const Grid *g = &r.stock.grid;
        int missing = 0, extra = 0;
        for (int iy = 0; iy < g->ny; iy++)
            for (int ix = 0; ix < g->nx; ix++) {
                double x = g->x0 + (ix + 0.5) * g->cell, y = g->y0 + (iy + 0.5) * g->cell;
                bool in = x > 20 && x < 32 && y > 12 && y < 15;
                int k = cls[(size_t)iy * (size_t)g->nx + (size_t)ix];
                missing += in && k != SIM_CLASS_LEFT;
                extra += !in && k != SIM_CLASS_OK;
            }
        CHECK(missing == 0);
        CHECK(extra == 0);
        free(cls);
    }
    run_free(&r);
}

TEST(target_map_matches_the_model_footprint)
{
    Config cfg = make_cfg();
    double holes[1][3] = { { 20, 15, 4 } };
    Mesh target = shape_plate(60, 30, 3, holes, 1, 64);
    shape_add_caps(&target);
    Shape foot;
    shape_from_triangles_xy(&target, &foot);
    Layers L;
    if (!build_layers(plate(), target, &cfg, &L)) { shape_free(&foot); return; }
    HeightMap h;
    heightmap_from_layers(&L, true, tool_radius(&cfg), &h);
    double x = -1, y = -1;
    CHECK(heightmap_matches_footprint(&h, &foot, &x, &y));

    /* a deliberately wrong map: a 10 mm strip of the part missing, as the old even-odd slicing of
       two overlapping bodies made it */
    const Grid *g = &h.grid;
    for (int iy = 0; iy < g->ny; iy++)
        for (int ix = 0; ix < g->nx; ix++) {
            double cx = g->x0 + (ix + 0.5) * g->cell;
            if (cx > 40 && cx < 50) h.h[(size_t)iy * (size_t)g->nx + (size_t)ix] = h.floor;
        }
    CHECK(!heightmap_matches_footprint(&h, &foot, &x, &y));
    CHECK(x > 40 && x < 50 && y > 0 && y < 30);

    /* and one with material where the model has none (the hole filled) */
    heightmap_free(&h);
    heightmap_from_layers(&L, true, tool_radius(&cfg), &h);
    for (int iy = 0; iy < g->ny; iy++)
        for (int ix = 0; ix < g->nx; ix++) {
            double cx = g->x0 + (ix + 0.5) * g->cell, cy = g->y0 + (iy + 0.5) * g->cell;
            if (hypot(cx - 20, cy - 15) < 1.8) h.h[(size_t)iy * (size_t)g->nx + (size_t)ix] = 0;
        }
    CHECK(!heightmap_matches_footprint(&h, &foot, &x, &y));

    /* a one-cell rim is tolerated */
    heightmap_free(&h);
    heightmap_from_layers(&L, true, tool_radius(&cfg), &h);
    for (int iy = 0; iy < g->ny; iy++) {
        int ix = (int)floor((60 - g->x0) / g->cell);
        h.h[(size_t)iy * (size_t)g->nx + (size_t)ix] = 0;
    }
    CHECK(heightmap_matches_footprint(&h, &foot, &x, &y));
    heightmap_free(&h);
    layers_free(&L);
    shape_free(&foot);
}

int main(void)
{
    RUN(heightmap_of_plate_with_hole);
    RUN(heightmap_negative_coordinates);
    RUN(apply_lowers_only_cells_under_the_tool);
    RUN(apply_fraction_stops_midway);
    RUN(drilled_hole_verifies_clean);
    RUN(bore_slot_trim_and_pocket_have_no_errors);
    RUN(counterbore_around_a_stock_hole_is_cut);
    RUN(open_ramp_is_cut_to_the_surface);
    RUN(ramp_between_walls_leaves_a_wedge_at_each_wall);
    RUN(groove_sides_are_cut_along_their_own_slope);
    RUN(body_standing_on_a_slope_is_kept);
    RUN(cut_into_a_slope_is_a_gouge_at_any_angle);
    RUN(trim_of_a_3d_stock_is_cut_and_verified);
    RUN(trim_across_a_tall_slope_stays_off_the_part);
    RUN(hole_over_a_pilot_hole_in_a_3d_stock_is_a_drill);
    RUN(cut_into_a_hollow_drops_to_the_material_below);
    RUN(window_slug_is_loose_piece_warning);
    RUN(sharp_inner_corners_are_leftover_warnings);
    RUN(slot_narrower_than_tool_is_leftover_error);
    RUN(gouging_gcode_is_error);
    RUN(skipped_feature_is_leftover_error);
    RUN(pass_deeper_than_depth_per_pass_is_error);
    RUN(rapid_through_material_is_error);
    RUN(spoilboard_overcut_is_not_a_gouge);
    RUN(wall_overcut_of_two_cells_is_gouge);
    RUN(skin_along_a_wall_is_measured_by_thickness);
    RUN(edge_strip_never_cut_is_leftover_error);
    RUN(rounding_film_at_the_bottom_is_no_material);
    RUN(verify_with_negative_coordinates);
    RUN(many_leftover_warnings_collapse_into_one);
    RUN(cell_scales_with_the_tool);
    RUN(small_tool_corners_are_warnings_at_any_angle);
    RUN(gouge_threshold_follows_the_tolerance_at_any_angle);
    RUN(pocket_floor_too_high_reports_height_and_area);
    RUN(classify_correct_job_leaves_only_warned_corners);
    RUN(classify_gouge_where_verify_reports_it);
    RUN(classify_skipped_feature_is_left);
    RUN(target_map_matches_the_model_footprint);
    TEST_MAIN_END;
}
