#include "test.h"
#include "pipeline_helper.h"
#include "cut_features.h"
#include "layers.h"
#include "toolpath.h"
#include "shapes.h"

#include <stdlib.h>

#define TEST(name) static void name(void)

/* Builds layers and features; returns the result of features_find. */
static bool run(const Mesh *stock, const Mesh *target, const Config *cfg, FeatureList *f, Error *err)
{
    Layers l;
    memset(f, 0, sizeof *f);
    if (!layers_build_one(stock, target, cfg, &l, err)) { CHECK(0); return false; }
    bool ok = features_find(&l, cfg, f, err);
    layers_free(&l);
    return ok;
}

TEST(hole_of_tool_diameter_is_drill)
{
    Mesh stock = plate(), target = plate_with_hole(20, 15, 2.0, 64);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 1);
    if (f.count == 1) {
        CHECK(f.items[0].kind == FEAT_DRILL);
        CHECK_NEAR(f.items[0].cx, 20, 1e-6); CHECK_NEAR(f.items[0].cy, 15, 1e-6);
        CHECK_NEAR(f.items[0].diameter, 2.0, 1e-6);
        CHECK(f.items[0].through); CHECK(!f.items[0].outer);
        CHECK_NEAR(f.items[0].z_top, 3, 1e-9); CHECK_NEAR(f.items[0].z_bottom, 0, 1e-9);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(larger_hole_is_bore)
{
    Mesh stock = plate(), target = plate_with_hole(20, 15, 5.0, 64);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 1);
    if (f.count == 1) {
        CHECK(f.items[0].kind == FEAT_BORE);
        CHECK_NEAR(f.items[0].diameter, 5.0, 1e-6);
        CHECK_NEAR(f.items[0].cx, 20, 1e-6);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

/* Finishing precision is 0.005 mm radial: a drill is only within 0.01 of the tool diameter. */
static FeatureList one_hole(double d, bool *ok, Error *err)
{
    Mesh stock = plate(), target = plate_with_hole(20, 15, d, 64);
    Config cfg = make_cfg();
    FeatureList f;
    *ok = run(&stock, &target, &cfg, &f, err);
    mesh_free(&stock); mesh_free(&target);
    return f;
}

TEST(hole_005_over_tool_is_bore)
{
    bool ok; Error err = { { 0 } };
    FeatureList f = one_hole(2.05, &ok, &err);
    CHECK(ok);
    CHECK(f.count == 1);
    if (f.count == 1) { CHECK(f.items[0].kind == FEAT_BORE); CHECK_NEAR(f.items[0].diameter, 2.05, 1e-6); }
    features_free(&f);
}

TEST(hole_within_precision_of_tool_is_drill)
{
    bool ok; Error err = { { 0 } };
    FeatureList f = one_hole(2.004, &ok, &err);
    CHECK(ok);
    CHECK(f.count == 1);
    if (f.count == 1) CHECK(f.items[0].kind == FEAT_DRILL);
    features_free(&f);
}

TEST(hole_002_under_tool_is_error)
{
    bool ok; Error err = { { 0 } };
    FeatureList f = one_hole(1.98, &ok, &err);
    CHECK(!ok);
    CHECK_CONTAINS(err.msg, "1.98");
    CHECK(f.count == 0);
    features_free(&f);
}

TEST(smaller_hole_is_error)
{
    Mesh stock = plate(), target = plate_with_hole(20, 15, 1.5, 64);
    Config cfg = make_cfg();
    FeatureList f; Error err = { { 0 } };
    CHECK(!run(&stock, &target, &cfg, &f, &err));
    CHECK_CONTAINS(err.msg, "1.5");
    CHECK_CONTAINS(err.msg, "2");
    CHECK(f.count == 0);
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(enlarging_existing_hole_is_bore)
{
    Mesh stock = plate_with_hole(20, 15, 3, 64), target = plate_with_hole(20, 15, 5, 64);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 1);
    if (f.count == 1) {
        CHECK(f.items[0].kind == FEAT_BORE);
        CHECK_NEAR(f.items[0].diameter, 5, 1e-6);
        CHECK_NEAR(f.items[0].cx, 20, 1e-6); CHECK_NEAR(f.items[0].cy, 15, 1e-6);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(enlarging_off_centre_hole_is_one_bore)
{
    Mesh stock = plate_with_hole(20, 15, 3, 64), target = plate_with_hole(21, 15, 5, 64);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 1);
    if (f.count == 1) {
        CHECK(f.items[0].kind == FEAT_BORE);
        CHECK_NEAR(f.items[0].diameter, 5, 1e-6);
        CHECK_NEAR(f.items[0].cx, 21, 1e-6); CHECK_NEAR(f.items[0].cy, 15, 1e-6);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(slot_is_through_contour)
{
    Mesh stock = plate(), target = plate();
    add_rect_hole(&target, 20, 12, 32, 15, 0, 3);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 1);
    if (f.count == 1) {
        CHECK(f.items[0].kind == FEAT_CONTOUR);
        CHECK(f.items[0].through); CHECK(!f.items[0].outer);
        CHECK_NEAR(f.items[0].cx, 26, 1e-3); CHECK_NEAR(f.items[0].cy, 13.5, 1e-3);
        CHECK_NEAR(f.items[0].diameter, 0, 1e-12);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(trimmed_corner_is_outer_contour)
{
    Mesh stock = plate(), target = { 0 };
    double p[6][2] = { { 0, 0 }, { 60, 0 }, { 60, 30 }, { 10, 30 }, { 10, 20 }, { 0, 20 } };
    Loop l = { malloc(sizeof p), 6 };
    memcpy(l.xy, p, sizeof p);
    shape_add_walls(&target, l, 0, 3);
    loop_free(&l);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 1);
    if (f.count == 1) {
        CHECK(f.items[0].kind == FEAT_CONTOUR);
        CHECK(f.items[0].outer); CHECK(f.items[0].through);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(enlarged_inner_window_is_not_outer)
{
    Mesh stock = plate(), target = plate();
    add_rect_hole(&stock, 20, 10, 40, 20, 0, 3);
    add_rect_hole(&target, 15, 8, 45, 22, 0, 3);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 1);
    if (f.count == 1) {
        CHECK(f.items[0].kind == FEAT_CONTOUR);
        CHECK(!f.items[0].outer); CHECK(f.items[0].through);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(blind_rectangle_is_pocket)
{
    Mesh stock = plate(), target = plate();
    add_rect_hole(&target, 20, 10, 30, 16, 2, 3);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 1);
    if (f.count == 1) {
        CHECK(f.items[0].kind == FEAT_POCKET);
        CHECK(!f.items[0].through); CHECK(!f.items[0].outer);
        CHECK_NEAR(f.items[0].z_top, 3, 1e-9); CHECK_NEAR(f.items[0].z_bottom, 2, 1e-9);
        CHECK_NEAR(shape_area(&f.items[0].region), 60, 0.01);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(blind_circle_small_is_bore_large_is_pocket)
{
    Mesh stock = plate(), target = plate();
    add_circle_hole(&target, 15, 15, 3, 2, 3);
    add_circle_hole(&target, 40, 15, 10, 2, 3);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 2);
    for (int i = 0; i < f.count; i++) {
        const Feature *x = &f.items[i];
        if (x->cx < 30) { CHECK(x->kind == FEAT_BORE); CHECK_NEAR(x->diameter, 3, 1e-6); }
        else { CHECK(x->kind == FEAT_POCKET); CHECK_NEAR(x->diameter, 10, 1e-6); }
        CHECK(!x->through);
    }
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(same_region_across_layers_merges)
{
    Mesh stock = plate(), target = plate_with_hole(20, 15, 2.0, 64);
    add_rect_hole(&target, 40, 10, 50, 16, 2, 3);
    Config cfg = make_cfg();
    FeatureList f; Error err;
    CHECK(run(&stock, &target, &cfg, &f, &err));
    CHECK(f.count == 2);
    int drills = 0, pockets = 0;
    for (int i = 0; i < f.count; i++) {
        if (f.items[i].kind == FEAT_DRILL) {
            drills++;
            CHECK_NEAR(f.items[i].z_top, 3, 1e-9); CHECK_NEAR(f.items[i].z_bottom, 0, 1e-9);
            CHECK(f.items[i].through);
        }
        if (f.items[i].kind == FEAT_POCKET) pockets++;
    }
    CHECK(drills == 1); CHECK(pockets == 1);
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

TEST(depth_beyond_flute_length_is_error)
{
    Mesh stock = plate(), target = plate_with_hole(20, 15, 2.0, 64);
    Config cfg = make_cfg();
    cfg.flute_length = 2;
    FeatureList f; Error err = { { 0 } };
    CHECK(!run(&stock, &target, &cfg, &f, &err));
    CHECK_CONTAINS(err.msg, "3.3");
    CHECK_CONTAINS(err.msg, "2");
    features_free(&f); mesh_free(&stock); mesh_free(&target);
}

/* ---- differences near the tolerance (opening radius tolerance / 2) ---- */

/* Layers (warnings into *issues) and features of one stock and one target body; frees them. */
static bool run_with_issues(Mesh stock, Mesh target, const Config *cfg, FeatureList *f, IssueList *issues, Error *err)
{
    MeshList s = { &stock, 1, 1 }, t = { &target, 1, 1 };
    Layers l;
    memset(f, 0, sizeof *f);
    bool ok = layers_build(&s, &t, cfg, &l, issues, err);
    if (ok) {
        toolpath_report_ignored(&l, NULL, cfg, issues, 0);
        ok = features_find(&l, cfg, f, err);
        layers_free(&l);
    }
    mesh_free(&stock); mesh_free(&target);
    return ok;
}

static int ignored_warnings(const IssueList *l)
{
    int n = 0;
    for (int i = 0; i < l->count; i++)
        if (strcmp(l->items[i].code, ISSUE_IGNORED_DIFFERENCE) == 0 && l->items[i].severity == SEV_WARNING) n++;
    return n;
}

TEST(hole_enlarged_by_012_is_bore)
{
    Config cfg = make_cfg();
    FeatureList f; IssueList is = { 0 }; Error err = { { 0 } };
    CHECK(run_with_issues(plate_with_hole(20, 15, 3.0, 64), plate_with_hole(20, 15, 3.12, 64), &cfg, &f, &is, &err));
    CHECK(f.count == 1);
    if (f.count == 1) { CHECK(f.items[0].kind == FEAT_BORE); CHECK_NEAR(f.items[0].diameter, 3.12, 1e-6); }
    CHECK(ignored_warnings(&is) == 0);
    features_free(&f); issues_free(&is);
}

TEST(hole_enlarged_by_006_is_ignored_with_warning)
{
    Config cfg = make_cfg();
    FeatureList f; IssueList is = { 0 }; Error err = { { 0 } };
    CHECK(run_with_issues(plate_with_hole(20, 15, 3.0, 64), plate_with_hole(20, 15, 3.06, 64), &cfg, &f, &is, &err));
    CHECK(f.count == 0);
    CHECK(ignored_warnings(&is) == 1);
    if (is.count == 1) {
        CHECK_CONTAINS(is.items[0].message, "difference thinner than 0.05 mm ignored near (20.000, 15.000) (");
        CHECK_CONTAINS(is.items[0].message, " mm2)");
        CHECK(is.items[0].has_location);
    }
    features_free(&f); issues_free(&is);
}

/* The warnings go where the caller says, between the issues that were there, and the layers keep what
   they are about: one group for the film, with one piece per layer it runs through. */
TEST(ignored_difference_is_recorded_once_and_reported_in_place)
{
    Config cfg = make_cfg();
    Mesh stock = plate_with_hole(20, 15, 3.0, 64), target = plate_with_hole(20, 15, 3.06, 64);
    add_rect_hole(&target, 40, 10, 50, 16, 2, 3);                 /* a pocket: two layers */
    MeshList s = { &stock, 1, 1 }, t = { &target, 1, 1 };
    Layers l; Error err = { { 0 } };
    CHECK(layers_build(&s, &t, &cfg, &l, NULL, &err));
    CHECK(l.ignored_groups == 1);
    CHECK(l.ignored_count == 2);
    if (l.ignored_count == 2) {
        CHECK(l.ignored[0].group == 0 && l.ignored[1].group == 0);
        CHECK(l.ignored[0].z_bottom > l.ignored[1].z_bottom);
        CHECK_NEAR(l.ignored[0].x, 20, 1e-3); CHECK_NEAR(l.ignored[0].y, 15, 1e-3);
    }
    IssueList is = { 0 };
    issue_add(&is, SEV_WARNING, "first", NULL, "first");
    issue_add(&is, SEV_ERROR, "last", NULL, "last");
    toolpath_report_ignored(&l, NULL, &cfg, &is, 1);
    CHECK(is.count == 3);
    if (is.count == 3) {
        CHECK(strcmp(is.items[0].code, "first") == 0);
        CHECK(strcmp(is.items[1].code, ISSUE_IGNORED_DIFFERENCE) == 0);
        CHECK(strcmp(is.items[2].code, "last") == 0);
    }
    toolpath_report_ignored(&l, NULL, &cfg, &is, 99);             /* past the end: appended */
    CHECK(is.count == 4 && strcmp(is.items[3].code, ISSUE_IGNORED_DIFFERENCE) == 0);
    issues_free(&is);
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* Two separate slivers, each through two layers: one warning each, at its own place, not one at
   their common centre and not one per layer. */
TEST(each_ignored_piece_is_reported_once_at_its_own_place)
{
    Config cfg = make_cfg();
    FeatureList f; IssueList is = { 0 }; Error err = { { 0 } };
    double h_stock[2][3] = { { 15, 15, 3.0 }, { 45, 15, 3.0 } };
    double h_target[2][3] = { { 15, 15, 3.06 }, { 45, 15, 3.06 } };
    Mesh target = shape_plate(60, 30, 3, h_target, 2, 64);
    add_rect_hole(&target, 25, 10, 35, 16, 2, 3);          /* a pocket: two layers */
    CHECK(run_with_issues(shape_plate(60, 30, 3, h_stock, 2, 64), target, &cfg, &f, &is, &err));
    CHECK(f.count == 1);
    CHECK(ignored_warnings(&is) == 2);
    CHECK(is.count == 2);
    if (is.count == 2) {
        CHECK_CONTAINS(is.items[0].message, "ignored near (15.000, 15.000) (");
        CHECK_CONTAINS(is.items[1].message, "ignored near (45.000, 15.000) (");
    }
    features_free(&f); issues_free(&is);
}

TEST(edge_trim_of_008_is_contour)
{
    Config cfg = make_cfg();
    FeatureList f; IssueList is = { 0 }; Error err = { { 0 } };
    CHECK(run_with_issues(plate(), shape_plate(59.92, 30, 3, NULL, 0, 0), &cfg, &f, &is, &err));
    CHECK(f.count == 1);
    if (f.count == 1) { CHECK(f.items[0].kind == FEAT_CONTOUR); CHECK(f.items[0].outer); }
    CHECK(ignored_warnings(&is) == 0);
    features_free(&f); issues_free(&is);
}

TEST(tessellation_noise_is_no_feature)
{
    Config cfg = make_cfg();
    FeatureList f; IssueList is = { 0 }; Error err = { { 0 } };
    double h32[1][3] = { { 20, 15, 3 } };
    CHECK(run_with_issues(shape_plate(60, 30, 3, h32, 1, 32), plate_with_hole(20, 15, 3, 64), &cfg, &f, &is, &err));
    CHECK(f.count == 0);
    features_free(&f); issues_free(&is);
}

TEST(rounded_corners_of_a_pocket_are_not_ignored_difference)
{
    Mesh target = plate();
    for (int i = 0; i < 4; i++) add_rect_hole(&target, 5 + 12 * i, 10, 13 + 12 * i, 20, 0, 3);
    Config cfg = make_cfg();
    FeatureList f; IssueList is = { 0 }; Error err = { { 0 } };
    CHECK(run_with_issues(plate(), target, &cfg, &f, &is, &err));
    CHECK(f.count == 4);
    CHECK(ignored_warnings(&is) == 0);
    features_free(&f); issues_free(&is);
}

TEST(kind_names)
{
    CHECK(strcmp(feature_kind_name(FEAT_DRILL), "drill") == 0);
    CHECK(strcmp(feature_kind_name(FEAT_BORE), "bore") == 0);
    CHECK(strcmp(feature_kind_name(FEAT_CONTOUR), "contour") == 0);
    CHECK(strcmp(feature_kind_name(FEAT_POCKET), "pocket") == 0);
}

/* Layers that hold nothing but ignored pieces: n groups of one piece each, copies of `piece` one
   millimetre apart in X (the regions stay where they are). */
static void ignored_only(const IgnoredPiece *piece, int n, bool is_3d, Layers *out)
{
    memset(out, 0, sizeof *out);
    out->stock_is_3d = is_3d;
    out->ignored = calloc((size_t)n, sizeof *out->ignored);
    if (!out->ignored) abort();
    for (int i = 0; i < n; i++) {
        IgnoredPiece *ip = &out->ignored[i];
        *ip = *piece;
        shape_copy(&piece->region, &ip->region);
        ip->group = i;
        ip->x = piece->x + i;
    }
    out->ignored_count = out->ignored_groups = n;
}

/* A square pass of side 2 around (20, 15) at depth z: with a 2-mm tool it sweeps the film around a
   3-mm hole there. */
static Toolpath square_pass(double z)
{
    Toolpath tp = { 0 };
    tp.safe_z = 10;
    const double xy[5][2] = { { 19, 14 }, { 21, 14 }, { 21, 16 }, { 19, 16 }, { 19, 14 } };
    Move rapid = { MOVE_RAPID, 19, 14, 10, 0, 0, 0, -1 };
    Move plunge = { MOVE_FEED, 19, 14, z, 0, 0, 100, 0 };
    LIST_PUSH(&tp, rapid);
    LIST_PUSH(&tp, plunge);
    for (int k = 1; k < 5; k++) {
        Move mv = { MOVE_FEED, xy[k][0], xy[k][1], z, 0, 0, 300, 0 };
        LIST_PUSH(&tp, mv);
    }
    return tp;
}

/* The film around a hole enlarged by less than the tolerance, through two layers. */
static bool film_layers(const Config *cfg, Layers *l)
{
    Mesh stock = plate_with_hole(20, 15, 3.0, 64), target = plate_with_hole(20, 15, 3.06, 64);
    add_rect_hole(&target, 40, 10, 50, 16, 2, 3);                 /* a pocket: two layers */
    MeshList s = { &stock, 1, 1 }, t = { &target, 1, 1 };
    Error err = { { 0 } };
    bool ok = layers_build(&s, &t, cfg, l, NULL, &err);
    CHECK(ok);
    CHECK(ok && l->ignored_count == 2);
    mesh_free(&stock); mesh_free(&target);
    if (ok && l->ignored_count != 2) { layers_free(l); ok = false; }
    return ok;
}

/* A 3D stock is not checked against the moves; up to ten warnings go where the model's issues are,
   more become one warning at the end. A 2.5D stock always gets one warning each. */
TEST(ignored_differences_of_a_3d_stock_collapse_past_ten)
{
    Config cfg = make_cfg();
    Layers l;
    if (!film_layers(&cfg, &l)) return;
    Toolpath tp = square_pass(l.ignored[1].z_bottom);             /* sweeps the film in both layers */
    Layers ten, eleven, flat;
    ignored_only(&l.ignored[0], 10, true, &ten);
    ignored_only(&l.ignored[0], 11, true, &eleven);
    ignored_only(&l.ignored[0], 11, false, &flat);

    IssueList is = { 0 };
    issue_add(&is, SEV_WARNING, "first", NULL, "first");
    issue_add(&is, SEV_ERROR, "last", NULL, "last");
    toolpath_report_ignored(&ten, &tp, &cfg, &is, 1);
    CHECK(is.count == 12);
    CHECK(ignored_warnings(&is) == 10);
    if (is.count == 12) {
        CHECK(strcmp(is.items[0].code, "first") == 0);
        CHECK_CONTAINS(is.items[1].message, "difference thinner than 0.05 mm ignored near (20.000, 15.000) (");
        CHECK_CONTAINS(is.items[10].message, "ignored near (29.000, 15.000) (");
        CHECK(strcmp(is.items[11].code, "last") == 0);
    }
    issues_free(&is);

    issue_add(&is, SEV_WARNING, "first", NULL, "first");
    issue_add(&is, SEV_ERROR, "last", NULL, "last");
    toolpath_report_ignored(&eleven, &tp, &cfg, &is, 1);
    CHECK(is.count == 3);
    if (is.count == 3) {
        CHECK(strcmp(is.items[1].code, "last") == 0);             /* appended, wherever `at` points */
        CHECK(strcmp(is.items[2].code, ISSUE_IGNORED_DIFFERENCE) == 0);
        CHECK(is.items[2].severity == SEV_WARNING);
        CHECK_CONTAINS(is.items[2].message,
                       "11 differences thinner than the tolerance ignored (the first near (20.000, 15.000))");
        CHECK(is.items[2].has_location);
        CHECK_NEAR(is.items[2].x, 20, 1e-3);
        CHECK_NEAR(is.items[2].y, 15, 1e-3);
    }
    issues_free(&is);

    toolpath_report_ignored(&flat, NULL, &cfg, &is, 0);
    CHECK(is.count == 11);
    CHECK(ignored_warnings(&is) == 11);
    issues_free(&is);

    free(tp.items);
    layers_free(&ten); layers_free(&eleven); layers_free(&flat); layers_free(&l);
}

/* A piece that runs through two layers is dropped only when the cuts take it in both. */
TEST(ignored_difference_cut_in_one_layer_only_keeps_its_warning)
{
    Config cfg = make_cfg();
    Layers l;
    if (!film_layers(&cfg, &l)) return;
    Toolpath shallow = square_pass(l.ignored[0].z_bottom), deep = square_pass(l.ignored[1].z_bottom);
    IssueList is = { 0 };
    toolpath_report_ignored(&l, &shallow, &cfg, &is, 0);
    CHECK(is.count == 1);
    CHECK(ignored_warnings(&is) == 1);
    issues_free(&is);
    toolpath_report_ignored(&l, &deep, &cfg, &is, 0);
    CHECK(is.count == 0);
    issues_free(&is);
    free(shallow.items); free(deep.items);
    layers_free(&l);
}

/* A rectangle as a shape. */
static Shape rect_shape(double x0, double y0, double x1, double y1)
{
    Shape s = { 0 };
    Ring r = { malloc(8 * sizeof(double)), 4 };
    if (!r.xy) abort();
    const double xy[8] = { x0, y0, x1, y0, x1, y1, x0, y1 };
    memcpy(r.xy, xy, sizeof xy);
    LIST_PUSH(&s, r);
    return s;
}

/* A 3D stock, layers made by hand: a step to cut in the upper layer (y 3..5) right beside a strip
   that is cut all the way through (y 5..10), which has material in the lower layer only. The two
   outlines disagree by half a micron, as outlines made in different ways do: that sliver of the
   step inside the strip is not the strip's material, and the through cut starts at the lower layer. */
TEST(sliver_of_the_cut_beside_does_not_raise_a_through_cut)
{
    Config cfg = make_cfg();
    Layers l;
    memset(&l, 0, sizeof l);
    l.stock_is_3d = true;
    l.stock_top = 6; l.stock_bottom = 0;
    l.count = 2;
    l.items = calloc(2, sizeof *l.items);
    if (!l.items) abort();
    Layer *up = &l.items[0], *low = &l.items[1];
    up->z_top = 6; up->z_bottom = 3;
    up->stock = rect_shape(0, 0, 20, 5);
    up->target = rect_shape(0, 0, 20, 3);
    up->cut = rect_shape(0, 3, 20, 5.0005);
    up->keepout = rect_shape(0, 0, 20, 3);
    up->removal = rect_shape(0, 3, 20, 10);
    low->z_top = 3; low->z_bottom = 0;
    low->stock = rect_shape(0, 0, 20, 10);
    low->target = rect_shape(0, 0, 20, 5);
    low->cut = rect_shape(0, 5, 20, 10);
    low->keepout = rect_shape(0, 0, 20, 5);
    low->removal = rect_shape(0, 5, 20, 10);
    l.stock3d.through = rect_shape(0, 5, 20, 10);
    l.stock3d.footprint = rect_shape(0, 0, 20, 10);

    FeatureList f; Error err = { { 0 } };
    bool ok = features_find(&l, &cfg, &f, &err);
    if (!ok) fprintf(stderr, "%s\n", err.msg);
    CHECK(ok);
    if (ok) {
        int through = 0;
        for (int i = 0; i < f.count; i++) {
            if (!f.items[i].through) continue;
            through++;
            CHECK(f.items[i].kind == FEAT_CONTOUR);
            CHECK_NEAR(f.items[i].z_top, 3, 1e-9);            /* not 6, the top of the step beside it */
            CHECK_NEAR(f.items[i].z_bottom, 0, 1e-9);
        }
        CHECK(through == 1);
        /* and it stays there once the cuts are ordered and their starts settled: the step is a
           pocket cut before it, so its material is gone when the through cut comes */
        features_order(&f, &cfg);
        bool settled = features_settle(&l, &f, &cfg, &err);
        if (!settled) fprintf(stderr, "%s\n", err.msg);
        CHECK(settled);
        CHECK(f.count == 2);
        if (settled && f.count == 2) {
            CHECK(f.items[0].kind == FEAT_POCKET);
            CHECK(f.items[1].through);
            CHECK_NEAR(f.items[1].z_top, 3, 1e-9);
        }
        features_free(&f);
    }
    layers_free(&l);
}

int main(void)
{
    RUN(hole_of_tool_diameter_is_drill);
    RUN(larger_hole_is_bore);
    RUN(smaller_hole_is_error);
    RUN(hole_005_over_tool_is_bore);
    RUN(hole_within_precision_of_tool_is_drill);
    RUN(hole_002_under_tool_is_error);
    RUN(enlarging_existing_hole_is_bore);
    RUN(enlarging_off_centre_hole_is_one_bore);
    RUN(slot_is_through_contour);
    RUN(trimmed_corner_is_outer_contour);
    RUN(enlarged_inner_window_is_not_outer);
    RUN(blind_rectangle_is_pocket);
    RUN(blind_circle_small_is_bore_large_is_pocket);
    RUN(same_region_across_layers_merges);
    RUN(depth_beyond_flute_length_is_error);
    RUN(kind_names);
    RUN(hole_enlarged_by_012_is_bore);
    RUN(hole_enlarged_by_006_is_ignored_with_warning);
    RUN(ignored_difference_is_recorded_once_and_reported_in_place);
    RUN(edge_trim_of_008_is_contour);
    RUN(tessellation_noise_is_no_feature);
    RUN(each_ignored_piece_is_reported_once_at_its_own_place);
    RUN(rounded_corners_of_a_pocket_are_not_ignored_difference);
    RUN(ignored_differences_of_a_3d_stock_collapse_past_ten);
    RUN(ignored_difference_cut_in_one_layer_only_keeps_its_warning);
    RUN(sliver_of_the_cut_beside_does_not_raise_a_through_cut);
    TEST_MAIN_END;
}
