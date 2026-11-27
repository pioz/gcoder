#include "test.h"
#include "cut_features.h"
#include "layers.h"
#include "shapes.h"

#include <stdlib.h>

#define TEST(name) static void name(void)

static Config make_cfg(void)
{
    Config c;
    memset(&c, 0, sizeof c);
    c.tool_diameter = 2.0;
    c.flute_length = 8.0;
    c.through_extra = 0.3;
    c.tolerance = 0.05;
    return c;
}

static void reverse_loop(Loop *l)
{
    for (int a = 0, b = l->n - 1; a < b; a++, b--)
        for (int k = 0; k < 2; k++) { double t = l->xy[2 * a + k]; l->xy[2 * a + k] = l->xy[2 * b + k]; l->xy[2 * b + k] = t; }
}

/* A clockwise (hole) wall loop from z0 to z1. */
static void add_rect_hole(Mesh *m, double x0, double y0, double x1, double y1, double z0, double z1)
{
    Loop l = loop_rect(x0, y0, x1, y1);
    reverse_loop(&l);
    shape_add_walls(m, l, z0, z1);
    loop_free(&l);
}

static void add_circle_hole(Mesh *m, double x, double y, double d, double z0, double z1)
{
    Loop l = loop_circle(x, y, d, 64);
    reverse_loop(&l);
    shape_add_walls(m, l, z0, z1);
    loop_free(&l);
}

static Mesh plate(void) { return shape_plate(60, 30, 3, NULL, 0, 0); }
static Mesh plate_with_hole(double x, double y, double d)
{
    double hole[1][3] = { { x, y, d } };
    return shape_plate(60, 30, 3, hole, 1, 64);
}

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
    Mesh stock = plate(), target = plate_with_hole(20, 15, 2.0);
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
    Mesh stock = plate(), target = plate_with_hole(20, 15, 5.0);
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
    Mesh stock = plate(), target = plate_with_hole(20, 15, d);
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
    Mesh stock = plate(), target = plate_with_hole(20, 15, 1.5);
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
    Mesh stock = plate_with_hole(20, 15, 3), target = plate_with_hole(20, 15, 5);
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
    Mesh stock = plate_with_hole(20, 15, 3), target = plate_with_hole(21, 15, 5);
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
    Mesh stock = plate(), target = plate_with_hole(20, 15, 2.0);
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
    Mesh stock = plate(), target = plate_with_hole(20, 15, 2.0);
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
        if (strcmp(l->items[i].code, "ignored_difference") == 0 && l->items[i].severity == SEV_WARNING) n++;
    return n;
}

TEST(hole_enlarged_by_012_is_bore)
{
    Config cfg = make_cfg();
    FeatureList f; IssueList is = { 0 }; Error err = { { 0 } };
    CHECK(run_with_issues(plate_with_hole(20, 15, 3.0), plate_with_hole(20, 15, 3.12), &cfg, &f, &is, &err));
    CHECK(f.count == 1);
    if (f.count == 1) { CHECK(f.items[0].kind == FEAT_BORE); CHECK_NEAR(f.items[0].diameter, 3.12, 1e-6); }
    CHECK(ignored_warnings(&is) == 0);
    features_free(&f); issues_free(&is);
}

TEST(hole_enlarged_by_006_is_ignored_with_warning)
{
    Config cfg = make_cfg();
    FeatureList f; IssueList is = { 0 }; Error err = { { 0 } };
    CHECK(run_with_issues(plate_with_hole(20, 15, 3.0), plate_with_hole(20, 15, 3.06), &cfg, &f, &is, &err));
    CHECK(f.count == 0);
    CHECK(ignored_warnings(&is) == 1);
    if (is.count == 1) {
        CHECK_CONTAINS(is.items[0].message, "difference thinner than 0.05 mm ignored near (20.000, 15.000) (");
        CHECK_CONTAINS(is.items[0].message, " mm2)");
        CHECK(is.items[0].has_location);
    }
    features_free(&f); issues_free(&is);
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
    CHECK(run_with_issues(shape_plate(60, 30, 3, h32, 1, 32), plate_with_hole(20, 15, 3), &cfg, &f, &is, &err));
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
    RUN(edge_trim_of_008_is_contour);
    RUN(tessellation_noise_is_no_feature);
    RUN(each_ignored_piece_is_reported_once_at_its_own_place);
    RUN(rounded_corners_of_a_pocket_are_not_ignored_difference);
    TEST_MAIN_END;
}
