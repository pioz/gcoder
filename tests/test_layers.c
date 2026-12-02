#include "test.h"
#include "pipeline_helper.h"
#include "layers.h"
#include "shapes.h"

#include <stdlib.h>

#define TEST(name) static void name(void)

static double polygon_area(int segs, double d) { return 0.5 * segs * (d / 2) * (d / 2) * sin(2 * 3.14159265358979323846 / segs); }

/* A clockwise (hole) rectangle wall from z0 to z1. */
static void add_pocket(Mesh *m, double x0, double y0, double x1, double y1, double z0, double z1)
{
    Loop l = loop_rect(x0, y0, x1, y1);
    for (int a = 0, b = l.n - 1; a < b; a++, b--)
        for (int k = 0; k < 2; k++) { double t = l.xy[2 * a + k]; l.xy[2 * a + k] = l.xy[2 * b + k]; l.xy[2 * b + k] = t; }
    shape_add_walls(m, l, z0, z1);
    loop_free(&l);
}

static Mesh empty_mesh(void) { Mesh m; memset(&m, 0, sizeof m); return m; }

TEST(new_hole_gives_one_layer_one_region)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = plate_with_hole(20, 15, 3, 32);
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.count == 1);
    if (l.count == 1) {
        CHECK_NEAR(l.items[0].z_top, 3, 1e-12);
        CHECK_NEAR(l.items[0].z_bottom, 0, 1e-12);
        /* opening rounds the region's corners, hence the loose bound */
        CHECK_NEAR(shape_area(&l.items[0].removal), polygon_area(32, 3), 0.01);
    }
    CHECK_NEAR(l.stock_top, 3, 1e-12);
    CHECK_NEAR(l.stock_bottom, 0, 1e-12);
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

TEST(blind_pocket_gives_two_layers)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_plate(60, 30, 3, NULL, 0, 0);
    add_pocket(&target, 20, 10, 30, 16, 2, 3);
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.count == 2);
    if (l.count == 2) {
        CHECK_NEAR(l.items[0].z_top, 3, 1e-12); CHECK_NEAR(l.items[0].z_bottom, 2, 1e-12);
        CHECK_NEAR(l.items[1].z_top, 2, 1e-12); CHECK_NEAR(l.items[1].z_bottom, 0, 1e-12);
        CHECK_NEAR(shape_area(&l.items[0].removal), 60, 0.01);
        CHECK(shape_is_empty(&l.items[1].removal));
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

TEST(different_tessellation_is_not_removal)
{
    Mesh stock = plate_with_hole(20, 15, 3, 32), target = plate_with_hole(20, 15, 3, 64);
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    for (int i = 0; i < l.count; i++) CHECK(shape_is_empty(&l.items[i].removal));
    CHECK(l.count == 1);
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

TEST(negative_coordinates)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = plate_with_hole(20, 15, 3, 32);
    shape_translate(&stock, -30, -15, 0); shape_translate(&target, -30, -15, 0);
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.count == 1);
    if (l.count == 1) {
        double c[2];
        shape_centroid(&l.items[0].removal, c);
        CHECK_NEAR(c[0], -10, 1e-3); CHECK_NEAR(c[1], 0, 1e-3);
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

static void add_triangle(Mesh *m, double tri[3][3])
{
    int base = m->nv;
    m->v = realloc(m->v, (size_t)(base + 3) * sizeof *m->v);
    m->t = realloc(m->t, (size_t)(m->nt + 1) * sizeof *m->t);
    memcpy(m->v + base, tri, 3 * sizeof *m->v);
    int t[3] = { base, base + 1, base + 2 };
    memcpy(m->t[m->nt++], t, sizeof t);
    m->nv += 3;
}

static const double GROOVE[6][2] = { { 0, 3 }, { 4, 3 }, { 8, 1 }, { 12, 1 }, { 16, 3 }, { 20, 3 } };

/* A stock with sloped faces is a 3D body. The target is the same body cut shorter: its sloped faces
   are the stock's own, so they are no surfaces to machine, and what is cut off is one through cut,
   the same in every layer although the material in it is not. */
TEST(trimmed_3d_stock_is_one_through_cut)
{
    Mesh stock = shape_profile_plate(40, GROOVE, 6), target = shape_profile_plate(30, GROOVE, 6);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    bool ok = layers_build_one(&stock, &target, &cfg, &l, &err);
    if (!ok) fprintf(stderr, "%s\n", err.msg);
    CHECK(ok);
    CHECK(l.stock_is_3d);
    CHECK(l.surface_count == 0);
    CHECK(l.count == 2);
    if (ok && l.count == 2) {
        CHECK_NEAR(shape_area(&l.stock3d.through), 10 * 20, 0.01);
        CHECK_NEAR(shape_area(&l.stock3d.footprint), 40 * 20, 0.01);
        /* above the groove's bottom there is no material in the groove, but the cut is the same */
        CHECK_NEAR(shape_area(&l.items[0].cut), 10 * 20 - 10 * 4, 0.01);    /* all but the groove at its narrowest */
        CHECK_NEAR(shape_area(&l.items[0].removal), 10 * 20, 0.01);
        CHECK_NEAR(shape_area(&l.items[1].cut), 10 * 20, 0.01);
        CHECK_NEAR(shape_area(&l.items[1].removal), 10 * 20, 0.01);
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* A ramp with no vertex between its foot and its top is one layer, however tall. The layer's
   sections are the widest the body gets in it (here: at its bottom, where the ramp starts), not
   the outline at mid height, which would leave half the ramp out of the target. */
TEST(thick_layer_of_a_3d_stock_holds_the_whole_slope)
{
    Mesh stock = shape_ramp_plate(60, 30, 12, 0, 60, 30, 2), target = shape_ramp_plate(50, 30, 12, 0, 50, 30, 2);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    bool ok = layers_build_one(&stock, &target, &cfg, &l, &err);
    if (!ok) fprintf(stderr, "%s\n", err.msg);
    CHECK(ok && l.stock_is_3d && l.count == 2);
    if (ok && l.count == 2) {
        CHECK_NEAR(l.items[0].z_bottom, 2, 1e-9);
        CHECK_NEAR(shape_area(&l.items[0].target), 50 * 30, 0.05);
        CHECK_NEAR(shape_area(&l.items[0].stock), 60 * 30, 0.05);
        CHECK_NEAR(shape_area(&l.items[0].cut), 10 * 30, 0.05);
        CHECK_NEAR(shape_area(&l.items[0].keepout), 50 * 30, 0.05);
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* A 2.5D stock is not 3D, whatever the target. */
TEST(flat_stock_is_not_3d)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_ramp_plate(60, 30, 3, 0, 60, 12, 1);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(!l.stock_is_3d);
    CHECK(shape_is_empty(&l.stock3d.through));
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* Material to cut under a part of the target that stays: not reachable. The stock is a grooved
   plate; the target keeps a slab over the groove's end and drops the plate below it. */
TEST(cut_under_the_target_of_a_3d_stock_is_undercut)
{
    Mesh stock = shape_profile_plate(40, GROOVE, 6), target = shape_profile_plate(30, GROOVE, 6);
    Loop slab = loop_rect(30, 0, 40, 4);
    shape_add_walls(&target, slab, 2, 3);
    loop_free(&slab);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(!layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK_CONTAINS(err.msg, "undercut: material to cut lies under the part near");
    CHECK(l.count == 0);
    mesh_free(&stock); mesh_free(&target);
}

/* A sloped face that looks down is an overhang: the cutter cannot reach under it. */
TEST(target_face_looking_down_is_undercut)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_plate(60, 30, 3, NULL, 0, 0);
    double down[3][3] = { { 20, 10, 0 }, { 10, 10, 0 }, { 10, 20, 3 } };
    add_triangle(&target, down);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(!layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK_CONTAINS(err.msg, "undercut: a sloped target face looks down near");
    CHECK(l.count == 0 && l.surface_count == 0);
    mesh_free(&stock); mesh_free(&target);
}

/* A ramp is one surface and no extra layers: its region stays target, so nothing is removed 2.5D. */
TEST(ramp_is_a_surface_not_layers)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_ramp_plate(60, 30, 3, 0, 60, 12, 1);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.count == 1);
    CHECK(l.surface_count == 1);
    if (l.count == 1 && l.surface_count == 1) {
        const SlopeSurface *s = &l.surfaces[0];
        CHECK(s->count == 2);
        CHECK_NEAR(s->z_min, 1, 1e-9); CHECK_NEAR(s->z_max, 3, 1e-9);
        CHECK_NEAR(shape_area(&s->region), 60 * 12, 1e-6);
        CHECK(shape_is_empty(&l.items[0].removal));
        CHECK_NEAR(shape_area(&l.items[0].target), 60 * 30, 1e-6);
        double z = 0;
        CHECK(surface_height_at(s, 30, 6, &z));
        CHECK_NEAR(z, 2, 1e-9);
        CHECK(!surface_height_at(s, 30, 20, &z));
        /* a flat tool rests on the highest point under it: one radius up the slope */
        CHECK_NEAR(surface_tool_height(s, 30, 6, 1), 2 + 1.0 / 6, 1e-9);
        /* over the top edge of the ramp the highest point is the edge itself */
        CHECK_NEAR(surface_tool_height(s, 30, 11.5, 1), 3, 1e-9);
        CHECK(isinf(surface_tool_height(s, 30, 20, 1)));
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* A groove with two sloped sides and a flat bottom: the bottom's vertices all lie on the slopes, yet
   it is a level, so the strip above it is removed down to it and no further. */
TEST(flat_floor_between_slopes_is_a_level)
{
    double groove[6][2] = { { 0, 3 }, { 4, 3 }, { 8, 1 }, { 12, 1 }, { 16, 3 }, { 20, 3 } };
    Mesh stock = shape_plate(40, 20, 3, NULL, 0, 0), target = shape_profile_plate(40, groove, 6);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.count == 2 && l.surface_count == 2);
    if (l.count == 2) {
        CHECK_NEAR(l.items[0].z_bottom, 1, 1e-9);
        CHECK_NEAR(shape_area(&l.items[0].removal), 40 * 4, 0.01);     /* above the flat bottom only */
        CHECK(shape_is_empty(&l.items[1].removal));
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* A slab hanging over the ramp, part of the same body: the cutter cannot get under it. */
TEST(overhang_above_a_slope_is_undercut)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_ramp_plate(60, 30, 3, 0, 60, 12, 1);
    Loop slab = loop_rect(25, 2, 35, 6);
    shape_add_walls(&target, slab, 2.5, 3);
    loop_free(&slab);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(!layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK_CONTAINS(err.msg, "undercut: target is not reachable from above near");
    CHECK(l.count == 0 && l.surface_count == 0);
    mesh_free(&stock); mesh_free(&target);
}

/* A face that slopes by a hair and looks down (a bottom that is not quite plane) is still flat. */
TEST(almost_flat_face_looking_down_is_flat)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_plate(60, 30, 3, NULL, 0, 0);
    double bottom[3][3] = { { 0, 0, 0 }, { 0, 30, 0 }, { 60, 0, 0.03 } };
    add_triangle(&target, bottom);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.surface_count == 0);
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* A level below the ramp's top still splits the layers, and the ramp's region is target in both. */
TEST(ramp_beside_a_pocket_keeps_the_pocket_level)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_ramp_plate(60, 30, 3, 0, 60, 12, 1);
    Loop pocket = loop_rect(20, 18, 30, 26);
    shape_add_walls(&target, pocket, 2, 3);
    loop_free(&pocket);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.count == 2 && l.surface_count == 1);
    if (l.count == 2) {
        CHECK_NEAR(l.items[0].z_bottom, 2, 1e-9);
        CHECK_NEAR(shape_area(&l.items[0].removal), 10 * 8, 0.01);
        CHECK(shape_is_empty(&l.items[1].removal));
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

TEST(target_outside_stock_is_error)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_plate(70, 30, 3, NULL, 0, 0);
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(!layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK_CONTAINS(err.msg, "target has material outside the stock near (");
    CHECK(l.count == 0);
    mesh_free(&stock); mesh_free(&target);
}

TEST(undercut_target_is_error)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = empty_mesh();
    Loop small = loop_rect(10, 10, 20, 20), big = loop_rect(0, 0, 60, 30);
    shape_add_walls(&target, small, 0, 1);
    shape_add_walls(&target, big, 1, 3);
    loop_free(&small); loop_free(&big);
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(!layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK_CONTAINS(err.msg, "undercut: target is not reachable from above near (");
    mesh_free(&stock); mesh_free(&target);
}

TEST(undercut_stock_is_error)
{
    Mesh target = empty_mesh(), stock = empty_mesh();
    Loop inner = loop_rect(10, 10, 20, 20);
    shape_add_walls(&target, inner, 0, 3);
    loop_free(&inner);
    Loop small = loop_rect(10, 10, 20, 20), big = loop_rect(0, 0, 60, 30);
    shape_add_walls(&stock, small, 0, 1);
    shape_add_walls(&stock, big, 1, 3);
    loop_free(&small); loop_free(&big);
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(!layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK_CONTAINS(err.msg, "undercut: stock is not reachable from above near (");
    mesh_free(&stock); mesh_free(&target);
}

TEST(open_section_is_error)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_plate(60, 30, 3, NULL, 0, 0);
    /* Drop the two triangles of the last wall: the target section has a gap. */
    target.nt -= 2;
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(!layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK_CONTAINS(err.msg, "target section is not closed near (");
    mesh_free(&stock); mesh_free(&target);
}

TEST(keepout_accumulates_from_above)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_plate(60, 30, 3, NULL, 0, 0);
    add_pocket(&target, 20, 10, 30, 16, 2, 3);
    Config cfg = make_cfg();
    Layers l; Error err;
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.count == 2);
    if (l.count == 2) {
        Shape u;
        shape_union(&l.items[0].target, &l.items[1].target, &u);
        CHECK_NEAR(shape_area(&l.items[0].keepout), 1800 - 60, 0.01);
        CHECK_NEAR(shape_area(&l.items[1].keepout), shape_area(&u), 1e-6);
        CHECK_NEAR(shape_area(&l.items[1].keepout), 1800, 1e-6);
        shape_free(&u);
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

TEST(float_noise_sliver_is_not_a_sloped_face)
{
    Mesh stock = shape_plate(60, 30, 3, NULL, 0, 0), target = shape_plate(60, 30, 3, NULL, 0, 0);
    /* a degenerate triangle along a wall's top edge whose third vertex float noise moved by 1e-5 mm:
       its normal points 45 degrees up, but it has no extent */
    int base = target.nv;
    target.v = realloc(target.v, (size_t)(base + 3) * sizeof *target.v);
    target.t = realloc(target.t, (size_t)(target.nt + 1) * sizeof *target.t);
    double sliver[3][3] = { { 10, 0, 3 }, { 20, 0, 3 }, { 15, 1e-5, 3 + 1e-5 } };
    memcpy(target.v + base, sliver, sizeof sliver);
    int t[3] = { base, base + 1, base + 2 };
    memcpy(target.t[target.nt++], t, sizeof t);
    target.nv += 3;
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* ---- several bodies per role ---- */

static Mesh slab(double x0, double x1, double y1, double z0, double z1)
{
    Mesh m = shape_plate(x1 - x0, y1, z1 - z0, NULL, 0, 0);
    shape_translate(&m, x0, 0, z0);
    return m;
}

TEST(overlapping_target_bodies_are_their_union)
{
    Mesh stock = slab(0, 80, 50, 0, 3);
    Mesh bodies[2] = { slab(0, 50, 50, 0, 3), slab(40, 80, 50, 0, 3) };
    MeshList s = { &stock, 1, 1 }, t = { bodies, 2, 2 };
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build(&s, &t, &cfg, &l, NULL, &err));
    CHECK(l.count == 1);
    for (int i = 0; i < l.count; i++) {
        CHECK(shape_is_empty(&l.items[i].removal));
        CHECK_NEAR(shape_area(&l.items[i].target), 80 * 50, 1e-6);
    }
    layers_free(&l); mesh_free(&stock); mesh_free(&bodies[0]); mesh_free(&bodies[1]);
}

TEST(overlapping_stock_bodies_are_their_union)
{
    Mesh bodies[2] = { slab(0, 50, 50, 0, 3), slab(40, 80, 50, 0, 3) };
    double hole[1][3] = { { 45, 25, 6 } };
    Mesh target = shape_plate(80, 50, 3, hole, 1, 64);
    MeshList s = { bodies, 2, 2 }, t = { &target, 1, 1 };
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build(&s, &t, &cfg, &l, NULL, &err));
    CHECK(l.count == 1);
    for (int i = 0; i < l.count; i++) {
        CHECK_NEAR(shape_area(&l.items[i].stock), 80 * 50, 1e-6);
        CHECK_NEAR(shape_area(&l.items[i].removal), polygon_area(64, 6), 0.01);
    }
    layers_free(&l); mesh_free(&target); mesh_free(&bodies[0]); mesh_free(&bodies[1]);
}

/* ---- the target's Z extent against the stock's ---- */

static void expect_z_error(double tz0, double tz1, const char *want)
{
    Mesh stock = slab(0, 60, 30, 0, 3), target = slab(0, 60, 30, tz0, tz1);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    bool ok = layers_build_one(&stock, &target, &cfg, &l, &err);
    CHECK(!ok);
    if (!ok) CHECK_CONTAINS(err.msg, want);
    else { fprintf(stderr, "  target z %g..%g was accepted\n", tz0, tz1); layers_free(&l); }
    mesh_free(&stock); mesh_free(&target);
}

TEST(target_above_the_stock_is_error)
{
    expect_z_error(0, 4, "target has material above the stock (target z max 4.000, stock z max 3.000)");
    expect_z_error(10, 13, "target has material above the stock");
}

TEST(target_below_the_stock_is_error)
{
    expect_z_error(-1, 3, "target has material below the stock (target z min -1.000, stock z min 0.000)");
    expect_z_error(-1, 2, "target has material below the stock");
}

TEST(target_off_the_stock_bottom_is_error)
{
    expect_z_error(1, 3, "target does not reach the bottom of the stock (target z min 1.000, stock z min 0.000)");
}

TEST(target_lower_than_stock_top_is_facing)
{
    Mesh stock = slab(0, 60, 30, 0, 3), target = slab(0, 60, 30, 0, 2.5);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    CHECK(l.count == 2);
    if (l.count == 2) CHECK_NEAR(shape_area(&l.items[0].removal), 60 * 30, 0.01);
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

TEST(target_within_tolerance_of_the_stock_is_accepted)
{
    Mesh stock = slab(0, 60, 30, 0, 3), target = slab(0, 60, 30, -0.04, 3.04);
    Config cfg = make_cfg();
    Layers l = { 0 }; Error err = { { 0 } };
    CHECK(layers_build_one(&stock, &target, &cfg, &l, &err));
    layers_free(&l); mesh_free(&stock); mesh_free(&target);
}

/* Two notches of 0.03 x 0.03 mm, each too small to be worth a warning, far apart: recorded as one
   piece at their common centre, and as one group through both layers. */
TEST(small_ignored_pieces_are_recorded_together)
{
    Config cfg = make_cfg();
    Mesh stock = plate(), target = plate();
    add_rect_hole(&target, 10, 10, 10.03, 10.03, 0, 3);
    add_rect_hole(&target, 50, 20, 50.03, 20.03, 0, 3);
    add_rect_hole(&target, 25, 10, 35, 16, 2, 3);                 /* a pocket: two layers */
    MeshList s = { &stock, 1, 1 }, t = { &target, 1, 1 };
    Layers l; Error err = { { 0 } };
    bool ok = layers_build(&s, &t, &cfg, &l, NULL, &err);
    if (!ok) fprintf(stderr, "%s\n", err.msg);
    CHECK(ok);
    if (ok) {
        CHECK(l.ignored_groups == 1);
        CHECK(l.ignored_count == 2);
        for (int i = 0; i < l.ignored_count && i < 2; i++) {
            CHECK(l.ignored[i].group == 0);
            CHECK_NEAR(l.ignored[i].x, 30.015, 1e-3);
            CHECK_NEAR(l.ignored[i].y, 15.015, 1e-3);
            CHECK_NEAR(l.ignored[i].area, 0.0018, 2e-4);
        }
        layers_free(&l);
    }
    mesh_free(&stock); mesh_free(&target);
}

/* A box that leans a little, as 173 slabs each a hair further along, in a 3D stock: every layer adds
   a corner next to the one above, on a long edge. Whatever is done to keep the growing keepout small
   must not let it shrink layer after layer: the last one covers every target section, within the
   precision of the kept outlines. */
TEST(keepout_of_a_leaning_body_does_not_shrink_with_the_layers)
{
    enum { SLABS = 173 };                     /* not a whole number of the blocks the keepout is made in */
    const double height = 17.3, dz = height / SLABS, shift = 0.00175, turn = 3 * 3.14159265358979323846 / 180;
    double profile[6][2] = { { 0, height }, { 2, height }, { 4, height - 1 }, { 6, height - 1 }, { 8, height }, { 44, height } };
    Config cfg = make_cfg();
    Mesh stock = shape_profile_plate(20, profile, 6), target = shape_profile_plate(20, profile, 6);
    shape_translate(&stock, 60, 0, 0);
    shape_translate(&target, 60, 0, 0);
    for (int body = 0; body < 2; body++)
        for (int i = 0; i < SLABS; i++) {
            double len = body ? 30 : 38;          /* the stock is longer at the leading end only */
            double c[4][2] = { { 0, 0 }, { len, 0 }, { len, 10 }, { 0, 10 } };
            Loop l = { malloc(8 * sizeof(double)), 4 };
            if (!l.xy) abort();
            for (int k = 0; k < 4; k++) {
                l.xy[2 * k] = 5 + i * shift + c[k][0] * cos(turn) - c[k][1] * sin(turn);
                l.xy[2 * k + 1] = 15 + c[k][0] * sin(turn) + c[k][1] * cos(turn);
            }
            shape_add_walls(body ? &target : &stock, l, height - (i + 1) * dz, height - i * dz);    /* slab 0 on top */
            loop_free(&l);
        }
    MeshList s = { &stock, 1, 1 }, t = { &target, 1, 1 };
    Layers l; Error err = { { 0 } };
    bool ok = layers_build(&s, &t, &cfg, &l, NULL, &err);
    if (!ok) fprintf(stderr, "%s\n", err.msg);
    CHECK(ok);
    if (ok) {
        CHECK(l.stock_is_3d);
        CHECK(l.count >= SLABS);
        Shape all = { 0 }, missing;
        for (int i = 0; i < l.count; i++) shape_union_into(&all, &l.items[i].target);
        const Shape *kept = &l.items[l.count - 1].keepout;
        shape_difference(&all, kept, &missing);
        double far = 0;
        for (int i = 0; i < missing.count; i++)
            for (int k = 0; k < missing.items[i].n; k++)
                far = fmax(far, shape_boundary_distance(kept, missing.items[i].xy[2 * k], missing.items[i].xy[2 * k + 1]));
        CHECK(far < 0.0005);                      /* 0.0001 as it is; 0.016 when each layer simplified the one above */
        shape_free(&all); shape_free(&missing);
        layers_free(&l);
    }
    mesh_free(&stock); mesh_free(&target);
}

int main(void)
{
    RUN(new_hole_gives_one_layer_one_region);
    RUN(blind_pocket_gives_two_layers);
    RUN(different_tessellation_is_not_removal);
    RUN(negative_coordinates);
    RUN(trimmed_3d_stock_is_one_through_cut);
    RUN(thick_layer_of_a_3d_stock_holds_the_whole_slope);
    RUN(flat_stock_is_not_3d);
    RUN(cut_under_the_target_of_a_3d_stock_is_undercut);
    RUN(target_face_looking_down_is_undercut);
    RUN(ramp_is_a_surface_not_layers);
    RUN(flat_floor_between_slopes_is_a_level);
    RUN(overhang_above_a_slope_is_undercut);
    RUN(almost_flat_face_looking_down_is_flat);
    RUN(ramp_beside_a_pocket_keeps_the_pocket_level);
    RUN(target_outside_stock_is_error);
    RUN(undercut_target_is_error);
    RUN(undercut_stock_is_error);
    RUN(open_section_is_error);
    RUN(keepout_accumulates_from_above);
    RUN(float_noise_sliver_is_not_a_sloped_face);
    RUN(overlapping_target_bodies_are_their_union);
    RUN(overlapping_stock_bodies_are_their_union);
    RUN(target_above_the_stock_is_error);
    RUN(target_below_the_stock_is_error);
    RUN(target_off_the_stock_bottom_is_error);
    RUN(target_lower_than_stock_top_is_facing);
    RUN(target_within_tolerance_of_the_stock_is_accepted);
    RUN(small_ignored_pieces_are_recorded_together);
    RUN(keepout_of_a_leaning_body_does_not_shrink_with_the_layers);
    TEST_MAIN_END;
}
