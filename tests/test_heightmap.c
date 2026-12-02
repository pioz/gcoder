#include "test.h"
#include "pipeline_helper.h"
#include "heightmap.h"

#include <stdlib.h>

#define TEST(name) static void name(void)

/* The height of the cell containing (x, y); NAN outside the grid. */
static double at(const HeightMap *h, double x, double y)
{
    int ix = (int)floor((x - h->grid.x0) / h->grid.cell), iy = (int)floor((y - h->grid.y0) / h->grid.cell);
    if (ix < 0 || iy < 0 || ix >= h->grid.nx || iy >= h->grid.ny) return NAN;
    return h->h[(size_t)iy * (size_t)h->grid.nx + (size_t)ix];
}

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
    CHECK_NEAR(t.grid.cell, 0.05, 1e-12);                /* heightmap_cell(2.0) */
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

TEST(cell_scales_with_the_tool)
{
    CHECK_NEAR(heightmap_cell(2.0), 0.05, 1e-12);
    CHECK_NEAR(heightmap_cell(3.0), 0.05, 1e-12);
    CHECK_NEAR(heightmap_cell(1.0), 0.025, 1e-12);
    CHECK_NEAR(heightmap_cell(0.8), 0.02, 1e-12);
    CHECK_NEAR(heightmap_cell(0.6), 0.02, 1e-12);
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
    RUN(cell_scales_with_the_tool);
    RUN(heightmap_of_plate_with_hole);
    RUN(heightmap_negative_coordinates);
    RUN(target_map_matches_the_model_footprint);
    TEST_MAIN_END;
}
