#include "test.h"
#include "pipeline_helper.h"
#include "player.h"
#include "simulate.h"

#include <stdlib.h>

#define TEST(name) static void name(void)
#define SMALL_INTERVAL 10         /* snapshots well inside the test job, so restores are exercised */

/* ---- fixture: a plate trimmed at one corner, with a bored hole ---- */

typedef struct { Case c; HeightMap stock; double r, bottom; } Fixture;

static bool fixture_make(Fixture *f)
{
    memset(f, 0, sizeof *f);
    Config cfg = make_cfg();
    Mesh stock = plate(), target = trimmed_plate();
    add_circle_hole(&target, 35, 15, 6, 0, 3);
    f->c = run_case(&stock, &target, NULL, &cfg);
    mesh_free(&stock);
    mesh_free(&target);
    if (!f->c.ok) { fprintf(stderr, "%s\n", f->c.err.msg); CHECK(0); return false; }
    f->r = tool_radius(&cfg);
    f->bottom = f->c.layers.stock_bottom;
    heightmap_from_layers(&f->c.layers, false, f->r, &f->stock);
    CHECK(f->c.segments.count > 4 * SMALL_INTERVAL);
    return f->c.segments.count > 4 * SMALL_INTERVAL;
}

static void fixture_free(Fixture *f)
{
    heightmap_free(&f->stock);
    case_free(&f->c);
}

static double duration(const Fixture *f) { return f->c.segments.items[f->c.segments.count - 1].t_end; }
static double seg_start(const Fixture *f, int k) { return k > 0 ? f->c.segments.items[k - 1].t_end : 0; }
static double seg_time(const Fixture *f, int k, double frac)
{
    return seg_start(f, k) + frac * (f->c.segments.items[k].t_end - seg_start(f, k));
}

/* The stock after the first n segments, then `frac` of segment n. */
static void simulate(const Fixture *f, int n, double frac, HeightMap *out)
{
    heightmap_copy(&f->stock, out);
    for (int i = 0; i < n; i++) sim_apply(out, &f->c.segments.items[i], 1.0, f->r, f->bottom);
    if (n < f->c.segments.count && frac > 0) sim_apply(out, &f->c.segments.items[n], frac, f->r, f->bottom);
}

static long differing_cells(const HeightMap *a, const HeightMap *b)
{
    if (a->grid.nx != b->grid.nx || a->grid.ny != b->grid.ny) return -1;
    long n = 0;
    for (size_t i = 0; i < (size_t)a->grid.nx * (size_t)a->grid.ny; i++) n += a->h[i] != b->h[i];
    return n;
}

static void check_surface(const Player *p, const Fixture *f, int n, double frac)
{
    HeightMap want;
    simulate(f, n, frac, &want);
    long d = differing_cells(player_surface(p), &want);
    if (d != 0) fprintf(stderr, "  %ld cells differ after %d segments + %.3f\n", d, n, frac);
    CHECK(d == 0);
    heightmap_free(&want);
}

/* A cutting segment near the middle of the job that moves at least 1 mm in XY. */
static int middle_cut(const Fixture *f)
{
    const SegmentList *s = &f->c.segments;
    for (int k = s->count / 2; k < s->count; k++) {
        const Segment *g = &s->items[k];
        if (g->cutting && hypot(g->x1 - g->x0, g->y1 - g->y0) >= 1.0) return k;
    }
    CHECK(0);
    return s->count / 2;
}

/* ---- tests ---- */

TEST(seek_to_end_matches_full_simulation)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    Player *p = player_new(&f.stock, &f.c.segments, f.r, f.bottom);
    CHECK_NEAR(player_duration(p), duration(&f), 1e-9);
    player_seek(p, duration(&f));
    CHECK_NEAR(player_time(p), duration(&f), 1e-9);
    CHECK(player_segment(p) == f.c.segments.count - 1);
    check_surface(p, &f, f.c.segments.count, 0);
    player_free(p);
    fixture_free(&f);
}

TEST(seek_back_restores_material)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    Player *p = player_new(&f.stock, &f.c.segments, f.r, f.bottom);
    Player *q = player_new_with(&f.stock, &f.c.segments, f.r, f.bottom, SMALL_INTERVAL, PLAYER_SNAPSHOT_BUDGET);
    Player *both[2] = { p, q };
    for (int i = 0; i < 2; i++) {
        player_seek(both[i], duration(&f));
        player_seek(both[i], 0);
        CHECK_NEAR(player_time(both[i]), 0, 1e-12);
        CHECK(player_segment(both[i]) == 0);
        CHECK(differing_cells(player_surface(both[i]), &f.stock) == 0);
    }
    player_free(p);
    player_free(q);
    fixture_free(&f);
}

TEST(seek_is_path_independent)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    int k = middle_cut(&f);
    double T = seg_time(&f, k, 0.5);
    Player *direct = player_new_with(&f.stock, &f.c.segments, f.r, f.bottom, SMALL_INTERVAL, PLAYER_SNAPSHOT_BUDGET);
    Player *back = player_new_with(&f.stock, &f.c.segments, f.r, f.bottom, SMALL_INTERVAL, PLAYER_SNAPSHOT_BUDGET);
    player_seek(direct, T);
    player_seek(back, duration(&f));
    player_seek(back, T);
    CHECK(player_segment(direct) == k && player_segment(back) == k);
    CHECK(differing_cells(player_surface(direct), player_surface(back)) == 0);
    check_surface(back, &f, k, 0.5);
    /* the partial segment is not committed: moving on within it and back again is exact too */
    player_seek(back, seg_time(&f, k, 0.9));
    check_surface(back, &f, k, 0.9);
    player_seek(back, seg_time(&f, k, 0.2));
    check_surface(back, &f, k, 0.2);
    player_free(direct);
    player_free(back);
    fixture_free(&f);
}

TEST(widened_interval_seeks_back_correctly)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    int n = f.c.segments.count;
    size_t snap = (size_t)f.stock.grid.nx * (size_t)f.stock.grid.ny * sizeof(float);
    Player *p = player_new_with(&f.stock, &f.c.segments, f.r, f.bottom, SMALL_INTERVAL, 3 * snap);
    int iv = player_snapshot_interval(p);
    CHECK(iv > SMALL_INTERVAL);
    CHECK((n - 1) / iv <= 3);                           /* at most three snapshots after t = 0 */
    int ks[] = { n - 1, n / 10, (9 * n) / 10, n / 2, iv, iv - 1, 2 * iv + 1, 1 };
    for (size_t i = 0; i < sizeof ks / sizeof *ks; i++) {
        player_seek(p, seg_time(&f, ks[i], 0.5));
        check_surface(p, &f, ks[i], 0.5);
    }
    player_free(p);

    Player *only_start = player_new_with(&f.stock, &f.c.segments, f.r, f.bottom, SMALL_INTERVAL, snap - 1);
    CHECK(player_snapshot_interval(only_start) >= n);
    player_seek(only_start, duration(&f));
    player_seek(only_start, seg_time(&f, n / 3, 0.5));
    check_surface(only_start, &f, n / 3, 0.5);
    player_free(only_start);

    Player *dflt = player_new(&f.stock, &f.c.segments, f.r, f.bottom);
    CHECK(player_snapshot_interval(dflt) == PLAYER_SNAPSHOT_SEGMENTS);   /* the test map fits the budget */
    player_free(dflt);
    fixture_free(&f);
}

TEST(tool_position_interpolates_within_segment)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    Player *p = player_new(&f.stock, &f.c.segments, f.r, f.bottom);
    double xyz[3];
    const Segment *s0 = &f.c.segments.items[0];
    player_tool(p, xyz);
    CHECK_NEAR(xyz[0], s0->x0, 1e-9);
    CHECK_NEAR(xyz[1], s0->y0, 1e-9);
    CHECK_NEAR(xyz[2], s0->z0, 1e-9);

    int k = middle_cut(&f);
    const Segment *s = &f.c.segments.items[k];
    player_seek(p, seg_time(&f, k, 0.25));
    CHECK(player_segment(p) == k);
    player_tool(p, xyz);
    CHECK_NEAR(xyz[0], s->x0 + 0.25 * (s->x1 - s->x0), 1e-6);
    CHECK_NEAR(xyz[1], s->y0 + 0.25 * (s->y1 - s->y0), 1e-6);
    CHECK_NEAR(xyz[2], s->z0 + 0.25 * (s->z1 - s->z0), 1e-6);

    const Segment *last = &f.c.segments.items[f.c.segments.count - 1];
    player_seek(p, duration(&f));
    player_tool(p, xyz);
    CHECK_NEAR(xyz[0], last->x1, 1e-9);
    CHECK_NEAR(xyz[1], last->y1, 1e-9);
    CHECK_NEAR(xyz[2], last->z1, 1e-9);
    player_free(p);
    fixture_free(&f);
}

TEST(seek_clamps_out_of_range)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    Player *p = player_new(&f.stock, &f.c.segments, f.r, f.bottom);
    player_seek(p, duration(&f) + 100);
    CHECK_NEAR(player_time(p), duration(&f), 1e-9);
    check_surface(p, &f, f.c.segments.count, 0);
    player_seek(p, -5);
    CHECK_NEAR(player_time(p), 0, 1e-12);
    CHECK(differing_cells(player_surface(p), &f.stock) == 0);
    player_free(p);
    fixture_free(&f);
}

/* Every cell that differs between a and b lies inside the rectangle. */
static bool rect_covers(const HeightMap *a, const HeightMap *b, int x0, int y0, int x1, int y1)
{
    int nx = a->grid.nx;
    for (int iy = 0; iy < a->grid.ny; iy++)
        for (int ix = 0; ix < nx; ix++) {
            size_t i = (size_t)iy * (size_t)nx + (size_t)ix;
            if (a->h[i] != b->h[i] && (ix < x0 || ix > x1 || iy < y0 || iy > y1)) return false;
        }
    return true;
}

TEST(dirty_rect_covers_changes_and_resets)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    Player *p = player_new_with(&f.stock, &f.c.segments, f.r, f.bottom, SMALL_INTERVAL, PLAYER_SNAPSHOT_BUDGET);
    const Grid *g = &f.stock.grid;
    int x0, y0, x1, y1;
    player_dirty_rect(p, &x0, &y0, &x1, &y1);             /* first call: everything */
    CHECK(x0 == 0 && y0 == 0 && x1 == g->nx - 1 && y1 == g->ny - 1);
    player_dirty_rect(p, &x0, &y0, &x1, &y1);
    CHECK(x0 > x1 && y0 > y1);

    HeightMap before;
    heightmap_copy(player_surface(p), &before);
    int k = middle_cut(&f);
    player_seek(p, seg_time(&f, k, 0.5));
    player_dirty_rect(p, &x0, &y0, &x1, &y1);
    CHECK(x0 <= x1 && y0 <= y1);
    CHECK(x0 >= 0 && y0 >= 0 && x1 < g->nx && y1 < g->ny);
    CHECK(rect_covers(&before, player_surface(p), x0, y0, x1, y1));
    CHECK(x1 - x0 < g->nx - 1 || y1 - y0 < g->ny - 1);   /* not just the whole grid */
    player_dirty_rect(p, &x0, &y0, &x1, &y1);
    CHECK(x0 > x1 && y0 > y1);

    /* within the same segment: only the partial cut changes */
    heightmap_free(&before);
    heightmap_copy(player_surface(p), &before);
    player_seek(p, seg_time(&f, k, 0.8));
    player_dirty_rect(p, &x0, &y0, &x1, &y1);
    CHECK(rect_covers(&before, player_surface(p), x0, y0, x1, y1));

    /* backwards: material comes back, and the rectangle says where */
    heightmap_free(&before);
    heightmap_copy(player_surface(p), &before);
    player_seek(p, seg_time(&f, k / 3, 0.5));
    player_dirty_rect(p, &x0, &y0, &x1, &y1);
    CHECK(differing_cells(&before, player_surface(p)) > 0);
    CHECK(rect_covers(&before, player_surface(p), x0, y0, x1, y1));
    player_dirty_rect(p, &x0, &y0, &x1, &y1);
    CHECK(x0 > x1 && y0 > y1);
    heightmap_free(&before);
    player_free(p);
    fixture_free(&f);
}

TEST(zero_segment_job_stays_at_the_stock)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    SegmentList none = { 0 };
    Player *p = player_new(&f.stock, &none, f.r, f.bottom);
    CHECK(player_duration(p) == 0);
    CHECK(player_segment(p) == -1);
    int x0, y0, x1, y1;
    player_dirty_rect(p, &x0, &y0, &x1, &y1);
    CHECK(x0 == 0 && y0 == 0 && x1 == f.stock.grid.nx - 1 && y1 == f.stock.grid.ny - 1);
    player_seek(p, 5);
    CHECK(player_time(p) == 0);
    double xyz[3] = { 1, 1, 1 };
    player_tool(p, xyz);
    CHECK(xyz[0] == 0 && xyz[1] == 0 && xyz[2] == 0);
    CHECK(differing_cells(player_surface(p), &f.stock) == 0);
    player_dirty_rect(p, &x0, &y0, &x1, &y1);
    CHECK(x0 > x1 && y0 > y1);
    player_seek(p, -1);
    CHECK(player_time(p) == 0);
    player_free(p);
    fixture_free(&f);
}

/* Every segment ends at t = 0 (the parser never makes these; the player must still cope): time 0 is
   the end of the job, so every segment is applied. */
TEST(zero_duration_job_is_complete_at_time_zero)
{
    Fixture f;
    if (!fixture_make(&f)) return;
    SegmentList segs = { 0 };
    Segment a = { 10, 10, 1, 10, 10, -1, true, 1, 0 }, b = { 10, 10, -1, 30, 10, -1, true, 2, 0 };
    LIST_PUSH(&segs, a);
    LIST_PUSH(&segs, b);
    Player *p = player_new_with(&f.stock, &segs, f.r, f.bottom, 1, PLAYER_SNAPSHOT_BUDGET);
    CHECK(player_duration(p) == 0);
    player_seek(p, 3);
    CHECK(player_time(p) == 0);
    CHECK(player_segment(p) == 1);
    HeightMap want;
    heightmap_copy(&f.stock, &want);
    sim_apply(&want, &a, 1, f.r, f.bottom);
    sim_apply(&want, &b, 1, f.r, f.bottom);
    CHECK(differing_cells(player_surface(p), &want) == 0);
    double xyz[3];
    player_tool(p, xyz);
    CHECK(xyz[0] == 30 && xyz[1] == 10 && xyz[2] == -1);
    player_seek(p, 0);
    CHECK(differing_cells(player_surface(p), &want) == 0);
    heightmap_free(&want);
    player_free(p);
    free(segs.items);
    fixture_free(&f);
}

int main(void)
{
    RUN(seek_to_end_matches_full_simulation);
    RUN(seek_back_restores_material);
    RUN(seek_is_path_independent);
    RUN(widened_interval_seeks_back_correctly);
    RUN(tool_position_interpolates_within_segment);
    RUN(seek_clamps_out_of_range);
    RUN(dirty_rect_covers_changes_and_resets);
    RUN(zero_segment_job_stays_at_the_stock);
    RUN(zero_duration_job_is_complete_at_time_zero);
    TEST_MAIN_END;
}
