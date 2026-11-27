#include "test.h"
#include "pipeline_helper.h"

#include <stdlib.h>

#define TEST(name) static void name(void)
#define PI 3.14159265358979323846

/* ---- meshes ---- */

static void rotate_mesh(Mesh *m, double deg)
{
    double c = cos(deg * PI / 180), s = sin(deg * PI / 180);
    for (int i = 0; i < m->nv; i++) {
        double x = m->v[i][0], y = m->v[i][1];
        m->v[i][0] = c * x - s * y;
        m->v[i][1] = s * x + c * y;
    }
}

/* ---- pipeline ---- */

typedef struct {
    Mesh stock, target;
    MeshList fixtures;
    Layers layers;
    FeatureList f;
    Toolpath tp;
    IssueList issues;
    SegList walls;                /* target section at mid height */
} Job;

/* Zeroes the stock at its top, then layers, features, order and toolpath. */
static bool job_run(Job *j, const Config *cfg)
{
    double lo[3], hi[3];
    mesh_bounds(&j->stock, lo, hi);
    shape_translate(&j->stock, 0, 0, -hi[2]);
    shape_translate(&j->target, 0, 0, -hi[2]);
    mesh_section(&j->target, (lo[2] - hi[2]) / 2, &j->walls);
    Error err = { { 0 } };
    memset(&j->f, 0, sizeof j->f);
    memset(&j->tp, 0, sizeof j->tp);
    if (!layers_build_one(&j->stock, &j->target, cfg, &j->layers, &err)) { fprintf(stderr, "%s\n", err.msg); CHECK(0); return false; }
    if (!features_find(&j->layers, cfg, &j->f, &err)) { fprintf(stderr, "%s\n", err.msg); CHECK(0); return false; }
    features_order(&j->f, cfg);
    bool ok = toolpath_build(&j->layers, &j->f, &j->fixtures, cfg, &j->tp, &j->issues, &err);
    if (!ok) fprintf(stderr, "%s\n", err.msg);
    CHECK(ok);
    return ok;
}

static void job_free(Job *j)
{
    toolpath_free(&j->tp);
    features_free(&j->f);
    layers_free(&j->layers);
    issues_free(&j->issues);
    seglist_free(&j->walls);
    meshlist_free(&j->fixtures);
    mesh_free(&j->stock);
    mesh_free(&j->target);
}

/* ---- path sampling ---- */

/* Points along the moves of one feature; run_start marks a point that does not continue the
   previous one (the first point after travel). Arcs are sampled every 5 degrees. */
typedef struct { double (*p)[3]; bool *run_start; int n, cap; } Pts;

static void pts_push(Pts *s, double x, double y, double z, bool start)
{
    if (s->n == s->cap) {
        s->cap = s->cap ? 2 * s->cap : 64;
        s->p = realloc(s->p, (size_t)s->cap * sizeof *s->p);
        s->run_start = realloc(s->run_start, (size_t)s->cap * sizeof *s->run_start);
        if (!s->p || !s->run_start) abort();
    }
    s->p[s->n][0] = x; s->p[s->n][1] = y; s->p[s->n][2] = z;
    s->run_start[s->n++] = start;
}

static void pts_free(Pts *s) { free(s->p); free(s->run_start); memset(s, 0, sizeof *s); }

static Pts feature_path_points(const Toolpath *tp, int idx)
{
    Pts s = { 0 };
    for (int m = 1; m < tp->count; m++) {
        const Move *mv = &tp->items[m], *pv = &tp->items[m - 1];
        if (mv->feature != idx) continue;
        if (pv->feature != idx) pts_push(&s, pv->x, pv->y, pv->z, true);
        if (mv->kind == MOVE_FEED || mv->kind == MOVE_RAPID) {
            pts_push(&s, mv->x, mv->y, mv->z, false);
            continue;
        }
        double cx = pv->x + mv->i, cy = pv->y + mv->j;
        double a0 = atan2(pv->y - cy, pv->x - cx), a1 = atan2(mv->y - cy, mv->x - cx);
        double sweep = a1 - a0;
        if (mv->kind == MOVE_ARC_CCW) { while (sweep <= 1e-12) sweep += 2 * PI; }
        else { while (sweep >= -1e-12) sweep -= 2 * PI; }
        double rad = hypot(pv->x - cx, pv->y - cy);
        int n = (int)ceil(fabs(sweep) / (5 * PI / 180));
        for (int k = 1; k <= n; k++) {
            double t = (double)k / n, a = a0 + sweep * t;
            pts_push(&s, cx + rad * cos(a), cy + rad * sin(a), pv->z + (mv->z - pv->z) * t, false);
        }
    }
    return s;
}

static double seg_distance(const Seg2 *g, double x, double y)
{
    double dx = g->bx - g->ax, dy = g->by - g->ay, l2 = dx * dx + dy * dy;
    double t = l2 > 0 ? ((x - g->ax) * dx + (y - g->ay) * dy) / l2 : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    return hypot(x - g->ax - t * dx, y - g->ay - t * dy);
}

static double walls_distance(const SegList *w, double x, double y)
{
    double best = INFINITY;
    for (int i = 0; i < w->count; i++) {
        double d = seg_distance(&w->items[i], x, y);
        if (d < best) best = d;
    }
    return best;
}

/* Every point of the feature's path and every midpoint between consecutive points is one tool
   radius (1.0 +- 0.005) from the walls; farther is allowed only within r + 0.1 of a concave corner. */
static void check_one_radius(const Pts *s, const SegList *walls, const double (*concave)[2], int nconcave)
{
    int bad = 0;
    for (int k = 0; k < s->n; k++) {
        for (int half = 0; half < 2; half++) {
            double x = s->p[k][0], y = s->p[k][1];
            if (half) {
                if (k == 0 || s->run_start[k]) continue;
                x = (x + s->p[k - 1][0]) / 2; y = (y + s->p[k - 1][1]) / 2;
            }
            double d = walls_distance(walls, x, y);
            bool near_concave = false;
            for (int c = 0; c < nconcave; c++)
                if (hypot(x - concave[c][0], y - concave[c][1]) < 1.1) near_concave = true;
            if (d < 0.995 || (d > 1.005 && !near_concave)) {
                if (bad++ == 0) fprintf(stderr, "  point (%.4f, %.4f) is %.5f from the walls\n", x, y, d);
            }
        }
    }
    CHECK(s->n > 0);
    CHECK(bad == 0);
}

static bool horizontal_feed(const Toolpath *tp, int m, int idx)
{
    return m > 0 && tp->items[m].feature == idx && tp->items[m].kind == MOVE_FEED
        && fabs(tp->items[m].z - tp->items[m - 1].z) < 1e-12;
}

/* ---- tests ---- */

/* Plate with a drill, a bore, a slot, a pocket and a trimmed corner. */
static Job mixed_job(void)
{
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    j.target = trimmed_plate();
    add_circle_hole(&j.target, 30, 5, 2, 0, 3);
    add_circle_hole(&j.target, 50, 22, 5, 0, 3);
    add_rect_hole(&j.target, 20, 12, 32, 15, 0, 3);
    add_rect_hole(&j.target, 40, 5, 50, 11, 2, 3);
    add_circle_hole(&j.target, 5, 5, 2, 0, 3);
    return j;
}

TEST(rapids_only_at_safe_z)
{
    Job j = mixed_job();
    Config cfg = make_cfg();
    if (job_run(&j, &cfg)) {
        CHECK(j.f.count == 6);
        CHECK_NEAR(j.tp.safe_z, 5.0, 1e-9);
        CHECK(j.tp.count > 10);
        int bad = 0;
        for (int m = 0; m < j.tp.count; m++) {
            const Move *mv = &j.tp.items[m];
            if (mv->kind != MOVE_RAPID) { CHECK(mv->feed > 0); continue; }
            CHECK(mv->feed == 0);
            CHECK(mv->feature == -1);
            bool xy_change = m == 0 || fabs(mv->x - j.tp.items[m - 1].x) > 1e-12 || fabs(mv->y - j.tp.items[m - 1].y) > 1e-12;
            if (xy_change && fabs(mv->z - j.tp.safe_z) > 1e-12) bad++;
            if (mv->z < 0) bad++;           /* a rapid never ends below the stock top */
        }
        CHECK(bad == 0);
        if (j.tp.count > 0) {
            CHECK_NEAR(j.tp.items[0].z, j.tp.safe_z, 1e-12);
            CHECK_NEAR(j.tp.items[j.tp.count - 1].z, j.tp.safe_z, 1e-12);
        }
        for (int i = 0; i < j.f.count; i++) {
            Pts s = feature_path_points(&j.tp, i);
            CHECK(s.n > 0);
            pts_free(&s);
        }
        CHECK(j.issues.count == 0);
    }
    job_free(&j);
}

TEST(safe_z_clears_fixtures)
{
    Job j = mixed_job();
    Mesh clamp = box("clamp", 70, 0, -3, 80, 10, 6);
    LIST_PUSH(&j.fixtures, clamp);
    Config cfg = make_cfg();
    if (job_run(&j, &cfg)) {
        CHECK_NEAR(j.tp.safe_z, 11.0, 1e-9);
        for (int m = 1; m < j.tp.count; m++) {
            const Move *mv = &j.tp.items[m], *pv = &j.tp.items[m - 1];
            if (mv->kind == MOVE_RAPID && (mv->x != pv->x || mv->y != pv->y)) CHECK_NEAR(mv->z, 11.0, 1e-12);
        }
    }
    job_free(&j);
}

TEST(drill_pecks_to_through_depth)
{
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    double hole[1][3] = { { 20, 15, 2 } };
    j.target = shape_plate(60, 30, 3, hole, 1, 64);
    Config cfg = make_cfg();
    if (job_run(&j, &cfg)) {
        CHECK(j.f.count == 1 && j.f.items[0].kind == FEAT_DRILL);
        double zmin = INFINITY;
        int retracts = 0;
        for (int m = 0; m < j.tp.count; m++) {
            const Move *mv = &j.tp.items[m];
            if (mv->z < zmin) zmin = mv->z;
            if (mv->feature != 0) continue;
            CHECK(mv->kind == MOVE_FEED);
            CHECK_NEAR(mv->x, 20, 1e-9); CHECK_NEAR(mv->y, 15, 1e-9);
            if (fabs(mv->z - 1.0) < 1e-12) retracts++;
        }
        CHECK_NEAR(zmin, -3.3, 1e-9);
        CHECK(retracts == 7);           /* one per peck: -0.5 ... -3.0, -3.3 */
    }
    job_free(&j);
}

static void check_bore(Direction dir, MoveKind expected, double diameter)
{
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    double hole[1][3] = { { 20, 15, diameter } };
    j.target = shape_plate(60, 30, 3, hole, 1, 64);
    Config cfg = make_cfg();
    cfg.direction = dir;
    if (job_run(&j, &cfg)) {
        CHECK(j.f.count == 1 && j.f.items[0].kind == FEAT_BORE);
        int arcs = 0, wrong = 0;
        double zmin = INFINITY;
        for (int m = 1; m < j.tp.count; m++) {
            const Move *mv = &j.tp.items[m], *pv = &j.tp.items[m - 1];
            if (mv->z < zmin) zmin = mv->z;
            if (mv->kind != MOVE_ARC_CW && mv->kind != MOVE_ARC_CCW) continue;
            arcs++;
            if (mv->kind != expected) wrong++;
            CHECK_NEAR(hypot(mv->x - 20, mv->y - 15), (diameter - 2.0) / 2, 1e-6);
            CHECK_NEAR(pv->x + mv->i, 20, 1e-6); CHECK_NEAR(pv->y + mv->j, 15, 1e-6);
        }
        CHECK(arcs == 2 * 7 + 2);      /* two half circles per pass, then a flat circle */
        CHECK(wrong == 0);
        CHECK_NEAR(zmin, -3.3, 1e-9);
    }
    job_free(&j);
}

TEST(bore_uses_ccw_arcs_of_correct_radius) { check_bore(DIR_CLIMB, MOVE_ARC_CCW, 5.0); }
TEST(conventional_reverses_bore_direction) { check_bore(DIR_CONVENTIONAL, MOVE_ARC_CW, 5.0); }
/* 0.05 mm over the tool: pecking would leave the wall 0.025 mm off, so it is a bore with a 0.025 helix. */
TEST(slightly_oversize_hole_is_bore_with_tiny_helix) { check_bore(DIR_CLIMB, MOVE_ARC_CCW, 2.05); }

static Job slot_job(void)
{
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    j.target = plate();
    add_rect_hole(&j.target, 20, 12, 32, 15, 0, 3);
    return j;
}

static Job trim_job(double deg)
{
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    j.target = trimmed_plate();
    rotate_mesh(&j.stock, deg);
    rotate_mesh(&j.target, deg);
    return j;
}

TEST(contour_stays_one_radius_from_target)
{
    Config cfg = make_cfg();
    Job j = slot_job();
    if (job_run(&j, &cfg)) {
        CHECK(j.f.count == 1 && j.f.items[0].kind == FEAT_CONTOUR);
        Pts s = feature_path_points(&j.tp, 0);
        check_one_radius(&s, &j.walls, NULL, 0);
        pts_free(&s);
    }
    job_free(&j);

    j = trim_job(17);
    if (job_run(&j, &cfg)) {
        CHECK(j.f.count == 1 && j.f.items[0].kind == FEAT_CONTOUR && j.f.items[0].outer);
        double c = cos(17 * PI / 180), s17 = sin(17 * PI / 180);
        double concave[1][2] = { { c * 10 - s17 * 20, s17 * 10 + c * 20 } };
        Pts s = feature_path_points(&j.tp, 0);
        check_one_radius(&s, &j.walls, concave, 1);
        pts_free(&s);
    }
    job_free(&j);
}

TEST(corner_trim_follows_only_the_new_edge)
{
    Config cfg = make_cfg();
    Job j = trim_job(0);
    if (job_run(&j, &cfg)) {
        double z[16], len[16];
        int nz = 0;
        for (int m = 1; m < j.tp.count; m++) {
            if (!horizontal_feed(&j.tp, m, 0)) continue;
            const Move *mv = &j.tp.items[m], *pv = &j.tp.items[m - 1];
            int k = 0;
            while (k < nz && fabs(z[k] - mv->z) > 1e-9) k++;
            if (k == nz) { if (nz == 16) { CHECK(0); break; } z[nz] = mv->z; len[nz++] = 0; }
            len[k] += hypot(mv->x - pv->x, mv->y - pv->y);
        }
        CHECK(nz == 7);
        for (int k = 0; k < nz; k++) {
            CHECK(len[k] < 30);
            CHECK(len[k] > 19);          /* both new edges, 10 + 10 minus the radius at the inner corner */
        }
    }
    job_free(&j);
}

TEST(slot_loop_is_counter_clockwise_under_climb)
{
    Config cfg = make_cfg();
    Job j = slot_job();
    if (job_run(&j, &cfg)) {
        double area2 = 0;
        int n = 0;
        for (int m = 1; m < j.tp.count; m++) {
            if (!horizontal_feed(&j.tp, m, 0) || fabs(j.tp.items[m].z + 3.3) > 1e-9) continue;
            const Move *mv = &j.tp.items[m], *pv = &j.tp.items[m - 1];
            area2 += pv->x * mv->y - mv->x * pv->y;
            n++;
        }
        CHECK(n >= 4);
        CHECK_NEAR(area2 / 2, 10.0, 0.01);     /* 12x3 slot shrunk by the radius: 10x1, counter-clockwise */
    }
    job_free(&j);
}

/* For every cutting move of the trim, the target is on the right (climb) or on the left. */
static void check_trim_side(Direction dir)
{
    Config cfg = make_cfg();
    cfg.direction = dir;
    Job j = trim_job(0);
    if (job_run(&j, &cfg)) {
        int n = 0, wrong = 0;
        for (int m = 1; m < j.tp.count; m++) {
            if (!horizontal_feed(&j.tp, m, 0)) continue;
            const Move *mv = &j.tp.items[m], *pv = &j.tp.items[m - 1];
            double dx = mv->x - pv->x, dy = mv->y - pv->y, l = hypot(dx, dy);
            if (l < 0.01) continue;
            double mx = (mv->x + pv->x) / 2, my = (mv->y + pv->y) / 2, nx = dy / l * 0.5, ny = -dx / l * 0.5;
            double right = walls_distance(&j.walls, mx + nx, my + ny), left = walls_distance(&j.walls, mx - nx, my - ny);
            if ((dir == DIR_CLIMB) != (right < left)) wrong++;
            n++;
        }
        CHECK(n > 0);
        CHECK(wrong == 0);
    }
    job_free(&j);
}

TEST(outer_trim_runs_clockwise_under_climb)
{
    check_trim_side(DIR_CLIMB);
    check_trim_side(DIR_CONVENTIONAL);
}

static Job pocket_job(void)
{
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    j.target = plate();
    add_rect_hole(&j.target, 20, 10, 30, 16, 2, 3);
    return j;
}

static void check_pocket_finishing_ring(Direction dir)
{
    Config cfg = make_cfg();
    cfg.direction = dir;
    Job j = pocket_job();
    if (job_run(&j, &cfg)) {
        CHECK(j.f.count == 1 && j.f.items[0].kind == FEAT_POCKET);
        seglist_free(&j.walls);
        mesh_section(&j.target, -0.5, &j.walls);     /* the pocket is 1 mm deep */
        /* The finishing ring of the last pass: back from the last cutting move to where the loop started. */
        int last = -1;
        for (int m = 0; m < j.tp.count; m++) if (j.tp.items[m].feature == 0) last = m;
        CHECK(last > 0);
        if (last > 0) {
            const Move *end = &j.tp.items[last];
            CHECK_NEAR(end->z, -1.0, 1e-9);
            int first = last;
            while (first > 1 && horizontal_feed(&j.tp, first, 0)
                   && !(fabs(j.tp.items[first - 1].x - end->x) < 1e-9 && fabs(j.tp.items[first - 1].y - end->y) < 1e-9))
                first--;
            /* A copy holding only the ring, entered from its start point. */
            Toolpath ring = { malloc((size_t)(last - first + 2) * sizeof(Move)), last - first + 2, 0, j.tp.safe_z };
            if (!ring.items) abort();
            memcpy(ring.items, &j.tp.items[first - 1], (size_t)ring.count * sizeof(Move));
            ring.items[0].feature = -1;
            double len = 0, area2 = 0;
            for (int k = 1; k < ring.count; k++) {
                const Move *a = &ring.items[k - 1], *b = &ring.items[k];
                len += hypot(b->x - a->x, b->y - a->y);
                area2 += a->x * b->y - b->x * a->y;
            }
            CHECK_NEAR(len, 2 * (8 + 4), 0.01);
            /* walls on the right: counter-clockwise under climb */
            CHECK_NEAR(area2 / 2, dir == DIR_CLIMB ? 32 : -32, 0.01);
            Pts s = feature_path_points(&ring, 0);
            check_one_radius(&s, &j.walls, NULL, 0);
            pts_free(&s);
            free(ring.items);
        }
    }
    job_free(&j);
}

TEST(pocket_finishing_ring_is_one_radius_from_walls)
{
    check_pocket_finishing_ring(DIR_CLIMB);
    check_pocket_finishing_ring(DIR_CONVENTIONAL);
}

TEST(pocket_rings_cover_the_region)
{
    Config cfg = make_cfg();
    Job j = pocket_job();
    if (job_run(&j, &cfg)) {
        int bad = 0;
        for (double x = 20.025; x < 30; x += 0.05)
            for (double y = 10.025; y < 16; y += 0.05) {
                double best = INFINITY;
                for (int m = 1; m < j.tp.count; m++) {
                    if (!horizontal_feed(&j.tp, m, 0) || fabs(j.tp.items[m].z + 1.0) > 1e-9) continue;
                    const Move *mv = &j.tp.items[m], *pv = &j.tp.items[m - 1];
                    Seg2 g = { pv->x, pv->y, mv->x, mv->y };
                    double d = seg_distance(&g, x, y);
                    if (d < best) best = d;
                }
                if (best <= 1.0 + 1e-9) continue;
                /* A flat end mill cannot reach into the 90-degree corners: what it leaves there is the
                   r x r corner square minus the tool's disc, at most sqrt(2) - 1 = 0.414 thick
                   (measured from the nearest tool centre, beyond the radius). Anything else uncut, or
                   cut worse than the ideal (every tool centre in the 8x4 rectangle [21,29]x[11,15]),
                   is a coverage gap. */
                double ex = x < 21 ? 21 - x : x > 29 ? x - 29 : 0, ey = y < 11 ? 11 - y : y > 15 ? y - 15 : 0;
                bool in_corner_square = ex > 0 && ey > 0;
                double ideal = hypot(ex, ey);
                if (!in_corner_square || best - 1.0 > 0.45 || best > ideal + 1e-6) {
                    if (bad++ == 0) fprintf(stderr, "  (%.3f, %.3f) is %.4f from the path\n", x, y, best);
                }
            }
        CHECK(bad == 0);
    }
    job_free(&j);
}

TEST(depth_passes_step_by_depth_per_pass)
{
    Config cfg = make_cfg();
    Job j = slot_job();
    if (job_run(&j, &cfg)) {
        double want[7] = { -0.5, -1.0, -1.5, -2.0, -2.5, -3.0, -3.3 };
        double got[16];
        int n = 0;
        for (int m = 1; m < j.tp.count; m++) {
            if (!horizontal_feed(&j.tp, m, 0)) continue;
            int k = 0;
            while (k < n && fabs(got[k] - j.tp.items[m].z) > 1e-12) k++;
            if (k == n) { if (n == 16) { CHECK(0); break; } got[n++] = j.tp.items[m].z; }
        }
        CHECK(n == 7);
        for (int k = 0; k < n && k < 7; k++) CHECK_NEAR(got[k], want[k], 1e-12);
    }
    job_free(&j);
}

TEST(fixture_in_the_way_is_collision_error)
{
    Config cfg = make_cfg();
    Job j = slot_job();
    Mesh clamp = box("clamp", 24, 14, -3, 28, 22, 4);
    LIST_PUSH(&j.fixtures, clamp);
    if (job_run(&j, &cfg)) {
        CHECK(j.issues.count == 1);
        if (j.issues.count == 1) {
            const Issue *is = &j.issues.items[0];
            CHECK(is->severity == SEV_ERROR);
            CHECK(strcmp(is->code, "fixture_collision") == 0);
            CHECK_CONTAINS(is->message, "clamp");
            CHECK_CONTAINS(is->message, "contour");
            CHECK(is->has_location);
            /* on the slot path (21..31, 13..14), inside the clamp grown by 1 + 1 */
            CHECK(is->x >= 22 - 1e-6 && is->x <= 30 + 1e-6);
            CHECK(is->y >= 13 - 1e-6 && is->y <= 14 + 1e-6);
        }
        int cutting = 0;
        for (int m = 0; m < j.tp.count; m++) if (j.tp.items[m].feature == 0) cutting++;
        CHECK(cutting > 0);
    }
    job_free(&j);
}

/* Runs the corner trim (path along y = 21 from x = 0 to 9, then x = 9 up to y = 30) with one clamp. */
static int trim_fixture_issues(Mesh clamp, double *x, double *y)
{
    Config cfg = make_cfg();
    Job j = trim_job(0);
    LIST_PUSH(&j.fixtures, clamp);
    int n = -1;
    if (job_run(&j, &cfg)) {
        n = j.issues.count;
        if (n > 0) { *x = j.issues.items[0].x; *y = j.issues.items[0].y; }
    }
    job_free(&j);
    return n;
}

/* The path runs along y = 21 straight through the clamp footprint (x 3..6, y 21..30): it lines up with
   the footprint's lower edge, where the grown footprint has vertices. */
TEST(fixture_on_a_path_through_footprint_vertices_is_collision)
{
    double x = 0, y = 0;
    CHECK(trim_fixture_issues(box("clamp", 3, 21, -3, 6, 30, 4), &x, &y) == 1);
    /* first offending point: where the path gets within r + clearance = 2 of the clamp */
    CHECK_NEAR(y, 21, 1e-6);
    CHECK(x >= 0 && x <= 8 + 1e-6);
}

/* A 3-4-5 chamfer trim: the path runs along y = 0.75 x + 19.25 from (-0.6, 18.8) to (15.4, 30.8), exact on
   the 1e-5 grid. The 6x4 clamp at (4, 24.25), grown by r + clearance = 2, has the tangent points
   (4, 22.25) and (12, 28.25) on that line: the path enters and leaves through those two corners. */
TEST(fixture_crossed_diagonally_through_corners_is_collision)
{
    Config cfg = make_cfg();
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    double p[5][2] = { { 0, 0 }, { 60, 0 }, { 60, 30 }, { 16, 30 }, { 0, 18 } };
    Loop l = { malloc(sizeof p), 5 };
    memcpy(l.xy, p, sizeof p);
    shape_add_walls(&j.target, l, 0, 3);
    loop_free(&l);
    Mesh clamp = box("clamp", 4, 24.25, -3, 10, 28.25, 4);
    LIST_PUSH(&j.fixtures, clamp);
    if (job_run(&j, &cfg)) {
        CHECK(j.issues.count == 1);
        if (j.issues.count == 1) {
            CHECK_NEAR(j.issues.items[0].x, 4, 1e-5);
            CHECK_NEAR(j.issues.items[0].y, 22.25, 1e-5);
        }
    }
    job_free(&j);
}

/* The clamp stays 2.01 from the path (r + clearance = 2): grazing is not entering. */
TEST(fixture_grazed_from_outside_is_fine)
{
    double x = 0, y = 0;
    CHECK(trim_fixture_issues(box("clamp", 3, 23.01, -3, 6, 28, 4), &x, &y) == 0);
}

TEST(fixture_elsewhere_is_fine)
{
    Config cfg = make_cfg();
    Job j = slot_job();
    Mesh clamp = box("clamp", 24, 18, -3, 28, 25, 4);    /* 3 mm from the slot: path stays 2+ mm away */
    LIST_PUSH(&j.fixtures, clamp);
    if (job_run(&j, &cfg)) {
        CHECK(j.issues.count == 0);
        int cutting = 0;
        for (int m = 0; m < j.tp.count; m++) if (j.tp.items[m].feature == 0) cutting++;
        CHECK(cutting > 0);
    }
    job_free(&j);
}

TEST(fixture_without_footprint_is_error)
{
    Config cfg = make_cfg();
    Job j = slot_job();
    Mesh clamp = box("clamp", 24, 18, -3, 28, 25, 4);
    clamp.nt -= 4;                                       /* walls only: projects to nothing */
    LIST_PUSH(&j.fixtures, clamp);
    if (job_run(&j, &cfg)) {
        CHECK(j.issues.count == 1);
        if (j.issues.count == 1) {
            CHECK(j.issues.items[0].severity == SEV_ERROR);
            CHECK(strcmp(j.issues.items[0].code, "fixture_footprint") == 0);
            CHECK_CONTAINS(j.issues.items[0].message, "fixture 'clamp' has no footprint; export it as a closed solid");
        }
    }
    job_free(&j);
}

TEST(order_drills_first_outer_contour_last)
{
    Config cfg = make_cfg();
    Job j = mixed_job();
    if (job_run(&j, &cfg)) {
        /* every contour comes after the holes and the pocket, although the window is nearer */
        FeatureKind want[6] = { FEAT_DRILL, FEAT_DRILL, FEAT_BORE, FEAT_POCKET, FEAT_CONTOUR, FEAT_CONTOUR };
        CHECK(j.f.count == 6);
        for (int i = 0; i < j.f.count && i < 6; i++) CHECK(j.f.items[i].kind == want[i]);
        if (j.f.count == 6) {
            CHECK_NEAR(j.f.items[0].cx, 5, 1e-6);       /* nearest to the origin first */
            CHECK_NEAR(j.f.items[1].cx, 30, 1e-6);
            CHECK(!j.f.items[4].outer);
            CHECK(j.f.items[5].outer);
        }
        /* moves follow the order */
        int last = -1, back = 0;
        for (int m = 0; m < j.tp.count; m++) {
            int f = j.tp.items[m].feature;
            if (f < 0) continue;
            if (f < last) back++;
            last = f;
        }
        CHECK(back == 0);
    }
    job_free(&j);
}

TEST(deeper_feature_is_cut_after_the_one_above)
{
    Config cfg = make_cfg();
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    double hole[1][3] = { { 5, 5, 2 } };
    j.target = shape_plate(60, 30, 3, hole, 1, 64);
    add_rect_hole(&j.target, 20, 10, 30, 16, 2, 3);
    add_circle_hole(&j.target, 25, 13, 2, 0, 2);
    if (job_run(&j, &cfg)) {
        CHECK(j.f.count == 3);
        for (int pass = 0; pass < 2 && j.f.count == 3; pass++) {
            if (pass == 1) {        /* the result does not depend on the input order */
                Feature t = j.f.items[0]; j.f.items[0] = j.f.items[2]; j.f.items[2] = t;
                features_order(&j.f, &cfg);
            }
            CHECK(j.f.items[0].kind == FEAT_DRILL); CHECK_NEAR(j.f.items[0].cx, 5, 1e-6);
            CHECK(j.f.items[1].kind == FEAT_POCKET);
            CHECK(j.f.items[2].kind == FEAT_DRILL); CHECK_NEAR(j.f.items[2].cx, 25, 1e-6);
            CHECK_NEAR(j.f.items[2].z_top, -1, 1e-9);
        }
    }
    job_free(&j);
}

/* Pockets C (20..30) and A (30.5..35) on top, a through slot B (21..29) under C. B is 1.5 from A:
   B's cutter reaches up to 2r + tolerance outside its region, so A must be cut before B. */
TEST(deeper_feature_near_an_upper_one_waits_for_it)
{
    Config cfg = make_cfg();
    Job j;
    memset(&j, 0, sizeof j);
    j.stock = plate();
    j.target = plate();
    add_rect_hole(&j.target, 20, 10, 30, 16, 2, 3);
    add_rect_hole(&j.target, 30.5, 10, 35, 16, 2, 3);
    add_rect_hole(&j.target, 21, 11, 29, 15, 0, 2);
    if (job_run(&j, &cfg)) {
        CHECK(j.f.count == 3);
        int a = -1, b = -1, c = -1;
        for (int i = 0; i < j.f.count; i++) {
            if (j.f.items[i].kind == FEAT_CONTOUR) b = i;
            else if (j.f.items[i].cx > 30) a = i;
            else c = i;
        }
        CHECK(a >= 0 && b >= 0 && c >= 0);
        CHECK(c < b);
        CHECK(a < b);
    }
    job_free(&j);
}

int main(void)
{
    RUN(rapids_only_at_safe_z);
    RUN(safe_z_clears_fixtures);
    RUN(drill_pecks_to_through_depth);
    RUN(bore_uses_ccw_arcs_of_correct_radius);
    RUN(conventional_reverses_bore_direction);
    RUN(slightly_oversize_hole_is_bore_with_tiny_helix);
    RUN(contour_stays_one_radius_from_target);
    RUN(corner_trim_follows_only_the_new_edge);
    RUN(slot_loop_is_counter_clockwise_under_climb);
    RUN(outer_trim_runs_clockwise_under_climb);
    RUN(pocket_finishing_ring_is_one_radius_from_walls);
    RUN(pocket_rings_cover_the_region);
    RUN(depth_passes_step_by_depth_per_pass);
    RUN(fixture_in_the_way_is_collision_error);
    RUN(fixture_on_a_path_through_footprint_vertices_is_collision);
    RUN(fixture_crossed_diagonally_through_corners_is_collision);
    RUN(fixture_grazed_from_outside_is_fine);
    RUN(fixture_elsewhere_is_fine);
    RUN(fixture_without_footprint_is_error);
    RUN(order_drills_first_outer_contour_last);
    RUN(deeper_feature_is_cut_after_the_one_above);
    RUN(deeper_feature_near_an_upper_one_waits_for_it);
    TEST_MAIN_END;
}
