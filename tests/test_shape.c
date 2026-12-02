#include "test.h"
#include "shape.h"
#include "shapes.h"

#include <stdlib.h>
#include <string.h>

#define TEST(name) static void name(void)
#define PI 3.14159265358979323846

/* ---- helpers ---- */

static void add_ring(Shape *s, const double *xy, int n)
{
    Ring r = { malloc((size_t)n * 2 * sizeof(double)), n };
    if (!r.xy) abort();
    memcpy(r.xy, xy, (size_t)n * 2 * sizeof(double));
    LIST_PUSH(s, r);
}

static Shape poly(const double *xy, int n, double dx, double dy)
{
    Shape s = { 0 };
    add_ring(&s, xy, n);
    for (int i = 0; i < n; i++) { s.items[0].xy[2 * i] += dx; s.items[0].xy[2 * i + 1] += dy; }
    return s;
}

static Shape from_loop(Loop l)
{
    Shape s = poly(l.xy, l.n, 0, 0);
    loop_free(&l);
    return s;
}

static Shape rect(double x0, double y0, double x1, double y1) { return from_loop(loop_rect(x0, y0, x1, y1)); }
static Shape disc(double cx, double cy, double d, int segs) { return from_loop(loop_circle(cx, cy, d, segs)); }

static double regular_polygon_area(double d, int segs) { return 0.5 * segs * (d / 2) * (d / 2) * sin(2 * PI / segs); }

/* Section of a 10x10 plate with a 4 mm 64-gon hole at its centre, translated by (dx, dy). */
static Shape region_with_hole(double dx, double dy)
{
    double hole[1][3] = { { 5, 5, 4 } };
    Mesh m = shape_plate(10, 10, 2, hole, 1, 64);
    shape_translate(&m, dx, dy, 0);
    SegList segs;
    mesh_section(&m, 1, &segs);
    Shape s;
    shape_from_segments(&segs, &s);
    seglist_free(&segs);
    mesh_free(&m);
    return s;
}

/* Min and max distance to ref's boundary over every vertex and edge midpoint of s. */
static void boundary_distance_range(const Shape *s, const Shape *ref, double *lo, double *hi)
{
    *lo = INFINITY; *hi = -INFINITY;
    for (int i = 0; i < s->count; i++) {
        const Ring *r = &s->items[i];
        for (int k = 0; k < r->n; k++) {
            int j = (k + 1) % r->n;
            double x = r->xy[2 * k], y = r->xy[2 * k + 1];
            double mx = (x + r->xy[2 * j]) / 2, my = (y + r->xy[2 * j + 1]) / 2;
            double d1 = shape_boundary_distance(ref, x, y), d2 = shape_boundary_distance(ref, mx, my);
            *lo = fmin(*lo, fmin(d1, d2));
            *hi = fmax(*hi, fmax(d1, d2));
        }
    }
}

static int count_holes(const Shape *s)
{
    int n = 0;
    for (int i = 0; i < s->count; i++) n += ring_area(&s->items[i]) < 0;
    return n;
}

/* A closed box mesh with outward-facing triangles. */
static Mesh box_mesh(double x0, double y0, double z0, double x1, double y1, double z1)
{
    Mesh m;
    memset(&m, 0, sizeof m);
    m.nv = 8; m.nt = 12;
    m.v = malloc(8 * sizeof *m.v);
    m.t = malloc(12 * sizeof *m.t);
    if (!m.v || !m.t) abort();
    for (int i = 0; i < 8; i++) {
        m.v[i][0] = (i & 1) ? x1 : x0;
        m.v[i][1] = (i & 2) ? y1 : y0;
        m.v[i][2] = (i & 4) ? z1 : z0;
    }
    static const int t[12][3] = {
        { 0, 2, 1 }, { 1, 2, 3 }, { 4, 5, 6 }, { 5, 7, 6 },   /* bottom, top */
        { 0, 1, 5 }, { 0, 5, 4 }, { 2, 6, 7 }, { 2, 7, 3 },   /* y0, y1 */
        { 0, 4, 6 }, { 0, 6, 2 }, { 1, 3, 7 }, { 1, 7, 5 },   /* x0, x1 */
    };
    memcpy(m.t, t, sizeof t);
    return m;
}

/* ---- tests ---- */

TEST(section_of_plate_wall_gives_four_segments)
{
    Mesh m = shape_plate(10, 10, 2, NULL, 0, 8);
    SegList segs;

    /* At the top edge each wall's two triangles meet the plane in one segment and one point: four segments. */
    mesh_section(&m, 2, &segs);
    CHECK(segs.count == 4);
    double total = 0;
    for (int i = 0; i < segs.count; i++) total += hypot(segs.items[i].bx - segs.items[i].ax, segs.items[i].by - segs.items[i].ay);
    CHECK_NEAR(total, 40, 1e-9);
    seglist_free(&segs);

    /* Mid-height: two collinear segments per wall, covering each of the four sides exactly. */
    mesh_section(&m, 1, &segs);
    CHECK(segs.count == 8);
    double side_len[4] = { 0 };     /* y = 0, x = 10, y = 10, x = 0 */
    for (int i = 0; i < segs.count; i++) {
        Seg2 s = segs.items[i];
        double len = hypot(s.bx - s.ax, s.by - s.ay);
        if (s.ay == 0 && s.by == 0) side_len[0] += len;
        else if (s.ax == 10 && s.bx == 10) side_len[1] += len;
        else if (s.ay == 10 && s.by == 10) side_len[2] += len;
        else if (s.ax == 0 && s.bx == 0) side_len[3] += len;
        else CHECK(!"segment off the plate's sides");
    }
    for (int k = 0; k < 4; k++) CHECK_NEAR(side_len[k], 10, 1e-9);
    seglist_free(&segs);

    /* At the bottom face and above the plate: nothing. */
    mesh_section(&m, 0, &segs);
    CHECK(segs.count == 0);
    seglist_free(&segs);
    mesh_section(&m, 3, &segs);
    CHECK(segs.count == 0);
    seglist_free(&segs);
    mesh_free(&m);
}

TEST(shape_from_segments_plate_with_hole)
{
    Shape s = region_with_hole(0, 0);
    CHECK(s.count == 2);
    if (s.count == 2) {
        CHECK(ring_area(&s.items[0]) > 0);
        CHECK(ring_area(&s.items[1]) < 0);
        CHECK_NEAR(ring_area(&s.items[0]), 100, 1e-6);
    }
    CHECK_NEAR(shape_area(&s), 100 - regular_polygon_area(4, 64), 1e-6);
    CHECK(!shape_contains(&s, 5, 5));
    CHECK(shape_contains(&s, 1, 1));
    shape_free(&s);
}

TEST(shape_from_segments_reports_an_open_chain)
{
    Shape s;
    SegList closed = { 0 }, open = { 0 };
    Seg2 sq[4] = { { 0, 0, 4, 0 }, { 4, 0, 4, 4 }, { 4, 4, 0, 4 }, { 0, 4, 0, 0 } };
    for (int i = 0; i < 4; i++) LIST_PUSH(&closed, sq[i]);
    CHECK(shape_from_segments(&closed, &s));
    CHECK_NEAR(shape_area(&s), 16, 1e-9);
    shape_free(&s);
    for (int i = 0; i < 3; i++) LIST_PUSH(&open, sq[i]);       /* the last side is missing */
    CHECK(!shape_from_segments(&open, &s));
    CHECK_NEAR(shape_area(&s), 16, 1e-9);                       /* closed by a chord */
    shape_free(&s);
    seglist_free(&closed); seglist_free(&open);
}

TEST(shape_from_segments_unordered_and_reversed_segments)
{
    double hole[1][3] = { { 5, 5, 4 } };
    Mesh m = shape_plate(10, 10, 2, hole, 1, 64);
    SegList segs;
    mesh_section(&m, 1, &segs);
    Shape ref;
    shape_from_segments(&segs, &ref);

    unsigned seed = 12345;
    for (int i = segs.count - 1; i > 0; i--) {
        seed = seed * 1103515245u + 12345u;
        int j = (int)((seed >> 8) % (unsigned)(i + 1));
        Seg2 t = segs.items[i]; segs.items[i] = segs.items[j]; segs.items[j] = t;
    }
    for (int i = 0; i < segs.count; i += 2) {
        Seg2 t = segs.items[i];
        segs.items[i] = (Seg2){ t.bx, t.by, t.ax, t.ay };
    }
    Shape s;
    shape_from_segments(&segs, &s);
    CHECK(s.count == 2);
    CHECK_NEAR(shape_area(&s), shape_area(&ref), 1e-9);
    CHECK_NEAR(shape_area(&s), 100 - regular_polygon_area(4, 64), 1e-6);
    shape_free(&s); shape_free(&ref);
    seglist_free(&segs);
    mesh_free(&m);
}

TEST(difference_makes_a_hole)
{
    Shape plate = rect(0, 0, 10, 10), d = disc(5, 5, 4, 64), s;
    shape_difference(&plate, &d, &s);
    CHECK(s.count == 2);
    CHECK(count_holes(&s) == 1);
    CHECK_NEAR(shape_area(&s), 100 - regular_polygon_area(4, 64), 1e-6);
    CHECK(!shape_contains(&s, 5, 5));
    CHECK(shape_contains(&s, 1, 1));
    double c[2];
    shape_centroid(&s, c);
    CHECK_NEAR(c[0], 5, 1e-6); CHECK_NEAR(c[1], 5, 1e-6);
    shape_free(&plate); shape_free(&d); shape_free(&s);
}

TEST(difference_of_differently_tessellated_circles_opens_to_empty)
{
    Shape fine = disc(0, 0, 10, 64), coarse = disc(0, 0, 10, 32), diff, opened;
    shape_difference(&fine, &coarse, &diff);
    CHECK(!shape_is_empty(&diff));
    CHECK(shape_area(&diff) > 0);
    shape_open(&diff, 0.05, &opened);
    CHECK(shape_is_empty(&opened));
    shape_free(&diff); shape_free(&opened);
    shape_difference(&coarse, &fine, &diff);
    CHECK(shape_is_empty(&diff));
    shape_free(&diff);
    shape_free(&fine); shape_free(&coarse);
}

TEST(offset_square_outwards_has_round_corners)
{
    Shape sq = rect(0, 0, 10, 10), s;
    shape_offset(&sq, 1, &s);
    CHECK(s.count == 1);
    CHECK_NEAR(shape_area(&s), 100 + 40 + PI, 0.01);
    CHECK(s.count == 1 && s.items[0].n > 8);     /* rounded corners have many vertices */
    double lo, hi;
    boundary_distance_range(&s, &sq, &lo, &hi);
    CHECK_NEAR(lo, 1.0, 0.003);
    CHECK_NEAR(hi, 1.0, 0.003);
    shape_free(&sq); shape_free(&s);
}

TEST(offset_inwards_and_vanish)
{
    Shape sq = rect(0, 0, 10, 10), s;
    shape_offset(&sq, -2, &s);
    CHECK(s.count == 1);
    CHECK_NEAR(shape_area(&s), 36, 1e-6);
    double lo[2], hi[2];
    shape_bounds(&s, lo, hi);
    CHECK_NEAR(lo[0], 2, 1e-6); CHECK_NEAR(lo[1], 2, 1e-6);
    CHECK_NEAR(hi[0], 8, 1e-6); CHECK_NEAR(hi[1], 8, 1e-6);
    shape_free(&s);
    shape_offset(&sq, -6, &s);
    CHECK(shape_is_empty(&s));
    shape_free(&s);
    shape_free(&sq);
}

TEST(offset_rotated_square_is_accurate)
{
    double a = 17 * PI / 180, c = cos(a), sn = sin(a), xy[8];
    const double sq[8] = { 0, 0, 10, 0, 10, 10, 0, 10 };
    for (int i = 0; i < 4; i++) {
        xy[2 * i] = 3 + sq[2 * i] * c - sq[2 * i + 1] * sn;
        xy[2 * i + 1] = 1 + sq[2 * i] * sn + sq[2 * i + 1] * c;
    }
    Shape r = poly(xy, 4, 0, 0), s;
    shape_offset(&r, 1, &s);
    CHECK(s.count == 1);
    double lo, hi;
    boundary_distance_range(&s, &r, &lo, &hi);
    CHECK_NEAR(lo, 1.0, 0.003);
    CHECK_NEAR(hi, 1.0, 0.003);
    shape_free(&r); shape_free(&s);
}

TEST(offset_concave_corner_stays_at_distance)
{
    const double l[12] = { 0, 0, 10, 0, 10, 4, 4, 4, 4, 10, 0, 10 };
    Shape ls = poly(l, 6, 0, 0), s;
    shape_offset(&ls, 1, &s);
    CHECK(s.count == 1);
    double lo, hi;
    boundary_distance_range(&s, &ls, &lo, &hi);
    CHECK(lo >= 0.997);
    CHECK(hi <= 1.003);
    shape_free(&ls); shape_free(&s);
}

TEST(open_removes_sliver_keeps_block)
{
    Shape block = rect(0, 0, 10, 10), sliver = rect(10, 4.95, 20, 5.05), both, s;
    shape_union(&block, &sliver, &both);
    CHECK_NEAR(shape_area(&both), 101, 1e-6);
    shape_open(&both, 0.1, &s);
    CHECK(s.count == 1);
    CHECK_NEAR(shape_area(&s), 100, 0.02);
    double lo[2], hi[2];
    shape_bounds(&s, lo, hi);
    /* A true opening keeps a bump at the junction: (10 − √(r² − (w/2)²)) + r = 10.0134 here. */
    CHECK(hi[0] <= 10.0134 + 0.003);
    CHECK(!shape_contains(&s, 10.5, 5));
    CHECK_NEAR(lo[0], 0, 1e-6); CHECK_NEAR(hi[1], 10, 1e-6);
    shape_free(&block); shape_free(&sliver); shape_free(&both); shape_free(&s);
}

/* Frame 0..10 with hole 3..7, island 4..6 inside the hole, block 20..30. */
static Shape islands(double dx, double dy)
{
    Shape outer = rect(0 + dx, 0 + dy, 10 + dx, 10 + dy), hole = rect(3 + dx, 3 + dy, 7 + dx, 7 + dy);
    Shape island = rect(4 + dx, 4 + dy, 6 + dx, 6 + dy), block = rect(20 + dx, 0 + dy, 30 + dx, 10 + dy);
    Shape frame, t, s;
    shape_difference(&outer, &hole, &frame);
    shape_union(&frame, &island, &t);
    shape_union(&t, &block, &s);
    shape_free(&outer); shape_free(&hole); shape_free(&island); shape_free(&block);
    shape_free(&frame); shape_free(&t);
    return s;
}

TEST(split_separates_islands_with_their_holes)
{
    Shape s = islands(0, 0);
    CHECK(s.count == 4);
    CHECK_NEAR(shape_area(&s), 84 + 4 + 100, 1e-6);
    ShapeList parts;
    shape_split(&s, &parts);
    CHECK(parts.count == 3);
    int seen = 0;
    for (int i = 0; i < parts.count; i++) {
        Shape *p = &parts.items[i];
        CHECK(ring_area(&p->items[0]) > 0);
        if (shape_contains(p, 1, 1)) {
            seen |= 1;
            CHECK(p->count == 2); CHECK(count_holes(p) == 1);
            CHECK_NEAR(shape_area(p), 84, 1e-6);
        } else if (shape_contains(p, 5, 5)) {
            seen |= 2;
            CHECK(p->count == 1); CHECK_NEAR(shape_area(p), 4, 1e-6);
        } else if (shape_contains(p, 25, 5)) {
            seen |= 4;
            CHECK(p->count == 1); CHECK_NEAR(shape_area(p), 100, 1e-6);
        }
    }
    CHECK(seen == 7);
    shapelist_free(&parts);
    shape_free(&s);
}

TEST(fill_holes_drops_inner_rings)
{
    Shape s = islands(0, 0), f;
    shape_fill_holes(&s, &f);
    CHECK(f.count == 2);
    CHECK(count_holes(&f) == 0);
    CHECK_NEAR(shape_area(&f), 200, 1e-6);
    CHECK(shape_contains(&f, 3.5, 5));
    shape_free(&s); shape_free(&f);
}

TEST(clip_ring_fully_inside_stays_closed)
{
    Shape paths = rect(2, 2, 8, 8), clip = rect(0, 0, 10, 10);
    PolylineList out;
    shape_clip_rings(&paths, &clip, &out);
    CHECK(out.count == 1);
    if (out.count == 1) {
        CHECK(out.items[0].closed);
        CHECK(out.items[0].n == 4);
        CHECK_NEAR(polyline_length(&out.items[0]), 24, 1e-6);
    }
    polylinelist_free(&out);
    shape_free(&paths); shape_free(&clip);
}

/* One open piece from (10, y0) through x = 5 to (10, y1), following the ring, whatever its start vertex. */
static void check_one_piece(const double *ring, double y0, double y1, double dx, double dy)
{
    Shape paths = poly(ring, 4, dx, dy), clip = rect(dx, dy, 10 + dx, 10 + dy);
    PolylineList out;
    shape_clip_rings(&paths, &clip, &out);
    CHECK(out.count == 1);
    if (out.count == 1) {
        Polyline *p = &out.items[0];
        CHECK(!p->closed);
        CHECK(p->n == 4);
        CHECK_NEAR(polyline_length(p), 16, 1e-6);
        CHECK_NEAR(p->xy[0], 10 + dx, 1e-6); CHECK_NEAR(p->xy[1], y0 + dy, 1e-6);
        CHECK_NEAR(p->xy[2 * p->n - 2], 10 + dx, 1e-6); CHECK_NEAR(p->xy[2 * p->n - 1], y1 + dy, 1e-6);
    }
    polylinelist_free(&out);
    shape_free(&paths); shape_free(&clip);
}

TEST(clip_ring_partly_inside_gives_one_open_piece)
{
    const double start_outside[8] = { 15, 2, 15, 8, 5, 8, 5, 2 };
    const double start_inside[8] = { 5, 2, 15, 2, 15, 8, 5, 8 };
    const double start_inside_2[8] = { 5, 8, 5, 2, 15, 2, 15, 8 };
    const double clockwise[8] = { 5, 8, 15, 8, 15, 2, 5, 2 };     /* hole orientation */
    check_one_piece(start_outside, 8, 2, 0, 0);
    check_one_piece(start_inside, 8, 2, 0, 0);
    check_one_piece(start_inside_2, 8, 2, 0, 0);
    check_one_piece(clockwise, 2, 8, 0, 0);
}

TEST(clip_ring_crossing_twice_gives_two_pieces)
{
    Shape paths = rect(-5, 4, 15, 6), clip = rect(0, 0, 10, 10);
    PolylineList out;
    shape_clip_rings(&paths, &clip, &out);
    CHECK(out.count == 2);
    for (int i = 0; i < out.count; i++) {
        CHECK(!out.items[i].closed);
        CHECK_NEAR(polyline_length(&out.items[i]), 10, 1e-6);
    }
    polylinelist_free(&out);
    shape_free(&paths); shape_free(&clip);
}

TEST(fit_circle_on_64_gon)
{
    Shape c = disc(3, -2, 10, 64);
    double cx, cy, r;
    CHECK(ring_fit_circle(&c.items[0], 1e-6, &cx, &cy, &r));
    CHECK_NEAR(cx, 3, 1e-9); CHECK_NEAR(cy, -2, 1e-9); CHECK_NEAR(r, 5, 1e-9);
    shape_free(&c);

    Shape sq = rect(0, 0, 10, 10);
    CHECK(!ring_fit_circle(&sq.items[0], 1, &cx, &cy, &r));
    shape_free(&sq);
    const double sq8[16] = { 0, 0, 5, 0, 10, 0, 10, 5, 10, 10, 5, 10, 0, 10, 0, 5 };
    Shape s8 = poly(sq8, 8, 0, 0);
    CHECK(!ring_fit_circle(&s8.items[0], 0.01, &cx, &cy, &r));
    shape_free(&s8);
}

TEST(negative_coordinates)
{
    const double dx = -30, dy = -15;
    Shape a, b;

    a = region_with_hole(0, 0); b = region_with_hole(dx, dy);
    CHECK(b.count == 2);
    CHECK_NEAR(shape_area(&b), shape_area(&a), 1e-6);
    CHECK(!shape_contains(&b, 5 + dx, 5 + dy));
    shape_free(&a); shape_free(&b);

    Shape plate = rect(dx, dy, 10 + dx, 10 + dy), d = disc(5 + dx, 5 + dy, 4, 64), s;
    shape_difference(&plate, &d, &s);
    CHECK_NEAR(shape_area(&s), 100 - regular_polygon_area(4, 64), 1e-6);
    CHECK(!shape_contains(&s, 5 + dx, 5 + dy));
    shape_free(&d); shape_free(&s);

    Shape fine = disc(dx, dy, 10, 64), coarse = disc(dx, dy, 10, 32), diff;
    shape_difference(&fine, &coarse, &diff);
    shape_open(&diff, 0.05, &s);
    CHECK(shape_is_empty(&s));
    shape_free(&s); shape_free(&diff); shape_free(&fine); shape_free(&coarse);

    double lo, hi;
    shape_offset(&plate, 1, &s);
    CHECK_NEAR(shape_area(&s), 140 + PI, 0.01);
    boundary_distance_range(&s, &plate, &lo, &hi);
    CHECK_NEAR(lo, 1.0, 0.003); CHECK_NEAR(hi, 1.0, 0.003);
    shape_free(&s);
    shape_offset(&plate, -2, &s);
    CHECK_NEAR(shape_area(&s), 36, 1e-6);
    shape_free(&s);

    const double l[12] = { 0, 0, 10, 0, 10, 4, 4, 4, 4, 10, 0, 10 };
    Shape ls = poly(l, 6, dx, dy);
    shape_offset(&ls, 1, &s);
    boundary_distance_range(&s, &ls, &lo, &hi);
    CHECK(lo >= 0.997); CHECK(hi <= 1.003);
    shape_free(&s); shape_free(&ls);

    Shape sliver = rect(10 + dx, 4.95 + dy, 20 + dx, 5.05 + dy), both;
    shape_union(&plate, &sliver, &both);
    shape_open(&both, 0.1, &s);
    CHECK_NEAR(shape_area(&s), 100, 0.02);
    shape_free(&s); shape_free(&both); shape_free(&sliver);

    Shape isl = islands(dx, dy), f;
    ShapeList parts;
    shape_split(&isl, &parts);
    CHECK(parts.count == 3);
    shapelist_free(&parts);
    shape_fill_holes(&isl, &f);
    CHECK_NEAR(shape_area(&f), 200, 1e-6);
    shape_free(&f); shape_free(&isl);

    const double ring[8] = { 5, 2, 15, 2, 15, 8, 5, 8 };
    check_one_piece(ring, 8, 2, dx, dy);

    Shape c = disc(3 + dx, -2 + dy, 10, 64);
    double cx, cy, r;
    CHECK(ring_fit_circle(&c.items[0], 1e-6, &cx, &cy, &r));
    CHECK_NEAR(cx, 3 + dx, 1e-9); CHECK_NEAR(cy, -2 + dy, 1e-9); CHECK_NEAR(r, 5, 1e-9);
    shape_free(&c);

    Mesh m = box_mesh(dx, dy, -5, 5 + dx, 8 + dy, 0);
    shape_from_triangles_xy(&m, &s);
    CHECK(s.count == 1);
    CHECK_NEAR(shape_area(&s), 40, 1e-6);
    shape_free(&s);
    mesh_free(&m);

    shape_free(&plate);
}

TEST(triangles_xy_union)
{
    Mesh m = box_mesh(2, 3, -4, 7, 11, 0);
    Shape s;
    shape_from_triangles_xy(&m, &s);
    CHECK(s.count == 1);
    if (s.count == 1) {
        CHECK(s.items[0].n == 4);
        CHECK(ring_area(&s.items[0]) > 0);
    }
    CHECK_NEAR(shape_area(&s), 40, 1e-6);
    double lo[2], hi[2];
    shape_bounds(&s, lo, hi);
    CHECK_NEAR(lo[0], 2, 1e-6); CHECK_NEAR(lo[1], 3, 1e-6);
    CHECK_NEAR(hi[0], 7, 1e-6); CHECK_NEAR(hi[1], 11, 1e-6);
    shape_free(&s);
    mesh_free(&m);
}

TEST(copy_and_polyline_length)
{
    Shape a = rect(0, 0, 3, 4), b;
    shape_copy(&a, &b);
    shape_free(&a);
    CHECK(b.count == 1);
    CHECK_NEAR(shape_area(&b), 12, 1e-12);
    Polyline open = { b.items[0].xy, b.items[0].n, false }, closed = { b.items[0].xy, b.items[0].n, true };
    CHECK_NEAR(polyline_length(&open), 10, 1e-12);
    CHECK_NEAR(polyline_length(&closed), 14, 1e-12);
    CHECK_NEAR(shape_boundary_distance(&b, 1, 1), 1, 1e-12);
    CHECK_NEAR(shape_boundary_distance(&b, -3, 0), 3, 1e-12);
    shape_free(&b);
    CHECK(shape_is_empty(&b));
}

int main(void)
{
    RUN(section_of_plate_wall_gives_four_segments);
    RUN(shape_from_segments_plate_with_hole);
    RUN(shape_from_segments_reports_an_open_chain);
    RUN(shape_from_segments_unordered_and_reversed_segments);
    RUN(difference_makes_a_hole);
    RUN(difference_of_differently_tessellated_circles_opens_to_empty);
    RUN(offset_square_outwards_has_round_corners);
    RUN(offset_inwards_and_vanish);
    RUN(offset_rotated_square_is_accurate);
    RUN(offset_concave_corner_stays_at_distance);
    RUN(open_removes_sliver_keeps_block);
    RUN(split_separates_islands_with_their_holes);
    RUN(fill_holes_drops_inner_rings);
    RUN(clip_ring_fully_inside_stays_closed);
    RUN(clip_ring_partly_inside_gives_one_open_piece);
    RUN(clip_ring_crossing_twice_gives_two_pieces);
    RUN(fit_circle_on_64_gon);
    RUN(negative_coordinates);
    RUN(triangles_xy_union);
    RUN(copy_and_polyline_length);
    TEST_MAIN_END;
}
