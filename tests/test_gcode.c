#include "test.h"
#include "gcode.h"

#include <stdlib.h>

#define TEST(name) static void name(void)

static Config make_cfg(void)
{
    Config c;
    memset(&c, 0, sizeof c);
    c.tool_diameter = 2.0;
    c.flute_length = 8.0;
    c.spindle_rpm = 18000;
    c.feed_xy = 300; c.feed_z = 100; c.rapid_rate = 1500;
    c.z_zero = ZERO_STOCK_TOP;
    return c;
}

static void add(Toolpath *tp, MoveKind k, double x, double y, double z, double i, double j,
                double feed, int feature)
{
    Move m = { k, x, y, z, i, j, feed, feature };
    LIST_PUSH(tp, m);
}

static void rapid(Toolpath *tp, double x, double y, double z) { add(tp, MOVE_RAPID, x, y, z, 0, 0, 0, -1); }
static void feed(Toolpath *tp, double x, double y, double z, double f, int ft) { add(tp, MOVE_FEED, x, y, z, 0, 0, f, ft); }

/* A job touching every move kind: travel, plunge, lines, a half-circle helix pair of tiny radius
   (a 0.025 mm bore), a larger helix, and a rapid that changes XY and Z at once. */
static Toolpath sample_path(void)
{
    Toolpath tp = { 0 };
    tp.safe_z = 5;
    rapid(&tp, 0, 0, 5);
    rapid(&tp, 10, 10, 5);
    feed(&tp, 10, 10, -0.5, 100, 0);
    feed(&tp, 40.1234, 10, -0.5, 300, 0);
    feed(&tp, 40.1234, 25.6789, -0.5, 300, 0);
    rapid(&tp, 40.1234, 25.6789, 5);
    rapid(&tp, 20, 20, 5);
    /* tiny bore: centre (20, 20), radius 0.025, two CCW half circles descending 0.25 each */
    rapid(&tp, 20.025, 20, 1);
    add(&tp, MOVE_ARC_CCW, 19.975, 20, 0.75, -0.025, 0, 100, 1);
    add(&tp, MOVE_ARC_CCW, 20.025, 20, 0.5, 0.025, 0, 100, 1);
    /* bore of radius 3.3337 */
    rapid(&tp, 33.3337, 15, 5);
    add(&tp, MOVE_ARC_CW, 26.6663, 15, 4.9, -3.3337, 0, 100, 2);
    add(&tp, MOVE_ARC_CW, 33.3337, 15, 4.8, 3.3337, 0, 100, 2);
    add(&tp, MOVE_ARC_CCW, 30, 18.3337, 4.7, -3.3337, 0, 100, 2);
    rapid(&tp, 5, 5, 0.2);          /* XY and Z change at once, Z going down */
    rapid(&tp, 50, 50, 5);          /* Z going up */
    rapid(&tp, 0, 0, 5);
    return tp;
}

static char *write_text(const Toolpath *tp, const Config *cfg, const FeatureList *fl)
{
    StrBuf sb = { 0 };
    gcode_write(tp, fl, cfg, &sb);
    if (!sb.data) sb_printf(&sb, "%s", "");
    return sb.data;
}

static const char *first_code_line(const char *text)
{
    const char *p = text;
    while (*p) {
        if (*p != '(' && *p != '\n') return p;
        while (*p && *p != '\n') p++;
        if (*p) p++;
    }
    return p;
}

static FeatureList sample_features(void)
{
    FeatureList fl = { 0 };
    Feature f;
    memset(&f, 0, sizeof f);
    f.kind = FEAT_DRILL; f.cx = 10; f.cy = 10;
    LIST_PUSH(&fl, f);
    f.kind = FEAT_BORE; f.cx = 20; f.cy = 20;
    LIST_PUSH(&fl, f);
    f.kind = FEAT_BORE; f.cx = 30; f.cy = 15;
    LIST_PUSH(&fl, f);
    return fl;
}

TEST(program_frame)
{
    Config cfg = make_cfg();
    Toolpath tp = sample_path();
    FeatureList fl = sample_features();
    char *t = write_text(&tp, &cfg, &fl);
    CHECK(strncmp(first_code_line(t), "G21 G90 G17 G94\nG0 Z5.000\nM3 S18000\n", 36) == 0);
    size_t n = strlen(t);
    CHECK(n > 6 && strcmp(t + n - 6, "M5\nM2\n") == 0);
    CHECK(strstr(t, "G0 Z5.000\nM5\nM2\n") != NULL);
    CHECK_CONTAINS(t, "M3 S18000");
    free(t); free(tp.items); free(fl.items);
}

TEST(header_states_zero)
{
    Config cfg = make_cfg();
    Toolpath tp = sample_path();
    cfg.offset_x = 1.5; cfg.offset_y = -2;
    char *t = write_text(&tp, &cfg, NULL);
    CHECK_CONTAINS(t, "(Zero: X0 Y0 = model origin + offset [1.5, -2]; Z0 = stock top)");
    CHECK_CONTAINS(t, "(Tool: diameter 2");
    CHECK_CONTAINS(t, "Feed XY 300");
    free(t);
    cfg.z_zero = ZERO_STOCK_BOTTOM;
    t = write_text(&tp, &cfg, NULL);
    CHECK_CONTAINS(t, "Z0 = stock bottom)");
    free(t);
    cfg.z_zero = ZERO_MODEL;
    t = write_text(&tp, &cfg, NULL);
    CHECK_CONTAINS(t, "Z0 = model origin)");
    free(t); free(tp.items);
}

TEST(unchanged_words_and_feed_are_omitted)
{
    Config cfg = make_cfg();
    Toolpath tp = { 0 };
    tp.safe_z = 5;
    rapid(&tp, 0, 0, 5);
    feed(&tp, 10, 0, 5, 300, 0);
    feed(&tp, 10, 4, 5, 300, 0);
    feed(&tp, 10, 4.0004, 5, 300, 0);      /* rounds to the same point: no line */
    feed(&tp, 12, 4, 3, 100, 0);
    char *t = write_text(&tp, &cfg, NULL);
    CHECK_CONTAINS(t, "\nG0 X0.000 Y0.000\n");
    CHECK_CONTAINS(t, "\nG1 X10.000 F300\n");
    CHECK_CONTAINS(t, "\nG1 Y4.000\n");
    CHECK_CONTAINS(t, "\nG1 X12.000 Z3.000 F100\n");
    CHECK(strstr(t, "Y4.000\nG1 Y4.000") == NULL && strstr(t, "Y4.000\nG1 F") == NULL);
    free(t); free(tp.items);
}

TEST(rapids_retract_before_moving_sideways)
{
    Config cfg = make_cfg();
    Toolpath tp = { 0 };
    tp.safe_z = 5;
    rapid(&tp, 0, 0, 5);
    rapid(&tp, 5, 5, 0.2);      /* down: XY first */
    rapid(&tp, 50, 50, 5);      /* up: Z first */
    char *t = write_text(&tp, &cfg, NULL);
    CHECK_CONTAINS(t, "\nG0 X5.000 Y5.000\nG0 Z0.200\nG0 Z5.000\nG0 X50.000 Y50.000\n");
    /* No X or Y word before the first Z retract. */
    const char *code = first_code_line(t);
    const char *z = strstr(code, "G0 Z5.000");
    CHECK(z != NULL);
    for (const char *p = code; z && p < z; p++) CHECK(*p != 'X' && *p != 'Y');
    free(t); free(tp.items);
}

TEST(helix_emits_g3_with_ij_and_z)
{
    Config cfg = make_cfg();
    Toolpath tp = sample_path();
    char *t = write_text(&tp, &cfg, NULL);
    CHECK_CONTAINS(t, "G3 X19.975 Y20.000 Z0.750 I-0.025 J0.000 F100\n");
    CHECK_CONTAINS(t, "G3 X20.025 Y20.000 Z0.500 I0.025 J0.000\n");
    CHECK_CONTAINS(t, "G2 X26.666 Y15.000 Z4.900 I-3.334 J0.000\n");
    free(t); free(tp.items);
}

TEST(feature_comments_precede_features)
{
    Config cfg = make_cfg();
    Toolpath tp = sample_path();
    FeatureList fl = sample_features();
    char *t = write_text(&tp, &cfg, &fl);
    CHECK_CONTAINS(t, "(feature 0: drill at 10.000 10.000)");
    CHECK_CONTAINS(t, "(feature 1: bore at 20.000 20.000)");
    const char *c = strstr(t, "(feature 1:");
    const char *m = strstr(t, "G3 X19.975");
    CHECK(c && m && c < m);
    free(t); free(tp.items); free(fl.items);
}

TEST(no_unsupported_codes)
{
    Config cfg = make_cfg();
    Toolpath tp = sample_path();
    FeatureList fl = sample_features();
    char *t = write_text(&tp, &cfg, &fl);
    int depth = 0;
    for (const char *p = t; *p; p++) {
        if (*p == '(') depth++;
        else if (*p == ')') depth--;
        else if (depth == 0) {
            CHECK(*p != 'T' && *p != 'N' && *p != 'H');
            if (*p == 'M') CHECK(p[1] == '3' || p[1] == '5' || p[1] == '2');
            if (*p == 'G') CHECK(strchr("0123", p[1]) != NULL || strncmp(p, "G21", 3) == 0 ||
                                 strncmp(p, "G90", 3) == 0 || strncmp(p, "G17", 3) == 0 ||
                                 strncmp(p, "G94", 3) == 0);
        }
    }
    CHECK(depth == 0);
    free(t); free(tp.items); free(fl.items);
}

static double dist2(double ax, double ay, double bx, double by) { return hypot(ax - bx, ay - by); }

TEST(round_trip_end_points)
{
    Config cfg = make_cfg();
    Toolpath tp = sample_path();
    char *t = write_text(&tp, &cfg, NULL);
    SegmentList sl = { 0 };
    Error err;
    CHECK(gcode_parse(t, cfg.rapid_rate, &sl, &err));
    double lx = 0, ly = 0, lz = tp.safe_z;
    int idx = 0, found = 0, expected = 0;
    for (int m = 0; m < tp.count; m++) {
        const Move *mv = &tp.items[m];
        double d = sqrt((mv->x - lx) * (mv->x - lx) + (mv->y - ly) * (mv->y - ly) + (mv->z - lz) * (mv->z - lz));
        if (d >= 0.002) {
            expected++;
            int k = idx;
            while (k < sl.count && !(fabs(sl.items[k].x1 - mv->x) <= 0.002 && fabs(sl.items[k].y1 - mv->y) <= 0.002 &&
                                     fabs(sl.items[k].z1 - mv->z) <= 0.002)) k++;
            if (k < sl.count) {
                found++;
                if (mv->kind == MOVE_ARC_CW || mv->kind == MOVE_ARC_CCW) {
                    /* End point lies on the circle defined by start + I/J. */
                    double cx = lx + mv->i, cy = ly + mv->j;
                    double r = hypot(mv->i, mv->j);
                    CHECK(fabs(dist2(sl.items[k].x1, sl.items[k].y1, cx, cy) - r) <= 0.002);
                    CHECK(fabs(dist2(sl.items[k].x0, sl.items[k].y0, cx, cy) - r) <= 0.002 || k > idx);
                    CHECK(sl.items[k].cutting);
                }
                idx = k + 1;
            }
        }
        lx = mv->x; ly = mv->y; lz = mv->z;
    }
    CHECK(expected > 10);
    CHECK(found == expected);
    segments_free(&sl);
    free(t); free(tp.items);
}

TEST(tiny_arc_is_not_rejected_or_mangled)
{
    SegmentList sl = { 0 };
    Error err;
    const char *g = "G21 G90 G17 G94\nG0 Z5\nG0 X20.025 Y20\nG1 Z1 F100\n"
                    "G3 X19.975 Y20 Z0.75 I-0.025 J0\nG3 X20.025 Y20 Z0.5 I0.025 J0\n";
    CHECK(gcode_parse(g, 1500, &sl, &err));
    CHECK(sl.count >= 4);
    for (int k = 0; k < sl.count; k++) {
        if (sl.items[k].line < 5) continue;
        CHECK_NEAR(dist2(sl.items[k].x1, sl.items[k].y1, 20, 20), 0.025, 1e-9);
    }
    CHECK_NEAR(sl.items[sl.count - 1].x1, 20.025, 1e-9);
    CHECK_NEAR(sl.items[sl.count - 1].z1, 0.5, 1e-9);
    segments_free(&sl);
}

TEST(arc_chords_stay_within_tolerance)
{
    SegmentList sl = { 0 };
    Error err;
    /* Clockwise half circle of radius 5 about (5, 0), descending 1 mm. */
    const char *g = "G90\nG0 X0 Y0 Z0\nG2 X10 Y0 Z-1 I5 J0 F300\n";
    CHECK(gcode_parse(g, 1500, &sl, &err));
    CHECK(sl.count > 10);
    double prev_z = 0;
    for (int k = 0; k < sl.count; k++) {
        const Segment *s = &sl.items[k];
        CHECK_NEAR(dist2(s->x1, s->y1, 5, 0), 5, 1e-9);
        double mx = (s->x0 + s->x1) / 2, my = (s->y0 + s->y1) / 2;
        CHECK(5 - dist2(mx, my, 5, 0) <= 0.01 + 1e-9);
        CHECK(s->y1 >= -1e-9);                       /* clockwise from the left goes over the top */
        CHECK(s->z1 <= prev_z + 1e-12);
        prev_z = s->z1;
    }
    CHECK_NEAR(sl.items[sl.count - 1].x1, 10, 1e-9);
    CHECK_NEAR(sl.items[sl.count - 1].z1, -1, 1e-9);
    segments_free(&sl);
}

/* With a spindle delay the program dwells right after M3, and everything after it is that much later. */
TEST(spindle_delay_is_a_dwell_after_m3)
{
    const char *moves = "G0 Z5\nM3 S10000\n%sG0 X10\nG1 X20 F300\nM5\nM2\n";
    char with[256], without[256];
    snprintf(with, sizeof with, moves, "G4 P2.5\n");
    snprintf(without, sizeof without, moves, "");
    SegmentList a = { 0 }, b = { 0 };
    Error err = { { 0 } };
    CHECK(gcode_parse(with, 1500, &a, &err));
    CHECK(gcode_parse(without, 1500, &b, &err));
    CHECK(a.count == b.count && a.count == 2);
    if (a.count == 2 && b.count == 2) {
        CHECK_NEAR(a.items[0].t_end - b.items[0].t_end, 2.5, 1e-9);
        CHECK_NEAR(a.items[1].t_end - b.items[1].t_end, 2.5, 1e-9);
    }
    segments_free(&a); segments_free(&b);
    const char *bad[] = { "G0 Z5\nG4\n", "G0 Z5\nG1 X5 P2 F100\n", "G0 Z5\nG4 P-1\n", "G0 Z5\nG4 P1 X5\n" };
    for (size_t i = 0; i < sizeof bad / sizeof *bad; i++) CHECK(!gcode_parse(bad[i], 1500, &a, &err));

    Config cfg = make_cfg();
    Toolpath tp = { 0 };
    FeatureList none = { 0 };
    tp.safe_z = 5;
    StrBuf out = { 0 };
    cfg.spindle_delay = 3;
    gcode_write(&tp, &none, &cfg, &out);
    CHECK_CONTAINS(out.data, "M3 S18000\nG4 P3\n");
    sb_free(&out);
    memset(&out, 0, sizeof out);
    cfg.spindle_delay = 0;
    gcode_write(&tp, &none, &cfg, &out);
    CHECK(strstr(out.data, "G4") == NULL);
    sb_free(&out);
}

TEST(durations_use_feed_and_rapid_rate)
{
    SegmentList sl = { 0 };
    Error err;
    const char *g = "G0 Z5\nG0 X150\nG1 X180 F300\n";
    CHECK(gcode_parse(g, 1500, &sl, &err));
    CHECK(sl.count == 2);
    CHECK_NEAR(sl.items[0].t_end, 6.0, 1e-9);
    CHECK(!sl.items[0].cutting);
    CHECK_NEAR(sl.items[1].t_end, 12.0, 1e-9);
    CHECK(sl.items[1].cutting);
    segments_free(&sl);
}

TEST(segments_carry_line_numbers)
{
    SegmentList sl = { 0 };
    Error err;
    const char *g = "(header)\nG21 G90 G17 G94\n\nG0 Z5 (retract)\nM3 S18000\nG0 X10\n\n  G1 X20 F300\r\nX30 Y5\nM5\nM2\n";
    CHECK(gcode_parse(g, 1500, &sl, &err));
    CHECK(sl.count == 3);
    CHECK(sl.items[0].line == 6);
    CHECK(sl.items[1].line == 8);
    CHECK(sl.items[2].line == 9);          /* modal G1 */
    CHECK(sl.items[2].cutting);
    CHECK_NEAR(sl.items[2].x0, 20, 1e-12);
    CHECK_NEAR(sl.items[0].z0, 5, 1e-12);
    segments_free(&sl);
}

TEST(unknown_word_is_error_with_line)
{
    const char *bad[] = {
        "G21\n\nG0 X1\nG1 X2 T3 F300\n",
        "G21\nG0 X1\nM6\n",
        "G21\nG81 X1 Z-1\n",
        "G91\n",
        "G0 X1\nG1 X\n",
        "G0 X1\nG1 X5\n",                       /* no feed set */
    };
    const int lines[] = { 4, 3, 2, 1, 2, 2 };
    for (int k = 0; k < 6; k++) {
        SegmentList sl = { 0 };
        Error err = { "" };
        char want[32];
        CHECK(!gcode_parse(bad[k], 1500, &sl, &err));
        snprintf(want, sizeof want, "line %d", lines[k]);
        CHECK_CONTAINS(err.msg, want);
        CHECK(sl.count == 0);
        segments_free(&sl);
    }
}

int main(void)
{
    RUN(program_frame);
    RUN(header_states_zero);
    RUN(unchanged_words_and_feed_are_omitted);
    RUN(rapids_retract_before_moving_sideways);
    RUN(helix_emits_g3_with_ij_and_z);
    RUN(feature_comments_precede_features);
    RUN(no_unsupported_codes);
    RUN(round_trip_end_points);
    RUN(tiny_arc_is_not_rejected_or_mangled);
    RUN(arc_chords_stay_within_tolerance);
    RUN(spindle_delay_is_a_dwell_after_m3);
    RUN(durations_use_feed_and_rapid_rate);
    RUN(segments_carry_line_numbers);
    RUN(unknown_word_is_error_with_line);
    TEST_MAIN_END;
}
