#include "test.h"
#include "pipeline_helper.h"
#include "cli.h"
#include "job.h"
#include "simulate.h"
#include "stl.h"

#include <miniz.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <sys/stat.h>
#include "tmpdir.h"

#define TEST(name) static void name(void)

static int viewer_calls = 0;
static int stub_viewer(const Job *job, const char *shot, double at)
{
    (void)job; (void)shot; (void)at;
    viewer_calls++;
    return 0;
}

typedef struct { char dir[TEST_DIR_MAX]; char conf[TEST_DIR_MAX + 16]; char nc[TEST_DIR_MAX + 16]; } Dir;

/* Writes the mesh closed (job_run checks the target against its projected faces); frees it. */
static void write_stl(Dir *d, const char *name, Mesh m)
{
    shape_add_caps(&m);
    char p[512];
    snprintf(p, sizeof p, "%s/%s.stl", d->dir, name);
    Error e = { { 0 } };
    CHECK(stl_write(p, &m, &e));
    mesh_free(&m);
}

/* A 3MF file of closed bodies, one object and build item each, named after the meshes; frees them. */
static void write_3mf(Dir *d, const char *name, Mesh *bodies, int n)
{
    StrBuf x = { 0 };
    sb_printf(&x, "<?xml version=\"1.0\"?>\n<model unit=\"millimeter\"><resources>\n");
    for (int b = 0; b < n; b++) {
        shape_add_caps(&bodies[b]);
        sb_printf(&x, "<object id=\"%d\" name=\"%s\"><mesh><vertices>\n", b + 1, bodies[b].name);
        for (int i = 0; i < bodies[b].nv; i++)
            sb_printf(&x, "<vertex x=\"%.9g\" y=\"%.9g\" z=\"%.9g\"/>\n", bodies[b].v[i][0], bodies[b].v[i][1],
                      bodies[b].v[i][2]);
        sb_printf(&x, "</vertices><triangles>\n");
        for (int i = 0; i < bodies[b].nt; i++)
            sb_printf(&x, "<triangle v1=\"%d\" v2=\"%d\" v3=\"%d\"/>\n", bodies[b].t[i][0], bodies[b].t[i][1],
                      bodies[b].t[i][2]);
        sb_printf(&x, "</triangles></mesh></object>\n");
    }
    sb_printf(&x, "</resources><build>");
    for (int b = 0; b < n; b++) sb_printf(&x, "<item objectid=\"%d\"/>", b + 1);
    sb_printf(&x, "</build></model>\n");
    char p[512];
    snprintf(p, sizeof p, "%s/%s", d->dir, name);
    CHECK(mz_zip_add_mem_to_archive_file_in_place(p, "3D/3dmodel.model", x.data, x.len, NULL, 0, MZ_DEFAULT_COMPRESSION));
    sb_free(&x);
    for (int b = 0; b < n; b++) mesh_free(&bodies[b]);
}

static void write_conf(Dir *d, const char *text)
{
    FILE *f = fopen(d->conf, "w");
    if (!f) { perror("fopen"); exit(2); }
    fputs(text, f);
    fclose(f);
}

/* A closed plate from x0 to x1, y 0 to w, z z0 to z1, with optional round holes {x, y, d}. */
static Mesh named_plate(const char *name, double x0, double x1, double w, double z0, double z1,
                        const double (*holes)[3], int nholes)
{
    double rel[4][3];
    for (int i = 0; i < nholes; i++) { rel[i][0] = holes[i][0] - x0; rel[i][1] = holes[i][1]; rel[i][2] = holes[i][2]; }
    Mesh m = shape_plate(x1 - x0, w, z1 - z0, rel, nholes, 64);
    shape_translate(&m, x0, 0, z0);
    snprintf(m.name, sizeof m.name, "%s", name);
    return m;
}

static char made_dirs[128][TEST_DIR_MAX];
static int made_count = 0;

/* Remembers a temporary directory for cleanup_dirs. */
static void remember_dir(const char *dir)
{
    if (made_count >= (int)(sizeof made_dirs / sizeof made_dirs[0])) {
        fprintf(stderr, "too many test directories\n");
        exit(2);
    }
    snprintf(made_dirs[made_count++], sizeof made_dirs[0], "%s", dir);
}

/* Removes every temporary directory make_dir created (they hold plain files only). */
static void cleanup_dirs(void)
{
    for (int i = 0; i < made_count; i++) {
        DIR *dp = opendir(made_dirs[i]);
        if (!dp) continue;
        struct dirent *e;
        char p[800];
        while ((e = readdir(dp))) {
            if (strcmp(e->d_name, ".") == 0 || strcmp(e->d_name, "..") == 0) continue;
            int len = snprintf(p, sizeof p, "%s/%s", made_dirs[i], e->d_name);
            if (len > 0 && (size_t)len < sizeof p) unlink(p);
        }
        closedir(dp);
        rmdir(made_dirs[i]);
    }
    made_count = 0;
}

static Dir make_dir(const char *extra_models, const char *tool)
{
    Dir d;
    test_tmpdir(d.dir, "gcoder_cli");
    remember_dir(d.dir);
    snprintf(d.conf, sizeof d.conf, "%s/conf.yml", d.dir);
    snprintf(d.nc, sizeof d.nc, "%s/conf.nc", d.dir);
    FILE *f = fopen(d.conf, "w");
    if (!f) { perror("fopen"); exit(2); }
    fprintf(f, "models: {stock: stock.stl, target: target.stl%s}\ntool: {diameter: %s}\n", extra_models, tool);
    fclose(f);
    return d;
}

typedef struct { int code; char *out, *err; } Result;

/* Reads everything written to f (opened "w+b") into a NUL-terminated string and closes f. */
static char *slurp(FILE *f)
{
    long n = ftell(f);
    if (n < 0) n = 0;
    char *s = malloc((size_t)n + 1);
    if (!s) abort();
    rewind(f);
    size_t got = fread(s, 1, (size_t)n, f);
    s[got] = '\0';
    fclose(f);
    return s;
}

static Result run(char **argv, int argc)
{
    Result r = { 0, NULL, NULL };
    static char dir[TEST_DIR_MAX];           /* holds the two capture files, reused by every run */
    if (!dir[0]) {
        test_tmpdir(dir, "gcoder_cli_out");
        remember_dir(dir);
    }
    char po[TEST_DIR_MAX + 16], pe[TEST_DIR_MAX + 16];
    snprintf(po, sizeof po, "%s/out.txt", dir);
    snprintf(pe, sizeof pe, "%s/err.txt", dir);
    FILE *out = fopen(po, "w+b"), *errf = fopen(pe, "w+b");
    if (!out || !errf) { perror("capture"); exit(2); }
    r.code = cli_main(argc, argv, out, errf, stub_viewer);
    r.out = slurp(out);
    r.err = slurp(errf);
    return r;
}

static void result_free(Result *r) { free(r->out); free(r->err); }
static bool exists(const char *p) { return access(p, F_OK) == 0; }

TEST(writes_gcode_and_summary)
{
    Dir d = make_dir("", "2");
    double holes[1][3] = { { 30, 15, 2 } };
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", shape_plate(60, 30, 3, holes, 1, 64));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK(exists(d.nc));
    FILE *f = fopen(d.nc, "r");
    CHECK(f != NULL);
    if (f) {
        CHECK(fgetc(f) == '(');
        fseek(f, -3, SEEK_END);
        char tail[4] = { 0 };
        CHECK(fread(tail, 1, 3, f) == 3);
        CHECK(strcmp(tail, "M2\n") == 0);
        fclose(f);
    }
    char tmp[400];
    snprintf(tmp, sizeof tmp, "%s.tmp", d.nc);
    CHECK(!exists(tmp));
    CHECK_CONTAINS(r.out, "drill");
    CHECK_CONTAINS(r.out, "Estimated time: 0:");
    CHECK_CONTAINS(r.out, "X ");
    CHECK_CONTAINS(r.out, "Wrote");
    result_free(&r);
}

/* The whole job on a target with a ramp: a slope in the summary, and moves in Y and Z together. */
TEST(ramp_is_written_as_a_slope)
{
    Dir d = make_dir("", "2");
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", shape_ramp_plate(60, 30, 3, 0, 60, 12, 1));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "slope");
    CHECK_CONTAINS(r.out, "Wrote");
    CHECK(strstr(r.out, "warning") == NULL && strstr(r.err, "warning") == NULL);
    FILE *f = fopen(d.nc, "r");
    CHECK(f != NULL);
    bool both = false;
    char line[256];
    while (f && fgets(line, sizeof line, f))
        if (strncmp(line, "G1", 2) == 0 && strchr(line, 'Y') && strchr(line, 'Z')) both = true;
    if (f) fclose(f);
    CHECK(both);
    result_free(&r);
}

/* A job that fails still shows the warnings gathered before the failure: here the one that explains it. */
TEST(warnings_are_shown_when_the_job_fails)
{
    Dir d = make_dir(", units: m", "2");
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", plate());
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "too large to verify");
    CHECK_CONTAINS(r.out, "check models.units");
    result_free(&r);
}

TEST(at_needs_a_real_time)
{
    Dir d = make_dir("", "2");
    const char *bad[] = { "nan", "inf", "", "-1", "1x" };
    for (size_t i = 0; i < sizeof bad / sizeof *bad; i++) {
        char *argv[] = { "gcoder", d.conf, "--screenshot", "x.png", "--at", (char *)bad[i] };
        Result r = run(argv, 6);
        CHECK(r.code == 1);
        CHECK_CONTAINS(r.err, "--at needs a time in seconds");
        result_free(&r);
    }
}

TEST(nothing_to_cut)
{
    Dir d = make_dir("", "2");
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", plate());
    FILE *stale = fopen(d.nc, "w");
    fputs("(stale)\n", stale);
    fclose(stale);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK(!exists(d.nc));
    CHECK_CONTAINS(r.out, "Nothing to cut: target matches stock.");
    result_free(&r);
}

TEST(config_error_goes_to_stderr)
{
    Dir d = make_dir("", "2");
    FILE *f = fopen(d.conf, "w");
    fputs("models: {stock: a.stl}\nbogus: 1\n", f);
    fclose(f);
    viewer_calls = 0;
    char *argv[] = { "gcoder", d.conf, "--view" };
    Result r = run(argv, 3);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "error: ");
    CHECK(!exists(d.nc));
    CHECK(viewer_calls == 0);
    result_free(&r);
}

TEST(tool_too_large_is_error_without_file)
{
    Dir d = make_dir("", "5");
    double holes[1][3] = { { 30, 15, 2 } };
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", shape_plate(60, 30, 3, holes, 1, 64));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "error: ");
    CHECK(!exists(d.nc));
    result_free(&r);
}

TEST(fixture_collision_rejects_and_removes_stale_output)
{
    Dir d = make_dir(", fixtures: [clamp.stl]", "2");
    Mesh target = plate();
    add_rect_hole(&target, 20, 10, 40, 20, 0, 3);
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", target);
    write_stl(&d, "clamp", box("clamp", 28, 12, -1, 32, 18, 6));
    FILE *f = fopen(d.nc, "w");
    fputs("(stale)\n", f);
    fclose(f);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK(!exists(d.nc));
    CHECK_CONTAINS(r.out, "error: ");
    CHECK_CONTAINS(r.out, "clamp");
    CHECK(strstr(r.out, "Wrote") == NULL);
    const char *w = strstr(r.out, "warning: "), *e = strstr(r.out, "error: ");
    CHECK(w != NULL && e != NULL && w < e);   /* warnings first, errors last */
    result_free(&r);
}

TEST(warnings_do_not_reject)
{
    Dir d = make_dir("", "2");
    Mesh target = plate();
    add_rect_hole(&target, 20, 10, 40, 20, 0, 3);
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", target);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK(exists(d.nc));
    CHECK_CONTAINS(r.out, "loose piece");
    CHECK_CONTAINS(r.out, "warning");
    result_free(&r);
}

TEST(summary_prints_xyz_extent)
{
    Dir d = make_dir("", "2");
    double holes[1][3] = { { 30, 15, 4 } };
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", shape_plate(60, 30, 3, holes, 1, 64));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "Extent:");
    CHECK_CONTAINS(r.out, "mm");
    result_free(&r);
}

TEST(inspect_prints_fusion_names)
{
    char *argv[] = { "gcoder", "inspect", TEST_DATA_DIR "/fusion_naming.3mf" };
    Result r = run(argv, 3);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "grezzo");
    CHECK_CONTAINS(r.out, "final");
    CHECK_CONTAINS(r.out, "ingombro");
    CHECK_CONTAINS(r.out, " mm");
    result_free(&r);
}

TEST(help_and_usage)
{
    char *argv[] = { "gcoder", "--help" };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "usage");
    result_free(&r);
    /* help wins in any position and next to any other argument; nothing else runs */
    char *argv3[] = { "gcoder", "missing.yml", "--view", "--help" };
    r = run(argv3, 4);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "usage");
    CHECK(r.err[0] == '\0');
    result_free(&r);
    char *argv4[] = { "gcoder", "inspect", "-h" };
    r = run(argv4, 3);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "usage");
    CHECK(r.err[0] == '\0');
    result_free(&r);
    char *argv2[] = { "gcoder" };
    r = run(argv2, 1);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "usage");
    result_free(&r);
}

TEST(view_flag_calls_viewer_also_when_rejected)
{
    Dir d = make_dir(", fixtures: [clamp.stl]", "2");
    Mesh target = plate();
    add_rect_hole(&target, 20, 10, 40, 20, 0, 3);
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", target);
    write_stl(&d, "clamp", box("clamp", 28, 12, -1, 32, 18, 6));
    viewer_calls = 0;
    char *argv[] = { "gcoder", d.conf, "--view" };
    Result r = run(argv, 3);
    CHECK(r.code == 1);
    CHECK(viewer_calls == 1);
    result_free(&r);

    Dir d2 = make_dir("", "2");
    double holes[1][3] = { { 30, 15, 4 } };
    write_stl(&d2, "stock", plate());
    write_stl(&d2, "target", shape_plate(60, 30, 3, holes, 1, 64));
    char *argv2[] = { "gcoder", d2.conf, "--screenshot", "/tmp/x.png", "--at", "1.5" };
    r = run(argv2, 6);
    CHECK(r.code == 0);
    CHECK(viewer_calls == 2);
    result_free(&r);
}

TEST(huge_stock_is_refused_before_allocating)
{
    Dir d = make_dir("", "1");
    write_stl(&d, "stock", shape_plate(5000, 5000, 3, NULL, 0, 0));
    write_stl(&d, "target", shape_plate(4990, 5000, 3, NULL, 0, 0));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "5000");
    CHECK_CONTAINS(r.err, "cells");
    CHECK_CONTAINS(r.err, "cell size");
    CHECK(!exists(d.nc));
    result_free(&r);
}

TEST(fusion_sample_runs_end_to_end_as_error)
{
    Dir d = make_dir("", "2");
    FILE *f = fopen(d.conf, "w");
    fprintf(f, "models: {file: %s/fusion_naming.3mf, stock: grezzo, target: final}\ntool: {diameter: 2}\n", TEST_DATA_DIR);
    fclose(f);
    f = fopen(d.nc, "w");
    fputs("(stale)\n", f);
    fclose(f);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "target has material outside the stock");
    CHECK(!exists(d.nc));
    result_free(&r);
}

TEST(nothing_to_cut_still_reports_warnings)
{
    Dir d = make_dir("", "2");
    write_stl(&d, "stock", shape_plate(60, 30, 0.1, NULL, 0, 0));
    write_stl(&d, "target", shape_plate(60, 30, 0.1, NULL, 0, 0));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "warning: ");
    CHECK_CONTAINS(r.out, "Nothing to cut");
    result_free(&r);
}

TEST(unwritable_output_is_error_and_leaves_nothing)
{
    Dir d = make_dir("", "2");
    FILE *f = fopen(d.conf, "a");
    fputs("output: nodir/out.nc\n", f);
    fclose(f);
    double holes[1][3] = { { 30, 15, 2 } };
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", shape_plate(60, 30, 3, holes, 1, 64));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "error: ");
    CHECK(strstr(r.out, "Wrote") == NULL);
    char p[400];
    snprintf(p, sizeof p, "%s/nodir", d.dir);
    CHECK(!exists(p));
    result_free(&r);
}

/* Every key of conf.yml.example must be explained by --help, with the same default. */
TEST(help_lists_every_key_of_the_example_config)
{
    char *argv[] = { "gcoder", "-h" };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    FILE *f = fopen(TEST_DATA_DIR "/../../conf.yml.example", "r");
    CHECK(f != NULL);
    char line[512];
    int keys = 0;
    while (f && fgets(line, sizeof line, f)) {
        char *p = line;
        while (*p == ' ') p++;
        bool commented = *p == '#';
        if (commented) p++;
        while (*p == ' ') p++;
        char *k = p;
        while ((*p >= 'a' && *p <= 'z') || *p == '_') p++;
        if (p == k || *p != ':') continue;
        *p++ = '\0';
        keys++;
        /* the help line of a key starts at column 0 (section, output) or after two spaces */
        char want[sizeof line + 8];
        snprintf(want, sizeof want, "\n  %s ", k);
        const char *h = strstr(r.out, want);
        if (!h) {
            snprintf(want, sizeof want, "\n%s", k);
            h = strstr(r.out, want);
        }
        if (!h) { fprintf(stderr, "key '%s' is missing from --help\n", k); CHECK(h != NULL); continue; }
        h++;
        const char *eol = strchr(h, '\n');
        const char *def = strstr(h, "default ");
        if (commented || !def || def > eol || def[-2] != ' ') continue;   /* not "no default" */
        /* an uncommented key shows its default: the help line must state the same value */
        while (*p == ' ') p++;
        char *end = strchr(p, '#');
        if (!end) end = p + strlen(p);
        while (end > p && (end[-1] == ' ' || end[-1] == '\n')) end--;
        *end = '\0';
        def += strlen("default ");
        bool same = strncmp(def, p, strlen(p)) == 0 && def[strlen(p)] == ' ';
        if (!same) fprintf(stderr, "key '%s': the example says '%s', --help disagrees\n", k, p);
        CHECK(same);
    }
    if (f) fclose(f);
    CHECK(keys == 29);   /* 5 sections + output + 23 settings */
    result_free(&r);
}

TEST(at_without_screenshot_is_usage_error)
{
    Dir d = make_dir("", "2");
    char *argv[] = { "gcoder", d.conf, "--at", "2" };
    Result r = run(argv, 4);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "--at");
    result_free(&r);
}

TEST(grid_size_guard_matches_the_allocation)
{
    Layers L;
    Mesh m = plate();
    Config cfg = make_cfg();
    Mesh t = plate();
    Error e = { { 0 } };
    CHECK(layers_build_one(&m, &t, &cfg, &L, &e));
    HeightMap h;
    heightmap_from_layers(&L, false, 1.0, &h);
    CHECK_NEAR(heightmap_cell_count(&L, 1.0), (double)h.grid.nx * h.grid.ny, 0);
    heightmap_free(&h);
    layers_free(&L);
    mesh_free(&m);
    mesh_free(&t);
}

TEST(overlapping_target_bodies_are_not_carved)
{
    Dir d = make_dir("", "2");
    double hole[1][3] = { { -20, 25, 4 } };
    Mesh bodies[3] = { named_plate("stock", -40, 40, 50, 0, 3, NULL, 0),
                       named_plate("part_a", -40, 10, 50, 0, 3, hole, 1),
                       named_plate("part_b", 0, 40, 50, 0, 3, NULL, 0) };
    write_3mf(&d, "job.3mf", bodies, 3);
    write_conf(&d, "models: {file: job.3mf, stock: stock, target: \"part_*\"}\ntool: {diameter: 2}\n");
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "bore");
    CHECK(strstr(r.out, "contour") == NULL);
    CHECK(strstr(r.out, "pocket") == NULL);
    CHECK(strstr(r.out, "loose piece") == NULL);
    result_free(&r);
}

TEST(overlapping_stock_bodies_are_one_stock)
{
    Dir d = make_dir("", "2");
    double hole[1][3] = { { 5, 25, 4 } };
    Mesh bodies[3] = { named_plate("blank_a", -40, 10, 50, 0, 3, NULL, 0),
                       named_plate("blank_b", 0, 40, 50, 0, 3, NULL, 0),
                       named_plate("part", -40, 40, 50, 0, 3, hole, 1) };
    write_3mf(&d, "job.3mf", bodies, 3);
    write_conf(&d, "models: {file: job.3mf, stock: \"blank_*\", target: part}\ntool: {diameter: 2}\n");
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "bore");
    CHECK(strstr(r.out, "contour") == NULL);
    CHECK(strstr(r.out, "pocket") == NULL);
    result_free(&r);
}

TEST(target_below_the_stock_is_refused)
{
    Dir d = make_dir("", "2");
    Mesh stock = named_plate("stock", 0, 60, 30, 0, 3, NULL, 0), target = named_plate("target", 0, 60, 30, -1, 2, NULL, 0);
    write_stl(&d, "stock", stock);
    write_stl(&d, "target", target);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "target has material below the stock");
    CHECK(!exists(d.nc));
    result_free(&r);
}

/* A plate with one 64-gon hole of diameter d at (30, 15). */
static Mesh plate_hole(double d)
{
    double holes[1][3] = { { 30, 15, d } };
    return shape_plate(60, 30, 3, holes, 1, 64);
}

TEST(hole_enlarged_by_012_is_bored_end_to_end)
{
    Dir d = make_dir("", "2");
    write_stl(&d, "stock", plate_hole(3.0));
    write_stl(&d, "target", plate_hole(3.12));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "bore");
    CHECK_CONTAINS(r.out, "diameter 3.120");
    CHECK(strstr(r.out, "warning") == NULL);
    CHECK(exists(d.nc));
    result_free(&r);
}

TEST(difference_thinner_than_tolerance_is_reported)
{
    Dir d = make_dir("", "2");
    write_stl(&d, "stock", plate_hole(3.0));
    write_stl(&d, "target", plate_hole(3.06));
    FILE *stale = fopen(d.nc, "w");
    fputs("(stale)\n", stale);
    fclose(stale);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "warning: difference thinner than 0.05 mm ignored near (30.000, 15.000)");
    CHECK_CONTAINS(r.out, "Nothing to cut: every difference between stock and target is thinner than cut.tolerance");
    CHECK(strstr(r.out, "target matches stock") == NULL);
    CHECK(!exists(d.nc));
    result_free(&r);
}

/* A film thinner than the tolerance between the trimmed edge and a hole the stock already has: the
   contour takes it, so it is not reported. */
TEST(thin_difference_beside_a_cut_is_not_reported)
{
    Dir d = make_dir("", "2");
    double hole[1][3] = { { 20, 15, 3.0 } };           /* its left edge is at x = 18.5 */
    write_stl(&d, "stock", shape_plate(60, 30, 3, hole, 1, 64));
    write_stl(&d, "target", shape_plate(18.47, 30, 3, NULL, 0, 0));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "contour");
    CHECK(strstr(r.out, "thinner than") == NULL);
    CHECK(exists(d.nc));
    result_free(&r);
}

/* The same too-small edit far from any cut keeps its warning even when the job cuts something. */
TEST(thin_difference_away_from_the_cuts_is_still_reported)
{
    Dir d = make_dir("", "2");
    double h_stock[1][3] = { { 30, 15, 3.0 } };
    double h_target[2][3] = { { 30, 15, 3.06 }, { 10, 15, 2.0 } };
    write_stl(&d, "stock", shape_plate(60, 30, 3, h_stock, 1, 64));
    write_stl(&d, "target", shape_plate(60, 30, 3, h_target, 2, 64));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "drill");
    CHECK_CONTAINS(r.out, "warning: difference thinner than 0.05 mm ignored near (30.000, 15.000)");
    CHECK(exists(d.nc));
    result_free(&r);
}

static void write_stale(const char *path)
{
    FILE *f = fopen(path, "w");
    if (!f) { perror("fopen"); exit(2); }
    fputs("(stale)\n", f);
    fclose(f);
}

TEST(config_error_removes_the_default_output)
{
    Dir d = make_dir("", "2");
    write_conf(&d, "models: {stock: stock.stl, target: target.stl}\ntool: {diameter: 2}\nbogus: 1\n");
    write_stale(d.nc);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "error: ");
    CHECK(!exists(d.nc));
    result_free(&r);
}

TEST(config_error_never_removes_the_config)
{
    Dir d = make_dir("", "2");
    char conf[400];
    snprintf(conf, sizeof conf, "%s/job.nc", d.dir);    /* its default output is itself */
    FILE *f = fopen(conf, "w");
    fputs("models: {stock: stock.stl, target: target.stl}\ntool: {diameter: 2}\n", f);
    fclose(f);
    char *argv[] = { "gcoder", conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "error: ");
    CHECK(exists(conf));
    result_free(&r);
}

TEST(write_failure_removes_the_stale_output)
{
    Dir d = make_dir("", "2");
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", plate_hole(4));
    write_stale(d.nc);
    char tmp[400];
    snprintf(tmp, sizeof tmp, "%s.tmp", d.nc);
    CHECK(test_mkdir(tmp) == 0);          /* <output>.tmp cannot be opened as a file */
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "error: cannot write");
    CHECK(!exists(d.nc));
    rmdir(tmp);
    result_free(&r);
}

TEST(output_over_a_model_is_refused)
{
    Dir d = make_dir("", "2");
    write_conf(&d, "models: {stock: stock.stl, target: target.stl}\ntool: {diameter: 2}\noutput: stock.stl\n");
    write_stl(&d, "stock", plate());
    write_stl(&d, "target", plate_hole(4));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    char p[400];
    snprintf(p, sizeof p, "%s/stock.stl", d.dir);
    CHECK(exists(p));
    result_free(&r);
}

TEST(open_target_is_named)
{
    Dir d = make_dir("", "2");
    write_stl(&d, "stock", plate());
    Mesh target = plate_hole(4);           /* walls only, written as they are */
    char p[512];
    snprintf(p, sizeof p, "%s/target.stl", d.dir);
    Error e = { { 0 } };
    CHECK(stl_write(p, &target, &e));
    mesh_free(&target);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "target body 'target' has no footprint; export it as a closed solid");
    result_free(&r);
}

static char *read_file(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *b = malloc((size_t)n + 1);
    if (b && fread(b, 1, (size_t)n, f) != (size_t)n) n = 0;
    if (b) b[n] = 0;
    fclose(f);
    return b;
}

TEST(no_negative_zero_in_summary_or_gcode)
{
    Dir d = make_dir("", "2");
    double h0[1][3] = { { 40, 25, 3.0 } }, h1[1][3] = { { 40, 25, 3.25 } };
    Mesh stock = shape_plate(80, 50, 3, h0, 1, 64), target = shape_plate(80, 50, 3, h1, 1, 64);
    shape_translate(&stock, -40, -25, 0);         /* the hole at the origin */
    shape_translate(&target, -40, -25, 0);
    write_stl(&d, "stock", stock);
    write_stl(&d, "target", target);
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 0);
    CHECK_CONTAINS(r.out, "bore    X    0.000  Y    0.000");
    CHECK(strstr(r.out, "-0.000") == NULL);
    char *g = read_file(d.nc);
    CHECK(g != NULL);
    if (g) {
        CHECK_CONTAINS(g, "bore at 0.000 0.000)");
        CHECK(strstr(g, "-0.000") == NULL);
    }
    free(g);
    result_free(&r);
}

TEST(stock_over_48_million_cells_is_refused)
{
    /* 1 mm tool: 0.025 mm cells; 190 mm + 2 x 2.5 mm margin = 7800 cells a side, 60.8 million */
    Dir d = make_dir("", "1");
    write_stl(&d, "stock", shape_plate(190, 190, 3, NULL, 0, 0));
    write_stl(&d, "target", shape_plate(190, 190, 3, NULL, 0, 0));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "more than the limit of 48000000");
    result_free(&r);
}

static int count_of(const char *text, const char *what)
{
    int n = 0;
    for (const char *q = strstr(text, what); q; q = strstr(q + 1, what)) n++;
    return n;
}

/* A job that fails after the models were read still says, once, which differences it ignored. */
TEST(thin_difference_is_reported_once_when_the_job_fails)
{
    Dir d = make_dir("", "5");
    double h_stock[1][3] = { { 20, 15, 3.0 } };
    double h_target[2][3] = { { 20, 15, 3.06 }, { 40, 15, 2.0 } };      /* a hole the 5-mm tool cannot make */
    write_stl(&d, "stock", shape_plate(60, 30, 3, h_stock, 1, 64));
    write_stl(&d, "target", shape_plate(60, 30, 3, h_target, 2, 64));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK_CONTAINS(r.err, "error: ");
    CHECK(count_of(r.out, "warning: difference thinner than 0.05 mm ignored near (20.000, 15.000)") == 1);
    CHECK(count_of(r.out, "thinner than") == 1);
    CHECK(!exists(d.nc));
    result_free(&r);
}

/* In a rejected job the ignored difference comes with the model's warnings: before the errors of the
   cuts, and once. */
TEST(thin_difference_comes_before_the_errors_of_the_cuts)
{
    Dir d = make_dir(", fixtures: [clamp.stl]", "2");
    double h_stock[1][3] = { { 50, 15, 3.0 } }, h_target[1][3] = { { 50, 15, 3.06 } };
    Mesh target = shape_plate(60, 30, 3, h_target, 1, 64);
    add_rect_hole(&target, 20, 10, 40, 20, 0, 3);
    write_stl(&d, "stock", shape_plate(60, 30, 3, h_stock, 1, 64));
    write_stl(&d, "target", target);
    write_stl(&d, "clamp", box("clamp", 28, 12, -1, 32, 18, 6));
    char *argv[] = { "gcoder", d.conf };
    Result r = run(argv, 2);
    CHECK(r.code == 1);
    CHECK(count_of(r.out, "thinner than") == 1);
    const char *w = strstr(r.out, "warning: difference thinner than 0.05 mm ignored near (50.000, 15.000)");
    const char *e = strstr(r.out, "error: ");
    CHECK(w != NULL && e != NULL && w < e);
    CHECK(!exists(d.nc));
    result_free(&r);
}

int main(void)
{
    RUN(writes_gcode_and_summary);
    RUN(ramp_is_written_as_a_slope);
    RUN(warnings_are_shown_when_the_job_fails);
    RUN(at_needs_a_real_time);
    RUN(nothing_to_cut);
    RUN(config_error_goes_to_stderr);
    RUN(tool_too_large_is_error_without_file);
    RUN(fixture_collision_rejects_and_removes_stale_output);
    RUN(warnings_do_not_reject);
    RUN(summary_prints_xyz_extent);
    RUN(inspect_prints_fusion_names);
    RUN(help_and_usage);
    RUN(help_lists_every_key_of_the_example_config);
    RUN(view_flag_calls_viewer_also_when_rejected);
    RUN(huge_stock_is_refused_before_allocating);
    RUN(fusion_sample_runs_end_to_end_as_error);
    RUN(nothing_to_cut_still_reports_warnings);
    RUN(unwritable_output_is_error_and_leaves_nothing);
    RUN(at_without_screenshot_is_usage_error);
    RUN(grid_size_guard_matches_the_allocation);
    RUN(overlapping_target_bodies_are_not_carved);
    RUN(overlapping_stock_bodies_are_one_stock);
    RUN(target_below_the_stock_is_refused);
    RUN(hole_enlarged_by_012_is_bored_end_to_end);
    RUN(difference_thinner_than_tolerance_is_reported);
    RUN(thin_difference_beside_a_cut_is_not_reported);
    RUN(thin_difference_away_from_the_cuts_is_still_reported);
    RUN(config_error_removes_the_default_output);
    RUN(config_error_never_removes_the_config);
    RUN(write_failure_removes_the_stale_output);
    RUN(output_over_a_model_is_refused);
    RUN(open_target_is_named);
    RUN(no_negative_zero_in_summary_or_gcode);
    RUN(stock_over_48_million_cells_is_refused);
    RUN(thin_difference_is_reported_once_when_the_job_fails);
    RUN(thin_difference_comes_before_the_errors_of_the_cuts);
    cleanup_dirs();
    TEST_MAIN_END;
}
