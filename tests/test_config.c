#include "test.h"
#include "config.h"
#include "platform.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tmpdir.h"

#define TEST(name) static void name(void)

/* Writes yaml to <fresh tmp dir>/conf.yml and returns the dir in dir, the path in path. */
static void write_conf(const char *yaml, char *dir, size_t dsz, char *path, size_t psz)
{
    if (dsz < TEST_DIR_MAX) { fprintf(stderr, "dir buffer too small\n"); exit(2); }
    test_tmpdir(dir, "gcoder_test");
    snprintf(path, psz, "%s/conf.yml", dir);
    FILE *f = fopen(path, "w");
    if (!f) { perror("fopen"); exit(2); }
    fputs(yaml, f);
    fclose(f);
}

static bool load(const char *yaml, Config *c, Error *e, char *dir, size_t dsz)
{
    char path[1100];
    write_conf(yaml, dir, dsz, path, sizeof path);
    memset(e, 0, sizeof *e);
    return config_load(path, c, e);
}

TEST(minimal_config_gets_defaults)
{
    Config c; Error e; char dir[TEST_DIR_MAX];
    CHECK(load("models: {stock: a.stl, target: b.stl}\ntool: {diameter: 2.0}\n", &c, &e, dir, sizeof dir));
    CHECK_NEAR(c.depth_per_pass, 0.5, 1e-12);
    CHECK_NEAR(c.max_residue, 0.5, 1e-12);
    CHECK(c.z_zero == ZERO_MODEL);
    CHECK_NEAR(c.flute_length, 8.0, 1e-12);
    CHECK(c.spindle_rpm == 10000);
    CHECK(c.direction == DIR_CLIMB);
    CHECK(c.up_axis == UP_Z);
    CHECK_NEAR(c.unit_scale, 1.0, 1e-12);
    CHECK_NEAR(tool_radius(&c), 1.0, 1e-12);
    size_t n = strlen(c.output);
    CHECK(n > 8 && strcmp(c.output + n - 8, "/conf.nc") == 0);
}

TEST(stl_paths_resolve_relative_to_config_file)
{
    Config c; Error e; char dir[TEST_DIR_MAX], want[1100];
    CHECK(chdir("/") == 0);
    CHECK(load("models: {stock: a.stl, target: b.stl}\ntool: {diameter: 2}\n", &c, &e, dir, sizeof dir));
    snprintf(want, sizeof want, "%s/a.stl", dir);
    CHECK(strcmp(c.stock, want) == 0);
    snprintf(want, sizeof want, "%s/b.stl", dir);
    CHECK(strcmp(c.target, want) == 0);
    CHECK(c.file[0] == '\0');
}

TEST(container_file_keeps_names)
{
    Config c; Error e; char dir[TEST_DIR_MAX], want[1100];
    CHECK(load("models: {file: p.3mf, stock: grezzo, target: final, fixtures: [ingombro]}\n"
               "tool: {diameter: 2}\n", &c, &e, dir, sizeof dir));
    snprintf(want, sizeof want, "%s/p.3mf", dir);
    CHECK(strcmp(c.file, want) == 0);
    CHECK(strcmp(c.stock, "grezzo") == 0);
    CHECK(strcmp(c.target, "final") == 0);
    CHECK(c.fixture_count == 1);
    CHECK(strcmp(c.fixtures[0], "ingombro") == 0);
}

TEST(fixtures_accepts_single_scalar)
{
    Config c; Error e; char dir[TEST_DIR_MAX];
    CHECK(load("models: {file: p.3mf, stock: g, target: f, fixtures: ingombro}\ntool: {diameter: 2}\n",
               &c, &e, dir, sizeof dir));
    CHECK(c.fixture_count == 1);
}

TEST(unknown_key_is_error)
{
    Config c; Error e; char dir[TEST_DIR_MAX];
    CHECK(!load("models: {stock: a.stl, target: b.stl}\ntool: {diameter: 2}\ncut: {depth_pass: 1}\n",
                &c, &e, dir, sizeof dir));
    CHECK_CONTAINS(e.msg, "cut.depth_pass");
}

TEST(missing_tool_diameter_is_error)
{
    Config c; Error e; char dir[TEST_DIR_MAX];
    CHECK(!load("models: {stock: a.stl, target: b.stl}\n", &c, &e, dir, sizeof dir));
    CHECK_CONTAINS(e.msg, "tool.diameter");
}

TEST(full_config_parses_every_key)
{
    Config c; Error e; char dir[TEST_DIR_MAX];
    CHECK(load("models: {stock: a.stl, target: b.stl, units: in, up_axis: y}\n"
               "origin: {offset: [1.5, -2], z_zero: stock_bottom}\n"
               "tool: {diameter: 3, flute_length: 10}\n"
               "machine: {spindle_rpm: 12000, spindle_delay: 1.5, feed_xy: 200, feed_z: 50, rapid_rate: 1000}\n"
               "cut: {depth_per_pass: 1, through_extra: 0, stepover: 1, direction: conventional,\n"
               "      safe_clearance: 3, fixture_clearance: 0, tolerance: 0.1, max_residue: 0.2}\n"
               "output: out.nc\n", &c, &e, dir, sizeof dir));
    CHECK_NEAR(c.unit_scale, 25.4, 1e-12);
    CHECK(c.up_axis == UP_Y);
    CHECK_NEAR(c.offset_x, 1.5, 1e-12);
    CHECK_NEAR(c.offset_y, -2, 1e-12);
    CHECK(c.z_zero == ZERO_STOCK_BOTTOM);
    CHECK(c.spindle_rpm == 12000);
    CHECK(c.direction == DIR_CONVENTIONAL);
    CHECK_NEAR(c.max_residue, 0.2, 1e-12);
    char want[1100];
    snprintf(want, sizeof want, "%s/out.nc", dir);
    CHECK(strcmp(c.output, want) == 0);
}

TEST(invalid_values_are_errors)
{
    const char *base = "models: {stock: a.stl, target: b.stl%s}\ntool: {diameter: %s}\ncut: {%s}\norigin: {%s}\n";
    struct { const char *units, *diam, *cut, *origin, *key; } cases[] = {
        { "", "0", "", "", "tool.diameter" },
        { "", "2", "stepover: 1.5", "", "cut.stepover" },
        { "", "2", "depth_per_pass: -1", "", "cut.depth_per_pass" },
        { "", "2", "", "z_zero: top", "origin.z_zero" },
        { ", units: km", "2", "", "", "models.units" },
        { "", "2", "through_extra: -1", "", "cut.through_extra" },
        { "", "2", "stepover: 0", "", "cut.stepover" },
        { "", "2", "stepover: 0.001", "", "cut.stepover" },
        { "", "2", "depth_per_pass: 1e-7", "", "cut.depth_per_pass" },
    };
    for (size_t i = 0; i < sizeof cases / sizeof *cases; i++) {
        char yaml[512]; Config c; Error e; char dir[TEST_DIR_MAX];
        snprintf(yaml, sizeof yaml, base, cases[i].units, cases[i].diam, cases[i].cut, cases[i].origin);
        CHECK(!load(yaml, &c, &e, dir, sizeof dir));
        CHECK_CONTAINS(e.msg, cases[i].key);
    }
}

TEST(too_many_fixtures_is_error)
{
    char yaml[1024] = "models: {file: p.3mf, stock: g, target: f, fixtures: [";
    for (int i = 0; i < 17; i++) { char b[16]; snprintf(b, sizeof b, "%sf%d", i ? "," : "", i); strcat(yaml, b); }
    strcat(yaml, "]}\ntool: {diameter: 2}\n");
    Config c; Error e; char dir[TEST_DIR_MAX];
    CHECK(!load(yaml, &c, &e, dir, sizeof dir));
    CHECK_CONTAINS(e.msg, "models.fixtures");
}

TEST(missing_file_is_error)
{
    Config c; Error e = {{0}};
    CHECK(!config_load("/nonexistent/dir/conf.yml", &c, &e));
    CHECK_CONTAINS(e.msg, "/nonexistent/dir/conf.yml");
}

TEST(duplicate_key_is_error)
{
    Config c; Error e; char dir[TEST_DIR_MAX];
    CHECK(!load("models: {stock: a.stl, target: b.stl}\ntool: {diameter: 2, diameter: 6}\n", &c, &e, dir, sizeof dir));
    CHECK_CONTAINS(e.msg, "duplicate key 'tool.diameter'");
    CHECK(!load("models: {stock: a.stl, target: b.stl}\ntool: {diameter: 2}\ntool: {diameter: 6}\n", &c, &e, dir,
                sizeof dir));
    CHECK_CONTAINS(e.msg, "duplicate key 'tool'");
    CHECK(!load("models: {stock: a.stl, target: b.stl}\ntool: {diameter: 2}\ncut: {tolerance: 0.1, tolerance: 0.2}\n",
                &c, &e, dir, sizeof dir));
    CHECK_CONTAINS(e.msg, "duplicate key 'cut.tolerance'");
}

TEST(output_over_an_input_is_error)
{
    Config c; Error e; char dir[TEST_DIR_MAX];
    CHECK(!load("models: {stock: stock.stl, target: b.stl}\ntool: {diameter: 2}\noutput: stock.stl\n", &c, &e, dir,
                sizeof dir));
    CHECK_CONTAINS(e.msg, "'output'");
    CHECK_CONTAINS(e.msg, "stock.stl");
    CHECK(!load("models: {stock: a.stl, target: b.stl, fixtures: [clamp.stl]}\ntool: {diameter: 2}\noutput: clamp.stl\n",
                &c, &e, dir, sizeof dir));
    CHECK_CONTAINS(e.msg, "'output'");
    CHECK(!load("models: {file: p.3mf, stock: g, target: f}\ntool: {diameter: 2}\noutput: p.3mf\n", &c, &e, dir, sizeof dir));
    CHECK_CONTAINS(e.msg, "p.3mf");
    CHECK(!load("models: {stock: a.stl, target: b.stl}\ntool: {diameter: 2}\noutput: conf.yml\n", &c, &e, dir, sizeof dir));
    CHECK_CONTAINS(e.msg, "conf.yml");

    /* the same file by another spelling */
    char yaml[256], path[1100], stl[1100];
    write_conf("", dir, sizeof dir, path, sizeof path);
    snprintf(stl, sizeof stl, "%s/a.stl", dir);
    FILE *f = fopen(stl, "w");
    if (f) fclose(f);
    snprintf(yaml, sizeof yaml, "models: {stock: a.stl, target: b.stl}\ntool: {diameter: 2}\noutput: ./a.stl\n");
    f = fopen(path, "w");
    if (f) { fputs(yaml, f); fclose(f); }
    memset(&e, 0, sizeof e);
    CHECK(!config_load(path, &c, &e));
    CHECK_CONTAINS(e.msg, "'output'");
    unlink(stl);
}

/* A path names a file only when it is one: a folder is not, and neither is a name that is not there. */
TEST(path_is_file_tells_files_from_folders)
{
    char dir[TEST_DIR_MAX], path[1100], missing[1100], full[1200];
    write_conf("tool: {diameter: 2}\n", dir, sizeof dir, path, sizeof path);
    snprintf(missing, sizeof missing, "%s/nothing.nc", dir);
    CHECK(path_is_file(path));
    CHECK(!path_is_file(dir));
    CHECK(!path_is_file(missing));
    /* an absolute path comes back as it is, normalized; a relative one gains the current folder */
    CHECK(path_full(path, full, sizeof full));
    CHECK(path_same_file(full, path));
    CHECK(path_full("conf.yml", full, sizeof full));
    CHECK(path_is_absolute(full));
    CHECK(strlen(full) > strlen("conf.yml"));
    CHECK(strcmp(full + strlen(full) - strlen("/conf.yml"), "/conf.yml") == 0);
    char tiny[4];
    CHECK(!path_full(path, tiny, sizeof tiny));
}

/* conf.yml.example is the user-facing reference: it must load, and every value it shows must be
   the real default. */
TEST(example_config_shows_the_defaults)
{
    Config ex, min; Error e; char dir[TEST_DIR_MAX];
    memset(&e, 0, sizeof e);
    CHECK(config_load(TEST_DATA_DIR "/../../conf.yml.example", &ex, &e));
    CHECK(load("models: {file: part.3mf, stock: stock, target: target}\ntool: {diameter: 2.0}\n",
               &min, &e, dir, sizeof dir));
    CHECK(strcmp(ex.stock, min.stock) == 0);
    CHECK(strcmp(ex.target, min.target) == 0);
    CHECK(ex.fixture_count == min.fixture_count);
    CHECK(ex.unit_scale == min.unit_scale);
    CHECK(ex.up_axis == min.up_axis);
    CHECK(ex.offset_x == min.offset_x);
    CHECK(ex.offset_y == min.offset_y);
    CHECK(ex.z_zero == min.z_zero);
    CHECK(ex.tool_diameter == min.tool_diameter);
    CHECK(ex.flute_length == min.flute_length);
    CHECK(ex.spindle_rpm == min.spindle_rpm);
    CHECK(ex.feed_xy == min.feed_xy);
    CHECK(ex.feed_z == min.feed_z);
    CHECK(ex.rapid_rate == min.rapid_rate);
    CHECK(ex.spindle_delay == min.spindle_delay);
    CHECK(min.spindle_delay == 3.0);
    CHECK(ex.depth_per_pass == min.depth_per_pass);
    CHECK(ex.through_extra == min.through_extra);
    CHECK(ex.stepover == min.stepover);
    CHECK(ex.direction == min.direction);
    CHECK(ex.safe_clearance == min.safe_clearance);
    CHECK(ex.fixture_clearance == min.fixture_clearance);
    CHECK(ex.tolerance == min.tolerance);
    CHECK(ex.max_residue == min.max_residue);
}

int main(void)
{
    RUN(minimal_config_gets_defaults);
    RUN(stl_paths_resolve_relative_to_config_file);
    RUN(container_file_keeps_names);
    RUN(fixtures_accepts_single_scalar);
    RUN(unknown_key_is_error);
    RUN(missing_tool_diameter_is_error);
    RUN(full_config_parses_every_key);
    RUN(invalid_values_are_errors);
    RUN(too_many_fixtures_is_error);
    RUN(missing_file_is_error);
    RUN(duplicate_key_is_error);
    RUN(output_over_an_input_is_error);
    RUN(path_is_file_tells_files_from_folders);
    RUN(example_config_shows_the_defaults);
    TEST_MAIN_END;
}
