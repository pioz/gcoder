#include "test.h"
#include "models.h"
#include "shapes.h"
#include "stl.h"
#include "threemf.h"

#include <miniz.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tmpdir.h"

#define TEST(name) static void name(void)
#define FUSION TEST_DATA_DIR "/fusion_naming.3mf"

static char tmpdir[TEST_DIR_MAX];

static void tmp_begin(void)
{
    test_tmpdir(tmpdir, "gcoder_models");
}

static void tmp_path(char *out, size_t n, const char *name) { snprintf(out, n, "%s/%s", tmpdir, name); }

static void tmp_end(const char *const *files, int n)
{
    for (int i = 0; i < n; i++) { char p[512]; tmp_path(p, sizeof p, files[i]); unlink(p); }
    rmdir(tmpdir);
}

static Config base_config(void)
{
    Config c;
    memset(&c, 0, sizeof c);
    c.unit_scale = 1;
    c.up_axis = UP_Z;
    c.z_zero = ZERO_STOCK_TOP;
    return c;
}

static Config fusion_config(void)
{
    Config c = base_config();
    snprintf(c.file, sizeof c.file, "%s", FUSION);
    snprintf(c.stock, sizeof c.stock, "grezzo");
    snprintf(c.target, sizeof c.target, "final");
    snprintf(c.fixtures[0], sizeof c.fixtures[0], "ingombro");
    c.fixture_count = 1;
    return c;
}

static void write_stl_plate(const char *path, double w, double d, double t)
{
    Error e;
    Mesh m = shape_plate(w, d, t, NULL, 0, 8);
    CHECK(stl_write(path, &m, &e));
    mesh_free(&m);
}

static void write_3mf(const char *path, const char *xml)
{
    CHECK(mz_zip_add_mem_to_archive_file_in_place(path, "3D/3dmodel.model", xml, strlen(xml), NULL, 0,
                                                  MZ_DEFAULT_COMPRESSION));
}

TEST(glob_patterns_match_whole_names)
{
    CHECK(glob_match("vite*", "vite1"));
    CHECK(glob_match("vite*", "vite"));
    CHECK(!glob_match("vite*", "la vite"));
    CHECK(glob_match("*", ""));
    CHECK(glob_match("*", "anything"));
    CHECK(glob_match("screw?", "screw4"));
    CHECK(!glob_match("screw?", "screw"));
    CHECK(!glob_match("screw?", "screw12"));
    CHECK(glob_match("a*b*c", "a-b-b-c"));
    CHECK(!glob_match("a*b*c", "a-b-b-cd"));
    CHECK(glob_match("*-3mm", "92457-3mm"));
    CHECK(!glob_match("Base", "base"));          /* case matters */
    CHECK(glob_match("[x]", "[x]"));             /* brackets are literal */
    CHECK(!glob_match("", "x"));
    CHECK(glob_match("", ""));
}

TEST(stl_binary_round_trip)
{
    tmp_begin();
    char p[512]; Error e; Mesh a = shape_plate(20, 10, 3, NULL, 0, 8), b;
    tmp_path(p, sizeof p, "plate.stl");
    CHECK(stl_write(p, &a, &e));
    CHECK(stl_read(p, &b, &e));
    CHECK(b.nt == a.nt);
    CHECK(strcmp(b.name, "plate") == 0);
    double alo[3], ahi[3], blo[3], bhi[3];
    mesh_bounds(&a, alo, ahi);
    mesh_bounds(&b, blo, bhi);
    for (int k = 0; k < 3; k++) { CHECK_NEAR(alo[k], blo[k], 1e-6); CHECK_NEAR(ahi[k], bhi[k], 1e-6); }
    mesh_free(&a); mesh_free(&b);
    const char *f[] = { "plate.stl" };
    tmp_end(f, 1);
}

TEST(stl_ascii_is_read)
{
    tmp_begin();
    char p[512]; Error e; Mesh m;
    tmp_path(p, sizeof p, "tri.stl");
    FILE *fp = fopen(p, "w");
    fputs("solid t\n facet normal 0 0 1\n  outer loop\n   vertex 0 0 0\n   vertex 1 0 0\n"
          "   vertex 0 2 0.5\n  endloop\n endfacet\nendsolid t\n", fp);
    fclose(fp);
    CHECK(stl_read(p, &m, &e));
    CHECK(m.nt == 1);
    double lo[3], hi[3];
    mesh_bounds(&m, lo, hi);
    CHECK_NEAR(hi[1], 2, 1e-12);
    CHECK_NEAR(hi[2], 0.5, 1e-12);
    mesh_free(&m);
    const char *f[] = { "tri.stl" };
    tmp_end(f, 1);
}

TEST(fusion_3mf_has_three_named_bodies)
{
    MeshList l; char unit[16]; Error e;
    CHECK(threemf_read(FUSION, &l, unit, &e));
    CHECK(l.count == 3);
    CHECK(strcmp(unit, "millimeter") == 0);
    bool seen[3] = {false, false, false};
    const char *names[] = { "final", "grezzo", "ingombro" };
    for (int i = 0; i < l.count; i++)
        for (int k = 0; k < 3; k++)
            if (strcmp(l.items[i].name, names[k]) == 0) {
                seen[k] = true;
                if (k == 1) {
                    double lo[3], hi[3];
                    mesh_bounds(&l.items[i], lo, hi);
                    CHECK_NEAR(lo[0], 0, 1e-6); CHECK_NEAR(lo[1], 0, 1e-6); CHECK_NEAR(lo[2], 0, 1e-6);
                    CHECK_NEAR(hi[0], 14.299311, 1e-6); CHECK_NEAR(hi[1], 12.67439, 1e-6);
                    CHECK_NEAR(hi[2], 10, 1e-6);
                }
            }
    CHECK(seen[0] && seen[1] && seen[2]);
    meshlist_free(&l);
}

static const char *SMALL_3MF =
    "<?xml version=\"1.0\"?>\n<model unit=\"millimeter\"><resources>\n"
    "<object id=\"7\" name=\"box\"><mesh><vertices>\n"
    "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"1\"/>\n"
    "</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>\n"
    "<object id=\"8\" name=\"unused\"><mesh><vertices><vertex x=\"0\" y=\"0\" z=\"0\"/></vertices>"
    "<triangles/></mesh></object>\n"
    "</resources><build><item objectid=\"7\" transform=\"1 0 0 0 1 0 0 0 1 5 0 0\"/></build></model>";

TEST(item_transform_is_applied)
{
    tmp_begin();
    char p[512]; MeshList l; char unit[16]; Error e;
    tmp_path(p, sizeof p, "t.3mf");
    write_3mf(p, SMALL_3MF);
    CHECK(threemf_read(p, &l, unit, &e));
    CHECK(l.count == 1);            /* the unreferenced object is skipped */
    double lo[3], hi[3];
    mesh_bounds(&l.items[0], lo, hi);
    CHECK_NEAR(lo[0], 5, 1e-12);
    CHECK_NEAR(hi[0], 6, 1e-12);
    CHECK_NEAR(hi[2], 1, 1e-12);
    meshlist_free(&l);
    const char *f[] = { "t.3mf" };
    tmp_end(f, 1);
}

TEST(components_object_is_error)
{
    tmp_begin();
    char p[512]; MeshList l; char unit[16]; Error e = {{0}};
    tmp_path(p, sizeof p, "c.3mf");
    write_3mf(p, "<model unit=\"millimeter\"><resources><object id=\"1\" name=\"asm\"><components>"
                 "<component objectid=\"2\"/></components></object></resources>"
                 "<build><item objectid=\"1\"/></build></model>");
    CHECK(!threemf_read(p, &l, unit, &e));
    CHECK_CONTAINS(e.msg, "components are not supported");
    const char *f[] = { "c.3mf" };
    tmp_end(f, 1);
}

TEST(models_from_3mf_by_name)
{
    Config c = fusion_config(); Models m; IssueList is = {0}; Error e;
    CHECK(models_load(&c, &m, &is, &e));
    CHECK(m.fixtures.count == 1);
    CHECK(m.stock.count == 1 && m.target.count == 1 && m.stock.items[0].nt > 0 && m.target.items[0].nt > 0);
    CHECK(is.count == 0);
    models_free(&m); issues_free(&is);
}

TEST(unknown_name_lists_available)
{
    Config c = fusion_config(); Models m; IssueList is = {0}; Error e = {{0}};
    snprintf(c.stock, sizeof c.stock, "pippo");
    CHECK(!models_load(&c, &m, &is, &e));
    CHECK_CONTAINS(e.msg, "pippo");
    CHECK_CONTAINS(e.msg, "grezzo");
    CHECK_CONTAINS(e.msg, "final");
    CHECK_CONTAINS(e.msg, "ingombro");
    issues_free(&is);
}

TEST(stock_top_is_z_zero)
{
    Config c = fusion_config(); Models m; IssueList is = {0}; Error e;
    CHECK(models_load(&c, &m, &is, &e));
    double lo[3], hi[3];
    meshlist_bounds(&m.stock, lo, hi);
    CHECK_NEAR(lo[2], -10, 1e-6);
    CHECK_NEAR(hi[2], 0, 1e-6);
    models_free(&m); issues_free(&is);
}

TEST(z_zero_bottom_and_model)
{
    Config c = fusion_config(); Models m; IssueList is = {0}; Error e;
    double lo[3], hi[3];
    c.z_zero = ZERO_STOCK_BOTTOM;
    CHECK(models_load(&c, &m, &is, &e));
    meshlist_bounds(&m.stock, lo, hi);
    CHECK_NEAR(lo[2], 0, 1e-6);
    CHECK_NEAR(hi[2], 10, 1e-6);
    models_free(&m);
    c.z_zero = ZERO_MODEL;
    CHECK(models_load(&c, &m, &is, &e));
    meshlist_bounds(&m.stock, lo, hi);
    CHECK_NEAR(lo[2], 0, 1e-6);
    CHECK_NEAR(hi[2], 10, 1e-6);
    models_free(&m); issues_free(&is);
}

TEST(origin_offset_shifts_xy)
{
    Config c = fusion_config(); Models m; IssueList is = {0}; Error e;
    c.offset_x = 10; c.offset_y = 5;
    CHECK(models_load(&c, &m, &is, &e));
    double lo[3], hi[3];
    meshlist_bounds(&m.stock, lo, hi);
    CHECK_NEAR(lo[0], -10, 1e-6);
    CHECK_NEAR(lo[1], -5, 1e-6);
    models_free(&m); issues_free(&is);
}

static void stl_config(Config *c, const char *stock, const char *target)
{
    *c = base_config();
    snprintf(c->stock, sizeof c->stock, "%s", stock);
    snprintf(c->target, sizeof c->target, "%s", target);
}

TEST(up_axis_y)
{
    tmp_begin();
    char p[512]; Error e; IssueList is = {0}; Models m; Config c;
    tmp_path(p, sizeof p, "s.stl");
    /* plate whose thickness (5) runs along Y: build with Z thickness, then swap Y and Z */
    Mesh a = shape_plate(30, 20, 5, NULL, 0, 8);
    for (int i = 0; i < a.nv; i++) { double y = a.v[i][1]; a.v[i][1] = a.v[i][2]; a.v[i][2] = y; }
    CHECK(stl_write(p, &a, &e));
    mesh_free(&a);
    stl_config(&c, p, p);
    c.up_axis = UP_Y;
    CHECK(models_load(&c, &m, &is, &e));
    double lo[3], hi[3];
    meshlist_bounds(&m.stock, lo, hi);
    CHECK_NEAR(hi[2] - lo[2], 5, 1e-5);
    CHECK_NEAR(hi[1] - lo[1], 20, 1e-5);
    models_free(&m); issues_free(&is);
    const char *f[] = { "s.stl" };
    tmp_end(f, 1);
}

TEST(units_cm_scales_by_ten)
{
    tmp_begin();
    char p[512]; Error e; IssueList is = {0}; Models m; Config c;
    tmp_path(p, sizeof p, "s.stl");
    write_stl_plate(p, 3, 2, 1);
    stl_config(&c, p, p);
    c.unit_scale = 10;
    CHECK(models_load(&c, &m, &is, &e));
    double lo[3], hi[3];
    meshlist_bounds(&m.stock, lo, hi);
    CHECK_NEAR(hi[0] - lo[0], 30, 1e-5);
    CHECK_NEAR(hi[2] - lo[2], 10, 1e-5);
    CHECK(is.count == 0);
    models_free(&m); issues_free(&is);
    const char *f[] = { "s.stl" };
    tmp_end(f, 1);
}

TEST(implausible_thickness_warns_about_units)
{
    tmp_begin();
    char p[512]; Error e; IssueList is = {0}; Models m; Config c;
    tmp_path(p, sizeof p, "s.stl");
    write_stl_plate(p, 30, 20, 0.03);
    stl_config(&c, p, p);
    CHECK(models_load(&c, &m, &is, &e));
    CHECK(is.count == 1);
    if (is.count == 1) {
        CHECK(strcmp(is.items[0].code, "units") == 0);
        CHECK(is.items[0].severity == SEV_WARNING);
        CHECK_CONTAINS(is.items[0].message, "models.units");
    }
    models_free(&m); issues_free(&is);
    const char *f[] = { "s.stl" };
    tmp_end(f, 1);
}

TEST(missing_stl_reports_resolved_path)
{
    Config c; Models m; IssueList is = {0}; Error e = {{0}};
    stl_config(&c, "/nonexistent/dir/stock.stl", "/nonexistent/dir/target.stl");
    CHECK(!models_load(&c, &m, &is, &e));
    CHECK_CONTAINS(e.msg, "/nonexistent/dir/stock.stl");
    issues_free(&is);
}

TEST(inspect_lists_names_and_sizes)
{
    ObjectInfo *info; int n; Error e;
    CHECK(models_inspect(FUSION, &info, &n, &e));
    CHECK(n == 3);
    bool found = false;
    for (int i = 0; i < n; i++)
        if (strcmp(info[i].name, "grezzo") == 0) {
            found = true;
            CHECK_NEAR(info[i].size[0], 14.299311, 1e-6);
            CHECK_NEAR(info[i].size[1], 12.67439, 1e-6);
            CHECK_NEAR(info[i].size[2], 10, 1e-6);
            CHECK(strcmp(info[i].unit, "millimeter") == 0);
        }
    CHECK(found);
    free(info);
}

/* Reads a hand-written 3MF and expects a clean failure whose message contains want. */
static void expect_3mf_error(const char *xml, const char *entry, const char *want)
{
    tmp_begin();
    char p[512]; MeshList l; char unit[16]; Error e = {{0}};
    tmp_path(p, sizeof p, "bad.3mf");
    CHECK(mz_zip_add_mem_to_archive_file_in_place(p, entry, xml, strlen(xml), NULL, 0, MZ_DEFAULT_COMPRESSION));
    CHECK(!threemf_read(p, &l, unit, &e));
    CHECK(l.count == 0);
    CHECK_CONTAINS(e.msg, want);
    const char *f[] = { "bad.3mf" };
    tmp_end(f, 1);
}

#define OBJ_HEAD "<model unit=\"millimeter\"><resources><object id=\"1\" name=\"a\"><mesh><vertices>" \
    "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/></vertices>"
#define OBJ_TAIL "</mesh></object></resources>"

TEST(truncated_binary_stl_is_error)
{
    tmp_begin();
    char p[512], q[512]; Error e = {{0}}; Mesh m;
    tmp_path(p, sizeof p, "full.stl");
    tmp_path(q, sizeof q, "cut.stl");
    write_stl_plate(p, 5, 5, 1);
    FILE *in = fopen(p, "rb"), *out = fopen(q, "wb");
    unsigned char buf[200];
    size_t n = fread(buf, 1, sizeof buf, in);
    fwrite(buf, 1, n, out);
    fclose(in); fclose(out);
    CHECK(!stl_read(q, &m, &e));
    CHECK_CONTAINS(e.msg, "cut.stl");
    const char *f[] = { "full.stl", "cut.stl" };
    tmp_end(f, 2);
}

TEST(ascii_stl_bad_vertex_is_error)
{
    tmp_begin();
    char p[512]; Error e = {{0}}; Mesh m;
    tmp_path(p, sizeof p, "bad.stl");
    FILE *fp = fopen(p, "w");
    fputs("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 x 0\nvertex 0 1 0\n"
          "endloop\nendfacet\nendsolid t\n", fp);
    fclose(fp);
    CHECK(!stl_read(p, &m, &e));
    CHECK_CONTAINS(e.msg, "vertex");
    const char *f[] = { "bad.stl" };
    tmp_end(f, 1);
}

/* XML allows ' for quotes and white space around =, and names may hold entities and a > sign. */
TEST(threemf_attributes_in_any_valid_form)
{
    tmp_begin();
    char p[512]; MeshList l; char unit[16]; Error e = {{0}};
    tmp_path(p, sizeof p, "q.3mf");
    write_3mf(p, "<model unit='millimeter'><resources>\n"
                 "<object id = \"7\" name=\"a &amp; b > c\"><mesh><vertices>\n"
                 "<vertex x='0' y='0' z='0'/><vertex x = \"2.5\" y=\"0\" z=\"0\"/><vertex  z=\"1\"  y='3' x=\"0\" />\n"
                 "</vertices><triangles><triangle v1='0' v2 ='1' v3= '2'/></triangles></mesh></object>\n"
                 "</resources><build><item objectid='7'/></build></model>");
    bool ok = threemf_read(p, &l, unit, &e);
    if (!ok) fprintf(stderr, "%s\n", e.msg);
    CHECK(ok);
    if (ok) {
        CHECK(l.count == 1 && l.items[0].nv == 3 && l.items[0].nt == 1);
        CHECK(strcmp(l.items[0].name, "a & b > c") == 0);
        CHECK(strcmp(unit, "millimeter") == 0);
        double lo[3], hi[3];
        mesh_bounds(&l.items[0], lo, hi);
        CHECK_NEAR(hi[0], 2.5, 1e-12); CHECK_NEAR(hi[1], 3, 1e-12); CHECK_NEAR(hi[2], 1, 1e-12);
        meshlist_free(&l);
    }
    const char *f[] = { "q.3mf" };
    tmp_end(f, 1);
}

/* A coordinate or an index that is missing or is not a number is an error, not a silent zero. */
TEST(threemf_missing_or_bad_number_is_error)
{
    const char *tail = "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles>" OBJ_TAIL
                       "<build><item objectid=\"1\"/></build></model>";
    const char *heads[] = {
        "<vertex y=\"0\" z=\"0\"/>", "<vertex x=\"abc\" y=\"0\" z=\"0\"/>", "<vertex x=\"nan\" y=\"0\" z=\"0\"/>",
        "<vertex x=\"\" y=\"0\" z=\"0\"/>",
    };
    for (size_t i = 0; i < sizeof heads / sizeof *heads; i++) {
        char xml[1024];
        snprintf(xml, sizeof xml, "<model unit=\"millimeter\"><resources><object id=\"1\" name=\"a\"><mesh><vertices>"
                 "%s<vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/></vertices>%s", heads[i], tail);
        expect_3mf_error(xml, "3D/3dmodel.model", "<vertex> without valid x, y and z");
    }
    expect_3mf_error(OBJ_HEAD "<triangles><triangle v1=\"abc\" v2=\"1\" v3=\"2\"/></triangles>" OBJ_TAIL
                     "<build><item objectid=\"1\"/></build></model>", "3D/3dmodel.model", "<triangle> without valid");
    expect_3mf_error(OBJ_HEAD "<triangles><triangle v1=\"0\" v2=\"1.5\" v3=\"2\"/></triangles>" OBJ_TAIL
                     "<build><item objectid=\"1\"/></build></model>", "3D/3dmodel.model", "<triangle> without valid");
    expect_3mf_error(OBJ_HEAD "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles>" OBJ_TAIL
                     "<build><item/></build></model>", "3D/3dmodel.model", "no valid objectid");
}

/* The ASCII reader takes "vertex" as a keyword only, and a facet has three of them. */
TEST(ascii_stl_keyword_and_facet_size)
{
    tmp_begin();
    char p[512]; Error e = {{0}}; Mesh m;
    tmp_path(p, sizeof p, "a.stl");
    FILE *fp = fopen(p, "w");
    fputs("solid vertex_plate\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\n"
          "endloop\nendfacet\nendsolid vertex_plate\n", fp);
    fclose(fp);
    CHECK(stl_read(p, &m, &e));
    CHECK(m.nt == 1);
    mesh_free(&m);
    fp = fopen(p, "w");
    fputs("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 1 1 0\nvertex 0 1 0\n"
          "endloop\nendfacet\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\n"
          "endloop\nendfacet\nendsolid t\n", fp);
    fclose(fp);
    CHECK(!stl_read(p, &m, &e));
    CHECK_CONTAINS(e.msg, "exactly three vertices");
    const char *f[] = { "a.stl" };
    tmp_end(f, 1);
}

/* A coordinate that is not a finite, sensible number stops the job with a message that says so. */
TEST(model_with_a_wild_coordinate_is_error)
{
    tmp_begin();
    char sp[512], tp[512];
    tmp_path(sp, sizeof sp, "s.stl");
    tmp_path(tp, sizeof tp, "t.stl");
    write_stl_plate(tp, 60, 30, 3);
    double bad[2] = { NAN, 1e30 };
    for (int k = 0; k < 2; k++) {
        Mesh m = shape_plate(60, 30, 3, NULL, 0, 0);
        shape_add_caps(&m);
        m.v[m.nv - 1][0] = bad[k];                         /* a corner of the top face */
        Error e = {{0}};
        CHECK(stl_write(sp, &m, &e));
        mesh_free(&m);
        Config c;
        stl_config(&c, sp, tp);
        Models models; IssueList issues = {0};
        CHECK(!models_load(&c, &models, &issues, &e));
        CHECK_CONTAINS(e.msg, "stock body");
        CHECK_CONTAINS(e.msg, "not a sensible number");
        issues_free(&issues);
    }
    const char *f[] = { "s.stl", "t.stl" };
    tmp_end(f, 2);
}

TEST(inspect_accepts_upper_case_extensions)
{
    tmp_begin();
    char p[512];
    tmp_path(p, sizeof p, "UP.STL");
    write_stl_plate(p, 60, 30, 3);
    ObjectInfo *info; int n; Error e = {{0}};
    CHECK(models_inspect(p, &info, &n, &e));
    CHECK(n == 1);
    free(info);
    const char *f[] = { "UP.STL" };
    tmp_end(f, 1);
}

TEST(threemf_triangle_index_out_of_range_is_error)
{
    expect_3mf_error(OBJ_HEAD "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"9\"/></triangles>" OBJ_TAIL
                     "<build><item objectid=\"1\"/></build></model>", "3D/3dmodel.model", "invalid vertex index");
}

TEST(threemf_unterminated_comment_is_error)
{
    expect_3mf_error("<model unit=\"millimeter\"><!-- never closed", "3D/3dmodel.model", "comment");
}

TEST(threemf_trailing_bang_is_error)
{
    expect_3mf_error("<model unit=\"millimeter\"></model><!", "3D/3dmodel.model", "tag");
}

TEST(threemf_unterminated_tag_is_error)
{
    expect_3mf_error("<model unit=\"millimeter\"><resources><object id=\"1\" name=\"a\"><mesh><vertices>"
                     "<vertex x=\"1\" y=", "3D/3dmodel.model", "tag");
}

TEST(threemf_malformed_transform_is_error)
{
    expect_3mf_error(OBJ_HEAD "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles>" OBJ_TAIL
                     "<build><item objectid=\"1\" transform=\"1 0 0 0 1 0\"/></build></model>",
                     "3D/3dmodel.model", "transform");
}

TEST(threemf_unknown_unit_is_error)
{
    tmp_begin();
    char p[512]; Config c = fusion_config(); Models m; IssueList is = {0}; Error e = {{0}};
    tmp_path(p, sizeof p, "u.3mf");
    write_3mf(p, "<model unit=\"furlong\"><resources><object id=\"1\" name=\"a\"><mesh><vertices>"
                 "<vertex x=\"0\" y=\"0\" z=\"0\"/><vertex x=\"1\" y=\"0\" z=\"0\"/><vertex x=\"0\" y=\"1\" z=\"0\"/>"
                 "</vertices><triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles></mesh></object>"
                 "</resources><build><item objectid=\"1\"/></build></model>");
    snprintf(c.file, sizeof c.file, "%s", p);
    snprintf(c.stock, sizeof c.stock, "a");
    snprintf(c.target, sizeof c.target, "a");
    c.fixture_count = 0;
    CHECK(!models_load(&c, &m, &is, &e));
    CHECK_CONTAINS(e.msg, "furlong");
    issues_free(&is);
    const char *f[] = { "u.3mf" };
    tmp_end(f, 1);
}

TEST(threemf_without_model_part_is_error)
{
    expect_3mf_error("<model/>", "other.xml", "3dmodel.model");
}

TEST(threemf_item_with_unknown_object_is_error)
{
    expect_3mf_error(OBJ_HEAD "<triangles><triangle v1=\"0\" v2=\"1\" v3=\"2\"/></triangles>" OBJ_TAIL
                     "<build><item objectid=\"42\"/></build></model>", "3D/3dmodel.model", "unknown object 42");
}

TEST(missing_3mf_reports_path)
{
    MeshList l; char unit[16]; Error e = {{0}};
    CHECK(!threemf_read("/nonexistent/dir/p.3mf", &l, unit, &e));
    CHECK_CONTAINS(e.msg, "/nonexistent/dir/p.3mf");
}

static void check_thickness_warns(double t, bool warns)
{
    tmp_begin();
    char p[512]; Error e; IssueList is = {0}; Models m; Config c;
    tmp_path(p, sizeof p, "s.stl");
    write_stl_plate(p, 30, 20, t);
    stl_config(&c, p, p);
    CHECK(models_load(&c, &m, &is, &e));
    CHECK((is.count == 1) == warns);
    if (warns && is.count == 1) CHECK_CONTAINS(is.items[0].message, "models.units");
    models_free(&m); issues_free(&is);
    const char *f[] = { "s.stl" };
    tmp_end(f, 1);
}

TEST(thickness_warning_boundaries)
{
    check_thickness_warns(0.15, true);
    check_thickness_warns(0.25, false);
    check_thickness_warns(40, false);
    check_thickness_warns(60, true);
}

TEST(large_flat_stock_does_not_warn)
{
    tmp_begin();
    char p[512]; Error e; IssueList is = {0}; Models m; Config c;
    tmp_path(p, sizeof p, "s.stl");
    write_stl_plate(p, 4000, 100, 10);
    stl_config(&c, p, p);
    CHECK(models_load(&c, &m, &is, &e));
    CHECK(is.count == 0);
    models_free(&m); issues_free(&is);
    const char *f[] = { "s.stl" };
    tmp_end(f, 1);
}

int main(void)
{
    RUN(glob_patterns_match_whole_names);
    RUN(stl_binary_round_trip);
    RUN(stl_ascii_is_read);
    RUN(fusion_3mf_has_three_named_bodies);
    RUN(item_transform_is_applied);
    RUN(components_object_is_error);
    RUN(models_from_3mf_by_name);
    RUN(unknown_name_lists_available);
    RUN(stock_top_is_z_zero);
    RUN(z_zero_bottom_and_model);
    RUN(origin_offset_shifts_xy);
    RUN(up_axis_y);
    RUN(units_cm_scales_by_ten);
    RUN(implausible_thickness_warns_about_units);
    RUN(missing_stl_reports_resolved_path);
    RUN(inspect_lists_names_and_sizes);
    RUN(truncated_binary_stl_is_error);
    RUN(ascii_stl_bad_vertex_is_error);
    RUN(threemf_attributes_in_any_valid_form);
    RUN(threemf_missing_or_bad_number_is_error);
    RUN(ascii_stl_keyword_and_facet_size);
    RUN(model_with_a_wild_coordinate_is_error);
    RUN(inspect_accepts_upper_case_extensions);
    RUN(threemf_triangle_index_out_of_range_is_error);
    RUN(threemf_unterminated_comment_is_error);
    RUN(threemf_trailing_bang_is_error);
    RUN(threemf_unterminated_tag_is_error);
    RUN(threemf_malformed_transform_is_error);
    RUN(threemf_unknown_unit_is_error);
    RUN(threemf_without_model_part_is_error);
    RUN(threemf_item_with_unknown_object_is_error);
    RUN(missing_3mf_reports_path);
    RUN(thickness_warning_boundaries);
    RUN(large_flat_stock_does_not_warn);
    TEST_MAIN_END;
}
