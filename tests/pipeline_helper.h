#ifndef GCODER_TEST_PIPELINE_HELPER_H
#define GCODER_TEST_PIPELINE_HELPER_H

/* Test meshes and the generator chain (layers, features, order, toolpath, gcode, parse) for tests.
   Functions are static inline so that a test file may use only some of them. */

#include "cut_features.h"
#include "gcode.h"
#include "layers.h"
#include "shapes.h"
#include "toolpath.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* A 2 mm tool and the config defaults. */
static inline Config make_cfg(void)
{
    Config c;
    memset(&c, 0, sizeof c);
    c.tool_diameter = 2.0;
    c.flute_length = 8.0;
    c.spindle_rpm = 18000;
    c.feed_xy = 300; c.feed_z = 100; c.rapid_rate = 1500;
    c.depth_per_pass = 0.5;
    c.through_extra = 0.3;
    c.stepover = 0.4;
    c.direction = DIR_CLIMB;
    c.safe_clearance = 5.0;
    c.fixture_clearance = 1.0;
    c.tolerance = 0.05;
    c.max_residue = 0.5;
    return c;
}

/* ---- meshes ---- */

static inline void reverse_loop(Loop *l)
{
    for (int a = 0, b = l->n - 1; a < b; a++, b--)
        for (int k = 0; k < 2; k++) { double t = l->xy[2 * a + k]; l->xy[2 * a + k] = l->xy[2 * b + k]; l->xy[2 * b + k] = t; }
}

static inline void add_rect_hole(Mesh *m, double x0, double y0, double x1, double y1, double z0, double z1)
{
    Loop l = loop_rect(x0, y0, x1, y1);
    reverse_loop(&l);
    shape_add_walls(m, l, z0, z1);
    loop_free(&l);
}

static inline void add_circle_hole(Mesh *m, double x, double y, double d, double z0, double z1)
{
    Loop l = loop_circle(x, y, d, 64);
    reverse_loop(&l);
    shape_add_walls(m, l, z0, z1);
    loop_free(&l);
}

static inline Mesh plate(void) { return shape_plate(60, 30, 3, NULL, 0, 0); }

/* The 60x30x3 plate with its 10x10 top-left corner cut away. */
static inline Mesh trimmed_plate(void)
{
    Mesh m;
    memset(&m, 0, sizeof m);
    double p[6][2] = { { 0, 0 }, { 60, 0 }, { 60, 30 }, { 10, 30 }, { 10, 20 }, { 0, 20 } };
    Loop l = { malloc(sizeof p), 6 };
    memcpy(l.xy, p, sizeof p);
    shape_add_walls(&m, l, 0, 3);
    loop_free(&l);
    return m;
}

/* A closed box (walls and caps), so that its XY projection is not empty. */
static inline Mesh box(const char *name, double x0, double y0, double z0, double x1, double y1, double z1)
{
    Mesh m;
    memset(&m, 0, sizeof m);
    snprintf(m.name, sizeof m.name, "%s", name);
    Loop l = loop_rect(x0, y0, x1, y1);
    shape_add_walls(&m, l, z0, z1);
    loop_free(&l);
    m.v = realloc(m.v, (size_t)(m.nv + 8) * sizeof *m.v);
    m.t = realloc(m.t, (size_t)(m.nt + 4) * sizeof *m.t);
    if (!m.v || !m.t) abort();
    int b = m.nv;
    double cap[8][3] = { { x0, y0, z1 }, { x1, y0, z1 }, { x1, y1, z1 }, { x0, y1, z1 },
                         { x0, y0, z0 }, { x1, y0, z0 }, { x1, y1, z0 }, { x0, y1, z0 } };
    memcpy(m.v[b], cap, sizeof cap);
    m.nv += 8;
    int tris[4][3] = { { b, b + 1, b + 2 }, { b, b + 2, b + 3 }, { b + 4, b + 6, b + 5 }, { b + 4, b + 7, b + 6 } };
    memcpy(m.t[m.nt], tris, sizeof tris);
    m.nt += 4;
    return m;
}

/* ---- pipeline ---- */

typedef struct {
    Layers layers;
    FeatureList features;         /* in cutting order */
    Toolpath toolpath;
    StrBuf gcode;
    SegmentList segments;
    IssueList issues;             /* toolpath issues; callers append verification issues */
    bool ok;                      /* false: a stage failed and err says why */
    Error err;
} Case;

/* Zeroes the stock at its top (both meshes are translated in place), then layers, features, order
   and toolpath. fixtures may be NULL. */
static inline bool case_plan(Mesh *stock, Mesh *target, const MeshList *fixtures, const Config *cfg, Case *c)
{
    memset(c, 0, sizeof *c);
    MeshList none = { 0 };
    double lo[3], hi[3];
    mesh_bounds(stock, lo, hi);
    shape_translate(stock, 0, 0, -hi[2]);
    shape_translate(target, 0, 0, -hi[2]);
    c->ok = layers_build_one(stock, target, cfg, &c->layers, &c->err)
         && features_find(&c->layers, cfg, &c->features, &c->err);
    if (c->ok) {
        features_order(&c->features, cfg);
        c->ok = features_settle(&c->layers, &c->features, cfg, &c->err);
        if (!c->ok) return false;
        c->ok = toolpath_build(&c->layers, &c->features, fixtures ? fixtures : &none, cfg, &c->toolpath,
                               &c->issues, &c->err);
    }
    return c->ok;
}

/* Writes the toolpath as gcode and parses it back into segments. */
static inline bool case_write(Case *c, const Config *cfg)
{
    gcode_write(&c->toolpath, &c->features, cfg, &c->gcode);
    c->ok = gcode_parse(c->gcode.data, cfg->rapid_rate, &c->segments, &c->err);
    return c->ok;
}

static inline Case run_case(Mesh *stock, Mesh *target, const MeshList *fixtures, const Config *cfg)
{
    Case c;
    if (case_plan(stock, target, fixtures, cfg, &c)) case_write(&c, cfg);
    return c;
}

static inline void case_free(Case *c)
{
    segments_free(&c->segments);
    sb_free(&c->gcode);
    toolpath_free(&c->toolpath);
    features_free(&c->features);
    layers_free(&c->layers);
    issues_free(&c->issues);
}

#endif
