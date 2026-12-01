#define _POSIX_C_SOURCE 200809L
#include "models.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MAX_COORDINATE 1e6        /* mm: a kilometre; nothing a mill holds is farther from the origin */

#include "stl.h"
#include "threemf.h"

static void scale_mesh(Mesh *m, double s)
{
    for (int i = 0; i < m->nv; i++)
        for (int k = 0; k < 3; k++) m->v[i][k] *= s;
}

static void up_y(Mesh *m)
{
    for (int i = 0; i < m->nv; i++) {
        double y = m->v[i][1], z = m->v[i][2];
        m->v[i][1] = -z;
        m->v[i][2] = y;
    }
}

static void translate(Mesh *m, double dx, double dy, double dz)
{
    for (int i = 0; i < m->nv; i++) {
        m->v[i][0] += dx; m->v[i][1] += dy; m->v[i][2] += dz;
    }
}

/* Adds a copy of every object of list matching glob to dst, one body each; returns the number matched. */
static int pick(const MeshList *list, const char *glob, MeshList *dst)
{
    int n = 0;
    for (int i = 0; i < list->count; i++) {
        if (!glob_match(glob, list->items[i].name)) continue;
        Mesh body;
        memset(&body, 0, sizeof body);
        snprintf(body.name, sizeof body.name, "%s", list->items[i].name);
        mesh_append(&body, &list->items[i]);
        LIST_PUSH(dst, body);
        n++;
    }
    return n;
}

static bool no_match(const MeshList *list, const char *role, const char *glob, Error *err)
{
    char names[400] = "";
    for (int i = 0; i < list->count; i++) {
        size_t l = strlen(names);
        snprintf(names + l, sizeof names - l, "%s\"%s\"", i ? ", " : "", list->items[i].name);
    }
    return fail(err, "no body matches %s \"%s\"; available: %s", role, glob, names);
}

static bool load_from_3mf(const Config *cfg, Models *out, double *scale, Error *err)
{
    MeshList all = {0};
    char unit[16];
    if (!threemf_read(cfg->file, &all, unit, err)) return false;
    if (!threemf_unit_scale(unit, scale)) {
        meshlist_free(&all);
        return fail(err, "%s: unknown 3MF unit \"%s\"", cfg->file, unit);
    }
    bool ok = true;
    if (pick(&all, cfg->stock, &out->stock) == 0) ok = no_match(&all, "stock", cfg->stock, err);
    if (ok && pick(&all, cfg->target, &out->target) == 0) ok = no_match(&all, "target", cfg->target, err);
    for (int i = 0; ok && i < cfg->fixture_count; i++)
        if (pick(&all, cfg->fixtures[i], &out->fixtures) == 0) ok = no_match(&all, "fixture", cfg->fixtures[i], err);
    meshlist_free(&all);
    return ok;
}

static bool load_from_stl(const Config *cfg, Models *out, Error *err)
{
    const char *paths[2 + 16];
    MeshList *roles[2 + 16];
    int n = 0;
    paths[n] = cfg->stock; roles[n++] = &out->stock;
    paths[n] = cfg->target; roles[n++] = &out->target;
    for (int i = 0; i < cfg->fixture_count; i++) { paths[n] = cfg->fixtures[i]; roles[n++] = &out->fixtures; }
    for (int i = 0; i < n; i++) {
        Mesh m;
        if (!stl_read(paths[i], &m, err)) return false;
        LIST_PUSH(roles[i], m);
    }
    return true;
}

bool models_load(const Config *cfg, Models *out, IssueList *issues, Error *err)
{
    memset(out, 0, sizeof *out);
    double scale = cfg->unit_scale;
    bool ok = cfg->file[0] ? load_from_3mf(cfg, out, &scale, err) : load_from_stl(cfg, out, err);
    if (!ok) { models_free(out); return false; }

    MeshList *roles[3] = { &out->stock, &out->target, &out->fixtures };
    for (int r = 0; r < 3; r++)
        for (int i = 0; i < roles[r]->count; i++) {
            Mesh *b = &roles[r]->items[i];
            scale_mesh(b, scale);
            if (cfg->up_axis == UP_Y) up_y(b);
            translate(b, -cfg->offset_x, -cfg->offset_y, 0);
        }

    /* A coordinate that is not a number, or is absurdly large, would only surface later as a
       baffling error, or not at all. */
    static const char *const role_names[3] = { "stock", "target", "fixture" };
    for (int r = 0; r < 3; r++)
        for (int i = 0; i < roles[r]->count; i++) {
            const Mesh *b = &roles[r]->items[i];
            for (int v = 0; v < b->nv; v++)
                for (int k = 0; k < 3; k++)
                    if (!isfinite(b->v[v][k]) || fabs(b->v[v][k]) > MAX_COORDINATE) {
                        fail(err, "%s body '%s' has a coordinate that is not a sensible number (%g)",
                             role_names[r], b->name, b->v[v][k]);
                        models_free(out);
                        return false;
                    }
        }

    double lo[3], hi[3];
    meshlist_bounds(&out->stock, lo, hi);
    double dz = 0;
    if (cfg->z_zero == ZERO_STOCK_TOP) dz = -hi[2];
    else if (cfg->z_zero == ZERO_STOCK_BOTTOM) dz = -lo[2];
    for (int r = 0; r < 3; r++)
        for (int i = 0; i < roles[r]->count; i++) translate(&roles[r]->items[i], 0, 0, dz);

    double thick = hi[2] - lo[2];
    if (thick < 0.2 || thick > 50)
        issue_add(issues, SEV_WARNING, "units", NULL,
                  "stock is %.3g mm thick after scaling, which is implausible; check models.units", thick);
    return true;
}

void models_free(Models *m)
{
    meshlist_free(&m->stock);
    meshlist_free(&m->target);
    meshlist_free(&m->fixtures);
}

/* Case-insensitive, for ASCII extensions. */
static bool same_extension(const char *a, const char *b)
{
    for (; *a && *b; a++, b++)
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
    return *a == *b;
}

bool models_inspect(const char *path, ObjectInfo **out, int *count, Error *err)
{
    *out = NULL;
    *count = 0;
    MeshList list = {0};
    char unit[16] = "unknown";
    size_t n = strlen(path);
    if (n >= 4 && same_extension(path + n - 4, ".3mf")) {
        if (!threemf_read(path, &list, unit, err)) return false;
    } else if (n >= 4 && same_extension(path + n - 4, ".stl")) {
        Mesh m;
        if (!stl_read(path, &m, err)) return false;
        LIST_PUSH(&list, m);
    } else return fail(err, "%s: expected a .3mf or .stl file", path);

    ObjectInfo *info = calloc((size_t)(list.count ? list.count : 1), sizeof *info);
    if (!info) abort();
    for (int i = 0; i < list.count; i++) {
        double lo[3], hi[3];
        mesh_bounds(&list.items[i], lo, hi);
        snprintf(info[i].name, sizeof info[i].name, "%s", list.items[i].name);
        for (int k = 0; k < 3; k++) info[i].size[k] = hi[k] - lo[k];
        snprintf(info[i].unit, sizeof info[i].unit, "%s", unit);
    }
    *out = info;
    *count = list.count;
    meshlist_free(&list);
    return true;
}
