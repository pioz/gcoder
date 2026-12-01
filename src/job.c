#include "job.h"

#include <math.h>
#include <string.h>

static void release(Job *job)
{
    heightmap_free(&job->result_h);
    heightmap_free(&job->target_h);
    heightmap_free(&job->stock_h);
    segments_free(&job->segments);
    sb_free(&job->gcode);
    toolpath_free(&job->toolpath);
    features_free(&job->features);
    layers_free(&job->layers);
    models_free(&job->models);
    issues_free(&job->issues);
}

void job_free(Job *job) { release(job); }

static bool check_grid_size(const Job *job, Error *err)
{
    double cells = sim_grid_cells(&job->layers, tool_radius(&job->cfg));
    if (cells <= JOB_MAX_CELLS) return true;
    double lo[3], hi[3];
    meshlist_bounds(&job->models.stock, lo, hi);
    return fail(err, "the stock (%.1f x %.1f mm) is too large to verify: at a cell size of %.3f mm the "
                     "simulation needs %.0f cells, more than the limit of %.0f",
                hi[0] - lo[0], hi[1] - lo[1], sim_cell(job->cfg.tool_diameter), cells, JOB_MAX_CELLS);
}

/* The verifier's target map comes from the same layers as the toolpath, so a slicing mistake would
   pass verification: compare it with the target bodies' own triangles projected on XY. */
static bool check_target_map(const Job *job, Error *err)
{
    Shape foot = { 0 };
    for (int i = 0; i < job->models.target.count; i++) {
        Shape one, u;
        shape_from_triangles_xy(&job->models.target.items[i], &one);
        if (shape_area(&one) < 1e-3) {
            shape_free(&one);
            shape_free(&foot);
            return fail(err, "target body '%s' has no footprint; export it as a closed solid",
                        job->models.target.items[i].name);
        }
        shape_union(&foot, &one, &u);
        shape_free(&foot);
        shape_free(&one);
        foot = u;
    }
    double x = 0, y = 0;
    bool ok = heightmap_matches_footprint(&job->target_h, &foot, &x, &y);
    shape_free(&foot);
    if (!ok) return fail(err, "internal check failed: target slicing disagrees with the model near (%.3f, %.3f)", x, y);
    return true;
}

#define MAX_IGNORED_WARNINGS 10   /* more "ignored_difference" warnings than this collapse into one */

/* Two meshes of the same curved face seldom share a tessellation, and a 3D stock has many such faces:
   hundreds of films thinner than the tolerance. Past MAX_IGNORED_WARNINGS they become one warning,
   placed at the first. (A 2.5D stock keeps one warning per place.) */
static void collapse_ignored(IssueList *issues)
{
    int count = 0, first = -1;
    for (int i = 0; i < issues->count; i++)
        if (strcmp(issues->items[i].code, "ignored_difference") == 0) {
            if (first < 0) first = i;
            count++;
        }
    if (count <= MAX_IGNORED_WARNINGS) return;
    Issue keep = issues->items[first];
    int w = 0;
    for (int i = 0; i < issues->count; i++)
        if (strcmp(issues->items[i].code, "ignored_difference") != 0) issues->items[w++] = issues->items[i];
    issues->count = w;
    double at[2] = { keep.x, keep.y };
    issue_add(issues, SEV_WARNING, "ignored_difference", keep.has_location ? at : NULL,
              "%d differences thinner than the tolerance ignored (the first near (%.3f, %.3f))", count, keep.x, keep.y);
}

bool job_run(const char *config_path, Job *job, Error *err)
{
    memset(job, 0, sizeof *job);
    if (!config_load(config_path, &job->cfg, err)) {
        memset(&job->cfg, 0, sizeof job->cfg);
        return false;
    }
    const Config *cfg = &job->cfg;
    if (!models_load(cfg, &job->models, &job->issues, err)
        || !layers_build(&job->models.stock, &job->models.target, cfg, &job->layers, &job->issues, err)
        || !check_grid_size(job, err))
        goto failed;
    heightmap_from_layers(&job->layers, false, tool_radius(cfg), &job->stock_h);
    heightmap_from_layers(&job->layers, true, tool_radius(cfg), &job->target_h);
    if (!check_target_map(job, err) || !features_find(&job->layers, cfg, &job->features, err)) goto failed;
    if (job->features.count == 0) {
        if (job->layers.stock_is_3d) collapse_ignored(&job->issues);
        return true;
    }

    features_order(&job->features, cfg);
    if (!features_settle(&job->layers, &job->features, cfg, err)) goto failed;
    if (!toolpath_build(&job->layers, &job->features, &job->models.fixtures,
                        cfg, &job->toolpath, &job->issues, err))
        goto failed;
    /* With a 3D stock the films between two tessellations of a face are too many to check against
       the moves one by one; they are only counted. */
    if (!job->layers.stock_is_3d) toolpath_drop_cut_differences(&job->layers, &job->toolpath, cfg, &job->issues);
    else collapse_ignored(&job->issues);
    gcode_write(&job->toolpath, &job->features, cfg, &job->gcode);
    if (!gcode_parse(job->gcode.data, cfg->rapid_rate, &job->segments, err)) goto failed;

    sim_verify(&job->stock_h, &job->target_h, &job->segments, job->layers.stock_bottom, cfg,
               &job->result_h, &job->issues);
    return true;

failed:
    {
        /* the config and the warnings gathered so far outlive the failure */
        if (job->layers.stock_is_3d) collapse_ignored(&job->issues);
        Config keep = job->cfg;
        IssueList issues = job->issues;
        memset(&job->issues, 0, sizeof job->issues);
        release(job);
        memset(job, 0, sizeof *job);
        job->cfg = keep;
        job->issues = issues;
    }
    return false;
}

bool job_rejected(const Job *job) { return issues_have_error(&job->issues); }

double job_duration(const Job *job)
{
    return job->segments.count ? job->segments.items[job->segments.count - 1].t_end : 0;
}
