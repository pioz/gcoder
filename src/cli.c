#include "cli.h"
#include "platform.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static void usage(FILE *f)
{
    fputs("usage: gcoder <conf.yml> [--view] [--screenshot <png> --at <seconds>]\n"
          "       gcoder inspect <file.3mf|file.stl>\n"
          "       gcoder -h | --help\n", f);
}

/* Keep in sync with conf.yml.example: test_cli checks that every key of that file is listed here
   with the same default. */
static void help(FILE *f)
{
    fputs(
        "                      _\n"
        "   __ _  ___ ___   __| | ___ _ __\n"
        "  / _` |/ __/ _ \\ / _` |/ _ \\ '__|\n"
        " | (_| | (_| (_) | (_| |  __/ |\n"
        "  \\__, |\\___\\___/ \\__,_|\\___|_|\n"
        "  |___/     stock + part -> gcode\n"
        "\n",
        f);
    usage(f);
    fputs(
        "\n"
        "Plans the milling of a part from two models, the stock and the finished part, writes the\n"
        "GRBL gcode and verifies it by simulating it on the stock.\n"
        "\n"
        "Commands and options:\n"
        "  <conf.yml>              plan the job, verify it and write the gcode\n"
        "  --view                  then open the player: play/pause, timeline, speed, compare\n"
        "  --screenshot <png>      save a player image instead of opening the window\n"
        "  --at <seconds>          program time of the screenshot (only with --screenshot)\n"
        "  inspect <file>          list the bodies of a 3MF or STL: name, size, unit\n"
        "  -h, --help              show this help\n"
        "\n"
        "When the job is rejected, fails, has nothing to cut or cannot be written, an existing\n"
        "output file is removed so that a stale program is not left behind. If the config itself\n"
        "cannot be loaded its 'output' is unknown: the default output <conf>.nc is removed\n"
        "instead, and a file named by 'output' stays.\n"
        "\n"
        "Config file (YAML). Start from conf.yml.example. Lengths are in mm, feeds in mm/min;\n"
        "paths are relative to the config file; an unknown or repeated key is an error.\n"
        "\n"
        "models:\n"
        "  file               no default     a 3MF holding all the bodies; with it stock, target and\n"
        "                                    fixtures are body names (* and ? match several),\n"
        "                                    without it they are paths to STL files\n"
        "  stock              REQUIRED       the raw material, as it sits on the machine\n"
        "  target             REQUIRED       the finished part, in the same place inside the stock\n"
        "  fixtures           no default     one name or path, or a list of up to 16: clamps, screws\n"
        "                                    and anything else the tool must keep clear of\n"
        "  units              default mm     mm | cm | m | in: unit of STL files (a 3MF declares its own)\n"
        "  up_axis            default z      z | y: use y when the model was exported with Y up\n"
        "origin:\n"
        "  offset             default [0, 0] model X and Y that become machine X0 Y0\n"
        "  z_zero             default model  model | stock_top | stock_bottom: where Z0 is; model is\n"
        "                                    the design origin plane, the same origin X and Y use\n"
        "tool:\n"
        "  diameter           REQUIRED       diameter of the flat end mill, greater than 0\n"
        "  flute_length       default 8.0    usable cutting depth; a feature that needs more is an error\n"
        "machine:\n"
        "  spindle_rpm        default 10000  whole number, written as M3 S...\n"
        "  spindle_delay      default 3.0    seconds waited after M3 for the spindle to reach its speed; 0: no wait\n"
        "  feed_xy            default 300    feed for moves in the cutting plane\n"
        "  feed_z             default 100    feed for moves that go down\n"
        "  rapid_rate         default 1500   only for the time estimate; G0 runs at the machine's rate\n"
        "cut:\n"
        "  depth_per_pass     default 0.5    material removed per pass, at least 0.01\n"
        "  through_extra      default 0.3    how far through cuts go below the stock bottom, 0 or more\n"
        "  stepover           default 0.4    pocket stepover as a fraction of the tool diameter, 0.01 to 1\n"
        "  direction          default climb  climb | conventional\n"
        "  safe_clearance     default 5.0    travel height above the tallest of stock and fixtures\n"
        "  fixture_clearance  default 1.0    free space kept between the cutter and a fixture\n"
        "  tolerance          default 0.05   stock/target differences thinner than this are not cut\n"
        "  max_residue        default tool.diameter / 4\n"
        "                                    leftover material (typically in sharp inside corners) up\n"
        "                                    to this is a warning, beyond it an error\n"
        "output               default: the config path with the extension replaced by .nc\n",
        f);
}

static int inspect(const char *path, FILE *out, FILE *errout)
{
    ObjectInfo *objs = NULL;
    int n = 0;
    Error err = { { 0 } };
    if (!models_inspect(path, &objs, &n, &err)) {
        fprintf(errout, "error: %s\n", err.msg);
        return 1;
    }
    for (int i = 0; i < n; i++)
        fprintf(out, "%s  %.3f x %.3f x %.3f mm  unit: %s\n", objs[i].name, objs[i].size[0], objs[i].size[1],
                objs[i].size[2], objs[i].unit);
    free(objs);
    return 0;
}

static void print_feature(FILE *out, int index, const Feature *f)
{
    fprintf(out, "  %2d  %-7s X %8.3f  Y %8.3f  ", index, feature_kind_name(f->kind), print_mm(f->cx), print_mm(f->cy));
    if (f->kind == FEAT_DRILL || f->kind == FEAT_BORE) {
        fprintf(out, "diameter %.3f", f->diameter);
    } else {
        double lo[2], hi[2];
        shape_bounds(&f->region, lo, hi);
        fprintf(out, "size %.3f x %.3f", hi[0] - lo[0], hi[1] - lo[1]);
    }
    fprintf(out, "  Z %.3f..%.3f\n", print_mm(f->z_top), print_mm(f->z_bottom));
}

static void print_extent(FILE *out, const SegmentList *segs)
{
    double lo[3] = { INFINITY, INFINITY, INFINITY }, hi[3] = { -INFINITY, -INFINITY, -INFINITY };
    for (int i = 0; i < segs->count; i++) {
        const Segment *s = &segs->items[i];
        double p[2][3] = { { s->x0, s->y0, s->z0 }, { s->x1, s->y1, s->z1 } };
        for (int e = 0; e < 2; e++)
            for (int k = 0; k < 3; k++) { lo[k] = fmin(lo[k], p[e][k]); hi[k] = fmax(hi[k], p[e][k]); }
    }
    if (segs->count == 0) return;
    fprintf(out, "Extent: X %.3f..%.3f  Y %.3f..%.3f  Z %.3f..%.3f mm\n", print_mm(lo[0]), print_mm(hi[0]),
            print_mm(lo[1]), print_mm(hi[1]), print_mm(lo[2]), print_mm(hi[2]));
}

/* Removes a stale program. Only a file: `output` may name something else by mistake, a folder for one. */
static void remove_output(const char *path)
{
    if (path_is_file(path)) remove(path);
}

static void print_issues(FILE *out, const Job *job, Severity sev)
{
    for (int i = 0; i < job->issues.count; i++) {
        const Issue *is = &job->issues.items[i];
        if (is->severity != sev) continue;
        fprintf(out, "%s: %s", sev == SEV_ERROR ? "error" : "warning", is->message);
        if (is->has_location) fprintf(out, " (at X %.3f, Y %.3f)", print_mm(is->x), print_mm(is->y));
        fputc('\n', out);
    }
}

/* Writes <output>.tmp, then renames it over the output, so the output is always either the old
   program or the complete new one. */
static bool write_gcode(const Job *job, Error *err)
{
    char tmp[sizeof job->cfg.output + 8];
    snprintf(tmp, sizeof tmp, "%s.tmp", job->cfg.output);
    FILE *f = fopen(tmp, "wb");
    if (!f) return fail(err, "cannot write %s", job->cfg.output);
    bool ok = fwrite(job->gcode.data, 1, job->gcode.len, f) == job->gcode.len;
    ok = fflush(f) == 0 && ok;
    ok = fclose(f) == 0 && ok;
    ok = ok && file_replace(tmp, job->cfg.output);
    if (!ok) {
        remove(tmp);
        return fail(err, "cannot write %s", job->cfg.output);
    }
    return true;
}

int cli_main(int argc, char **argv, FILE *out, FILE *errout, ViewerFn viewer)
{
    if (argc < 2) { usage(errout); return 1; }
    /* help wins wherever it appears, whatever else is on the command line */
    for (int i = 1; i < argc; i++)
        if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) { help(out); return 0; }
    if (strcmp(argv[1], "inspect") == 0) {
        if (argc != 3) { usage(errout); return 1; }
        return inspect(argv[2], out, errout);
    }

    const char *config = argv[1], *shot = NULL;
    double shot_at = 0;
    bool view = false;
    bool have_at = false;
    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], "--view") == 0) view = true;
        else if (strcmp(argv[i], "--screenshot") == 0 && i + 1 < argc) { shot = argv[++i]; view = true; }
        else if (strcmp(argv[i], "--at") == 0 && i + 1 < argc) {
            char *end;
            shot_at = strtod(argv[++i], &end);
            have_at = true;
            if (end == argv[i] || *end || !(shot_at >= 0) || isinf(shot_at)) {
                fprintf(errout, "error: --at needs a time in seconds\n");
                return 1;
            }
        } else { fprintf(errout, "error: unknown argument '%s'\n", argv[i]); usage(errout); return 1; }
    }

    if (have_at && !shot) { fprintf(errout, "error: --at needs --screenshot\n"); usage(errout); return 1; }

    Job job;
    Error err = { { 0 } };
    if (!job_run(config, &job, &err)) {
        print_issues(out, &job, SEV_WARNING);     /* one of them may say why */
        fprintf(errout, "error: %s\n", err.msg);
        /* no stale program; when the config did not load its output is unknown: use the default */
        char output[sizeof job.cfg.output];
        if (job.cfg.output[0]) snprintf(output, sizeof output, "%s", job.cfg.output);
        else config_default_output(config, output, sizeof output);
        if (!path_same_file(output, config)) remove_output(output);
        job_free(&job);
        return 1;
    }

    int code = 0;
    if (job.features.count == 0) {
        remove_output(job.cfg.output);
        bool ignored = false;
        for (int i = 0; i < job.issues.count; i++)
            if (strcmp(job.issues.items[i].code, ISSUE_IGNORED_DIFFERENCE) == 0) ignored = true;
        fputs(ignored ? "Nothing to cut: every difference between stock and target is thinner than cut.tolerance.\n"
                      : "Nothing to cut: target matches stock.\n", out);
        print_issues(out, &job, SEV_WARNING);
        print_issues(out, &job, SEV_ERROR);
        code = job_rejected(&job) ? 1 : 0;
        job_free(&job);
        return code;
    }

    if (job.layers.stock_is_3d) fprintf(out, "3D stock: %d Z levels\n", job.layers.count);
    for (int i = 0; i < job.features.count; i++) print_feature(out, i, &job.features.items[i]);
    int secs = (int)lround(job_duration(&job));
    fprintf(out, "Estimated time: %d:%02d\n", secs / 60, secs % 60);
    print_extent(out, &job.segments);
    print_issues(out, &job, SEV_WARNING);
    if (job_rejected(&job)) {
        print_issues(out, &job, SEV_ERROR);
        remove_output(job.cfg.output);
        code = 1;
    } else if (!write_gcode(&job, &err)) {
        fprintf(errout, "error: %s\n", err.msg);
        remove_output(job.cfg.output);
        code = 1;
    } else {
        fprintf(out, "Wrote %s\n", job.cfg.output);
    }

    if (view) {
        int vc = viewer(&job, shot, shot_at);
        if (code == 0) code = vc;
    }
    job_free(&job);
    return code;
}
