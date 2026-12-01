#include "config.h"
#include "platform.h"

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <yaml.h>

#define CONFIG_PATH_MAX 4096

typedef struct {
    yaml_document_t *doc;
    const char *conf_dir;   /* directory of the config file, no trailing slash */
    Error *err;
} Ctx;

static bool key_is(const yaml_node_t *k, const char *s)
{
    return k->type == YAML_SCALAR_NODE && strcmp((const char *)k->data.scalar.value, s) == 0;
}

/* Rejects every key of the mapping that is not in allowed (NULL-terminated), and repeated keys. */
static bool check_keys(Ctx *c, yaml_node_t *map, const char *prefix, const char *const *allowed)
{
    for (yaml_node_pair_t *p = map->data.mapping.pairs.start; p < map->data.mapping.pairs.top; p++) {
        yaml_node_t *k = yaml_document_get_node(c->doc, p->key);
        for (yaml_node_pair_t *q = map->data.mapping.pairs.start; q < p && k->type == YAML_SCALAR_NODE; q++)
            if (key_is(yaml_document_get_node(c->doc, q->key), (const char *)k->data.scalar.value))
                return fail(c->err, "config: duplicate key '%s%s%s'", prefix, *prefix ? "." : "",
                            (const char *)k->data.scalar.value);
        bool ok = false;
        if (k->type == YAML_SCALAR_NODE)
            for (const char *const *a = allowed; *a; a++)
                if (key_is(k, *a)) { ok = true; break; }
        if (!ok)
            return fail(c->err, "config: unknown key '%s%s%s'", prefix, *prefix ? "." : "",
                        k->type == YAML_SCALAR_NODE ? (const char *)k->data.scalar.value : "?");
    }
    return true;
}

/* Returns the value node of key in map, or NULL. */
static yaml_node_t *node_at(Ctx *c, yaml_node_t *map, const char *key)
{
    if (!map) return NULL;
    for (yaml_node_pair_t *p = map->data.mapping.pairs.start; p < map->data.mapping.pairs.top; p++)
        if (key_is(yaml_document_get_node(c->doc, p->key), key))
            return yaml_document_get_node(c->doc, p->value);
    return NULL;
}

/* Section mapping under root (NULL when absent); sets *bad when present but not a mapping. */
static yaml_node_t *section(Ctx *c, yaml_node_t *root, const char *name, bool *ok)
{
    yaml_node_t *n = node_at(c, root, name);
    if (n && n->type != YAML_MAPPING_NODE) { *ok = fail(c->err, "config: '%s' must be a mapping", name); return NULL; }
    return n;
}

static bool get_string(Ctx *c, yaml_node_t *map, const char *sect, const char *key, char *out, size_t sz, bool *found)
{
    yaml_node_t *n = node_at(c, map, key);
    if (found) *found = n != NULL;
    if (!n) return true;
    if (n->type != YAML_SCALAR_NODE)
        return fail(c->err, "config: '%s.%s' must be a string", sect, key);
    if (n->data.scalar.length >= sz)
        return fail(c->err, "config: '%s.%s' is too long", sect, key);
    snprintf(out, sz, "%s", (const char *)n->data.scalar.value);
    return true;
}

static bool parse_double(const yaml_node_t *n, double *out)
{
    if (n->type != YAML_SCALAR_NODE) return false;
    const char *s = (const char *)n->data.scalar.value;
    char *end;
    errno = 0;
    double v = strtod(s, &end);
    if (end == s || *end || errno || v != v || v > 1e300 || v < -1e300) return false;
    *out = v;
    return true;
}

typedef enum { NUM_ANY, NUM_POSITIVE, NUM_NONNEG, NUM_FRACTION } NumRule;

static bool check_rule(NumRule r, double v)
{
    switch (r) {
    case NUM_POSITIVE: return v > 0;
    case NUM_NONNEG: return v >= 0;
    case NUM_FRACTION: return v > 0 && v <= 1;
    default: return true;
    }
}

static const char *rule_text(NumRule r)
{
    switch (r) {
    case NUM_POSITIVE: return "a number greater than 0";
    case NUM_NONNEG: return "a number >= 0";
    case NUM_FRACTION: return "a number in (0, 1]";
    default: return "a number";
    }
}

static bool get_double(Ctx *c, yaml_node_t *map, const char *sect, const char *key, NumRule rule, double *out, bool *found)
{
    yaml_node_t *n = node_at(c, map, key);
    if (found) *found = n != NULL;
    if (!n) return true;
    double v;
    if (!parse_double(n, &v) || !check_rule(rule, v))
        return fail(c->err, "config: '%s.%s' must be %s", sect, key, rule_text(rule));
    *out = v;
    return true;
}

static bool get_enum(Ctx *c, yaml_node_t *map, const char *sect, const char *key,
                     const char *const *names, int n_names, int *out)
{
    yaml_node_t *n = node_at(c, map, key);
    if (!n) return true;
    if (n->type == YAML_SCALAR_NODE)
        for (int i = 0; i < n_names; i++)
            if (strcmp((const char *)n->data.scalar.value, names[i]) == 0) { *out = i; return true; }
    char list[128] = "";
    for (int i = 0; i < n_names; i++) {
        strcat(list, i ? " | " : "");
        strcat(list, names[i]);
    }
    return fail(c->err, "config: '%s.%s' must be one of: %s", sect, key, list);
}

/* A path of the config, made absolute against the config's directory. An error when it does not fit. */
static bool resolve_path(const Ctx *c, const char *key, const char *p, char *out, size_t sz)
{
    char norm[1024];
    int n = snprintf(norm, sizeof norm, "%s", p);
    if (n < 0 || (size_t)n >= sizeof norm) return fail(c->err, "config: '%s' is too long a path", key);
    path_normalize(norm);
    n = path_is_absolute(norm) ? snprintf(out, sz, "%s", norm) : snprintf(out, sz, "%s/%s", c->conf_dir, norm);
    if (n < 0 || (size_t)n >= sz) return fail(c->err, "config: '%s' is too long a path", key);
    return true;
}

static bool load_models(Ctx *c, yaml_node_t *root, Config *cfg)
{
    bool ok = true;
    yaml_node_t *m = section(c, root, "models", &ok);
    if (!ok) return false;
    if (!m) return fail(c->err, "config: missing required section 'models'");
    static const char *const keys[] = { "file", "stock", "target", "fixtures", "units", "up_axis", NULL };
    if (!check_keys(c, m, "models", keys)) return false;

    char buf[1024];
    bool has_file, has_stock, has_target;
    if (!get_string(c, m, "models", "file", buf, sizeof buf, &has_file)) return false;
    if (has_file && !resolve_path(c, "models.file", buf, cfg->file, sizeof cfg->file)) return false;
    if (!get_string(c, m, "models", "stock", buf, sizeof buf, &has_stock)) return false;
    if (!has_stock) return fail(c->err, "config: missing required key 'models.stock'");
    if (has_file) snprintf(cfg->stock, sizeof cfg->stock, "%s", buf);
    else if (!resolve_path(c, "models.stock", buf, cfg->stock, sizeof cfg->stock)) return false;
    if (!get_string(c, m, "models", "target", buf, sizeof buf, &has_target)) return false;
    if (!has_target) return fail(c->err, "config: missing required key 'models.target'");
    if (has_file) snprintf(cfg->target, sizeof cfg->target, "%s", buf);
    else if (!resolve_path(c, "models.target", buf, cfg->target, sizeof cfg->target)) return false;

    yaml_node_t *fx = node_at(c, m, "fixtures");
    if (fx) {
        yaml_node_t *items[17]; int n = 0;
        if (fx->type == YAML_SCALAR_NODE) items[n++] = fx;
        else if (fx->type == YAML_SEQUENCE_NODE) {
            for (yaml_node_item_t *i = fx->data.sequence.items.start; i < fx->data.sequence.items.top; i++) {
                if (n == 16) return fail(c->err, "config: 'models.fixtures' has more than 16 entries");
                items[n++] = yaml_document_get_node(c->doc, *i);
            }
        } else return fail(c->err, "config: 'models.fixtures' must be a name or a list of names");
        for (int i = 0; i < n; i++) {
            if (items[i]->type != YAML_SCALAR_NODE || items[i]->data.scalar.length >= sizeof buf)
                return fail(c->err, "config: 'models.fixtures' entries must be short strings");
            const char *s = (const char *)items[i]->data.scalar.value;
            if (has_file) snprintf(cfg->fixtures[i], sizeof cfg->fixtures[i], "%s", s);
            else if (!resolve_path(c, "models.fixtures", s, cfg->fixtures[i], sizeof cfg->fixtures[i])) return false;
        }
        cfg->fixture_count = n;
    }

    yaml_node_t *u = node_at(c, m, "units");
    if (u) {
        static const char *const names[] = { "mm", "cm", "m", "in" };
        static const double scale[] = { 1, 10, 1000, 25.4 };
        int idx = 0;
        if (!get_enum(c, m, "models", "units", names, 4, &idx)) return false;
        cfg->unit_scale = scale[idx];
    }
    int up = cfg->up_axis;
    static const char *const ups[] = { "z", "y" };
    if (!get_enum(c, m, "models", "up_axis", ups, 2, &up)) return false;
    cfg->up_axis = (UpAxis)up;
    return true;
}

static bool load_origin(Ctx *c, yaml_node_t *root, Config *cfg)
{
    bool ok = true;
    yaml_node_t *o = section(c, root, "origin", &ok);
    if (!ok) return false;
    if (!o) return true;
    static const char *const keys[] = { "offset", "z_zero", NULL };
    if (!check_keys(c, o, "origin", keys)) return false;
    yaml_node_t *off = node_at(c, o, "offset");
    if (off) {
        double v[2];
        bool good = off->type == YAML_SEQUENCE_NODE &&
                    off->data.sequence.items.top - off->data.sequence.items.start == 2;
        for (int i = 0; good && i < 2; i++)
            good = parse_double(yaml_document_get_node(c->doc, off->data.sequence.items.start[i]), &v[i]);
        if (!good) return fail(c->err, "config: 'origin.offset' must be a list of two numbers");
        cfg->offset_x = v[0]; cfg->offset_y = v[1];
    }
    static const char *const zs[] = { "stock_top", "stock_bottom", "model" };
    int z = cfg->z_zero;
    if (!get_enum(c, o, "origin", "z_zero", zs, 3, &z)) return false;
    cfg->z_zero = (ZZero)z;
    return true;
}

static bool load_tool(Ctx *c, yaml_node_t *root, Config *cfg)
{
    bool ok = true;
    yaml_node_t *t = section(c, root, "tool", &ok);
    if (!ok) return false;
    if (!t) return fail(c->err, "config: missing required key 'tool.diameter'");
    static const char *const keys[] = { "diameter", "flute_length", NULL };
    if (!check_keys(c, t, "tool", keys)) return false;
    bool found;
    if (!get_double(c, t, "tool", "diameter", NUM_POSITIVE, &cfg->tool_diameter, &found)) return false;
    if (!found) return fail(c->err, "config: missing required key 'tool.diameter'");
    return get_double(c, t, "tool", "flute_length", NUM_POSITIVE, &cfg->flute_length, NULL);
}

static bool load_machine(Ctx *c, yaml_node_t *root, Config *cfg)
{
    bool ok = true;
    yaml_node_t *m = section(c, root, "machine", &ok);
    if (!ok) return false;
    if (!m) return true;
    static const char *const keys[] = { "spindle_rpm", "spindle_delay", "feed_xy", "feed_z", "rapid_rate", NULL };
    if (!check_keys(c, m, "machine", keys)) return false;
    double rpm = cfg->spindle_rpm;
    bool found;
    if (!get_double(c, m, "machine", "spindle_rpm", NUM_POSITIVE, &rpm, &found)) return false;
    if (found) {
        if (rpm > INT_MAX || rpm != (int)rpm)
            return fail(c->err, "config: 'machine.spindle_rpm' must be a whole number");
        cfg->spindle_rpm = (int)rpm;
    }
    return get_double(c, m, "machine", "feed_xy", NUM_POSITIVE, &cfg->feed_xy, NULL)
        && get_double(c, m, "machine", "feed_z", NUM_POSITIVE, &cfg->feed_z, NULL)
        && get_double(c, m, "machine", "rapid_rate", NUM_POSITIVE, &cfg->rapid_rate, NULL)
        && get_double(c, m, "machine", "spindle_delay", NUM_NONNEG, &cfg->spindle_delay, NULL);
}

static bool load_cut(Ctx *c, yaml_node_t *root, Config *cfg, bool *has_residue)
{
    bool ok = true;
    yaml_node_t *k = section(c, root, "cut", &ok);
    if (!ok) return false;
    if (!k) return true;
    static const char *const keys[] = { "depth_per_pass", "through_extra", "stepover", "direction",
        "safe_clearance", "fixture_clearance", "tolerance", "max_residue", NULL };
    if (!check_keys(c, k, "cut", keys)) return false;
    static const char *const dirs[] = { "climb", "conventional" };
    int d = cfg->direction;
    if (!get_enum(c, k, "cut", "direction", dirs, 2, &d)) return false;
    cfg->direction = (Direction)d;
    /* both set how many passes there are: a value near zero would ask for millions */
    bool found_depth, found_step;
    if (!get_double(c, k, "cut", "depth_per_pass", NUM_POSITIVE, &cfg->depth_per_pass, &found_depth)) return false;
    if (found_depth && cfg->depth_per_pass < MIN_DEPTH_PER_PASS)
        return fail(c->err, "config: 'cut.depth_per_pass' must be at least %g", MIN_DEPTH_PER_PASS);
    if (!get_double(c, k, "cut", "stepover", NUM_FRACTION, &cfg->stepover, &found_step)) return false;
    if (found_step && cfg->stepover < MIN_STEPOVER)
        return fail(c->err, "config: 'cut.stepover' must be at least %g", MIN_STEPOVER);
    return get_double(c, k, "cut", "through_extra", NUM_NONNEG, &cfg->through_extra, NULL)
        && get_double(c, k, "cut", "safe_clearance", NUM_NONNEG, &cfg->safe_clearance, NULL)
        && get_double(c, k, "cut", "fixture_clearance", NUM_NONNEG, &cfg->fixture_clearance, NULL)
        && get_double(c, k, "cut", "tolerance", NUM_POSITIVE, &cfg->tolerance, NULL)
        && get_double(c, k, "cut", "max_residue", NUM_NONNEG, &cfg->max_residue, has_residue);
}

void config_default_output(const char *path, char *out, size_t sz)
{
    snprintf(out, sz, "%s", path);
    path_normalize(out);
    char *slash = strrchr(out, '/');
    char *dot = strrchr(out, '.');
    if (dot && (!slash || dot > slash + 1)) *dot = '\0';
    size_t n = strlen(out);
    snprintf(out + n, sz - n, ".nc");
}

static bool load_document(Ctx *c, const char *path, Config *cfg)
{
    yaml_node_t *root = yaml_document_get_root_node(c->doc);
    if (!root || root->type != YAML_MAPPING_NODE)
        return fail(c->err, "config: %s: top level must be a mapping", path);
    static const char *const keys[] = { "models", "origin", "tool", "machine", "cut", "output", NULL };
    if (!check_keys(c, root, "", keys)) return false;

    bool has_residue = false;
    if (!load_models(c, root, cfg) || !load_origin(c, root, cfg) || !load_tool(c, root, cfg)
        || !load_machine(c, root, cfg) || !load_cut(c, root, cfg, &has_residue))
        return false;
    if (!has_residue) cfg->max_residue = 0.25 * cfg->tool_diameter;

    yaml_node_t *out = node_at(c, root, "output");
    if (out) {
        char buf[1024];
        if (out->type != YAML_SCALAR_NODE || out->data.scalar.length >= sizeof buf)
            return fail(c->err, "config: 'output' must be a file path");
        snprintf(buf, sizeof buf, "%s", (const char *)out->data.scalar.value);
        if (!resolve_path(c, "output", buf, cfg->output, sizeof cfg->output)) return false;
    } else {
        config_default_output(path, cfg->output, sizeof cfg->output);
    }
    return true;
}

bool config_same_file(const char *a, const char *b)
{
    return path_same_file(a, b);
}

/* The program is written over the output and the output is removed when a job fails: it must not be
   the config file or a model file. */
static bool check_output(const Config *cfg, const char *config_abs, Error *err)
{
    if (config_same_file(cfg->output, config_abs))
        return fail(err, "config: 'output' (%s) is the config file itself", cfg->output);
    const char *models[3 + 16];
    int n = 0;
    if (cfg->file[0]) models[n++] = cfg->file;
    else {
        models[n++] = cfg->stock;
        models[n++] = cfg->target;
        for (int i = 0; i < cfg->fixture_count; i++) models[n++] = cfg->fixtures[i];
    }
    for (int i = 0; i < n; i++)
        if (config_same_file(cfg->output, models[i]))
            return fail(err, "config: 'output' (%s) is the model file %s", cfg->output, models[i]);
    return true;
}

bool config_load(const char *path, Config *out, Error *err)
{
    memset(out, 0, sizeof *out);
    out->unit_scale = 1.0;
    out->up_axis = UP_Z;
    out->z_zero = ZERO_MODEL;
    out->flute_length = 8.0;
    out->spindle_rpm = 10000;
    out->feed_xy = 300; out->feed_z = 100; out->rapid_rate = 1500;
    out->spindle_delay = 3.0;
    out->depth_per_pass = 0.5; out->through_extra = 0.3; out->stepover = 0.4;
    out->direction = DIR_CLIMB;
    out->safe_clearance = 5.0; out->fixture_clearance = 1.0; out->tolerance = 0.05;

    FILE *f = fopen(path, "rb");
    if (!f) return fail(err, "config: cannot open %s: %s", path, strerror(errno));

    /* Directory of the config file, made absolute so later chdir calls do not matter. */
    char abs[CONFIG_PATH_MAX], given[CONFIG_PATH_MAX / 2];
    snprintf(given, sizeof given, "%s", path);
    path_normalize(given);
    if (path_is_absolute(given)) snprintf(abs, sizeof abs, "%s", given);
    else {
        char cwd[CONFIG_PATH_MAX / 2];
        if (!path_cwd(cwd, sizeof cwd)) { fclose(f); return fail(err, "config: cannot get working directory"); }
        snprintf(abs, sizeof abs, "%s/%s", cwd, given);
    }
    char dir[CONFIG_PATH_MAX];
    snprintf(dir, sizeof dir, "%s", abs);
    char *slash = strrchr(dir, '/');
    if (slash && slash != dir) *slash = '\0';
    else if (slash) dir[0] = '\0';   /* config at filesystem root */

    yaml_parser_t parser;
    yaml_document_t doc;
    if (!yaml_parser_initialize(&parser)) { fclose(f); return fail(err, "config: out of memory"); }
    yaml_parser_set_input_file(&parser, f);
    if (!yaml_parser_load(&parser, &doc)) {
        fail(err, "config: %s: %s at line %zu", path,
             parser.problem ? parser.problem : "invalid YAML", parser.problem_mark.line + 1);
        yaml_parser_delete(&parser);
        fclose(f);
        return false;
    }
    Ctx c = { &doc, dir, err };
    bool ok = load_document(&c, path, out) && check_output(out, abs, err);
    yaml_document_delete(&doc);
    yaml_parser_delete(&parser);
    fclose(f);
    return ok;
}
