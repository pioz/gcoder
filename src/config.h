#ifndef GCODER_CONFIG_H
#define GCODER_CONFIG_H

#include "util.h"

typedef enum { UP_Z, UP_Y } UpAxis;
typedef enum { ZERO_STOCK_TOP, ZERO_STOCK_BOTTOM, ZERO_MODEL } ZZero;
typedef enum { DIR_CLIMB, DIR_CONVENTIONAL } Direction;

typedef struct {
    char file[1024];              /* resolved 3MF path, "" when stock/target are STL paths */
    char stock[1024], target[1024];   /* body names, or resolved STL paths */
    char fixtures[16][1024]; int fixture_count;   /* name globs, or resolved STL paths */
    double unit_scale;            /* mm=1, cm=10, m=1000, in=25.4; default 1 */
    UpAxis up_axis;               /* default UP_Z */
    double offset_x, offset_y; ZZero z_zero;      /* defaults 0, 0, ZERO_MODEL */
    double tool_diameter, flute_length;           /* flute_length default 8.0 */
    int spindle_rpm; double feed_xy, feed_z, rapid_rate;   /* 10000, 300, 100, 1500 */
    double spindle_delay;         /* 3.0: seconds waited after the spindle starts; 0: no wait */
    double depth_per_pass, through_extra, stepover;        /* 0.5, 0.3, 0.4 */
    Direction direction;                                   /* DIR_CLIMB */
    double safe_clearance, fixture_clearance, tolerance;   /* 5.0, 1.0, 0.05 */
    double max_residue;           /* default 0.25 * tool_diameter */
    char output[1024];            /* default: config path with extension replaced by ".nc" */
} Config;

/* Errors: invalid YAML, unknown or repeated keys, invalid values, an output that is the config file
   or a model file. */
bool config_load(const char *path, Config *out, Error *err);
/* The output used when the config names none: the config path with its extension replaced by ".nc". */
void config_default_output(const char *config_path, char *out, size_t size);
/* Same path, or the same existing file by another path. */
bool config_same_file(const char *a, const char *b);
static inline double tool_radius(const Config *c) { return c->tool_diameter / 2; }

/* Radial precision of every finishing path (mm): never loosened. */
#define FINISH_PRECISION 0.005
#define MIN_DEPTH_PER_PASS 0.01    /* mm */
#define MIN_STEPOVER 0.01          /* fraction of the tool diameter */

#endif
