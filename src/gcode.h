#ifndef GCODER_GCODE_H
#define GCODER_GCODE_H

#include "config.h"
#include "cut_features.h"
#include "toolpath.h"

/* Writes the toolpath as GRBL gcode: comment header, "G21 G90 G17 G94", a retract to safe Z,
   M3 S<rpm>, G4 P<seconds> when cfg->spindle_delay is not 0 (GRBL does not wait for the spindle to
   reach its speed), the moves, a retract, M5, M2. Coordinates have three decimals; an axis word is left
   out when its rounded value is unchanged; F is written only when it changes. A rapid whose Z and XY
   both change is split so that the cutter never moves sideways below the higher Z. Appends to out.
   Feature comments use the index into `features` (0-based, as Move.feature). */
void gcode_write(const Toolpath *tp, const FeatureList *features, const Config *cfg, StrBuf *out);

typedef struct {
    double x0, y0, z0, x1, y1, z1;
    bool cutting;                 /* false for G0 */
    int line;                     /* 1-based gcode line */
    double t_end;                 /* cumulative seconds */
} Segment;
typedef struct { Segment *items; int count, cap; } SegmentList;

/* Parses exactly the dialect gcode_write produces (modal G0-G3, words X Y Z I J F S, G21 G90 G17
   G94 M3 M5 M2, G4 P<seconds>, parenthesised comments, blank lines). A dwell adds its seconds to
   the time of everything after it. Any other word is an error naming the line.
   The start position is (0, 0, Z of the first G0). Arcs become chords with at most 0.01 mm sagitta,
   Z interpolated linearly; zero-length moves yield no segment. Durations: length / feed for cutting
   moves, length / rapid_rate for rapids. *out is overwritten (empty on failure). */
bool gcode_parse(const char *text, double rapid_rate, SegmentList *out, Error *err);
void segments_free(SegmentList *l);

#endif
