#ifndef GCODER_SIMULATE_H
#define GCODER_SIMULATE_H

#include "config.h"
#include "gcode.h"
#include "heightmap.h"

/* Material removal on height maps (heightmap.h): replays parsed gcode segments on the stock's map
   and compares the result with the target's. It uses nothing of how the moves were planned: only the
   segments, the two maps and the config. */

/* Lowers cells within tool_radius of the first `fraction` (0..1) of the segment to the tool tip Z,
   interpolated along the segment. Tip below stock_bottom (or exactly at it) writes `floor`. With
   h->voids, a tip that reaches a gap drops the cell to the gap's bottom.
   Returns true if a non-cutting segment touched material. */
bool sim_apply(HeightMap *h, const Segment *s, double fraction, double tool_radius, double stock_bottom);

/* Replays every segment on a copy of `stock` into *result (overwritten), then appends issues:
   - rapid_in_material (error, once);
   - deep_cut (error, once): a cutting move takes off more than cfg->depth_per_pass + tolerance of
     material at once, over an area at least three cells wide both ways (a film of stock thinner
     than that beside a cut is not a deep cut);
   - loose_piece (warning; the piece is removed from *result);
   - gouge (error): material below the target by more than tolerance, reaching farther than
     tolerance + cell / 2 into the target from where the target is lower;
   - leftover: material above the target by more than tolerance, measured per piece as the largest
     distance from it to where the tool could have been at that depth (cleared correctly, or air):
     ignored up to one cell, a warning up to cfg->max_residue + one cell, an error beyond.
   A target with a sloped surface has too many heights for exact distances everywhere: there the
   distances are exact up to max_residue + 3 cells and anything farther counts as out of reach. */
void sim_verify(const HeightMap *stock, const HeightMap *target, const SegmentList *segs,
                double stock_bottom, const Config *cfg, HeightMap *result, IssueList *issues);

/* Per-cell verdict on a surface (for instance part way through playback) with sim_verify's rules:
   material of loose pieces comes free (OK); GOUGED: every cell of a gouge component sim_verify counts as a
   gouge; LEFT: every cell of a leftover component it reports (warning or error). out: one SimClass per
   cell, nx * ny bytes, row-major. */
typedef enum { SIM_CLASS_OK, SIM_CLASS_LEFT, SIM_CLASS_GOUGED } SimClass;
void sim_classify(const HeightMap *surface, const HeightMap *target, double stock_bottom, const Config *cfg,
                  unsigned char *out);

#endif
