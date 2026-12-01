#ifndef GCODER_SIMULATE_H
#define GCODER_SIMULATE_H

#include "config.h"
#include "gcode.h"
#include "layers.h"

/* Material removal on a grid of heights, independent of the generator: it replays parsed gcode
   segments and compares the result with the target. */

/* The grid cell for a tool: tool_diameter / 40, clamped to [0.02, 0.05] mm. */
double sim_cell(double tool_diameter);
typedef struct { double x0, y0, cell; int nx, ny; } Grid;   /* cell (ix, iy) centre = x0 + (ix + 0.5) * cell, same for y */
/* The hollows of a 3D stock: per cell, the Z ranges under its top where there is no material, from
   the top down. Shared by the maps copied from the stock's (counted in refs), never changed. */
typedef struct { float top, bottom; int next; } Gap;      /* next: the gap below in the same cell, or -1;
                                                             bottom -INFINITY: nothing further down */
typedef struct { int *first; Gap *items; int count, cap; int refs; } Voids;   /* first: per cell, or -1 */

typedef struct {
    Grid grid;                    /* stock XY bounds + (tool radius + 2.0 mm) margin, cell = sim_cell(2 * tool radius) */
    float floor;                  /* "no material" value: stock_bottom - 1.0 */
    float *h;                     /* top surface Z per cell, row-major: h[iy * nx + ix] */
    Voids *voids;                 /* NULL for a solid stock. When a cut reaches the top of a gap, the
                                     surface drops to the gap's bottom: the next material down, or none */
} HeightMap;

/* Number of cells heightmap_from_layers allocates for these layers and tool radius (the same
   computation, so a size guard cannot drift from the allocation). */
double sim_grid_cells(const Layers *layers, double tool_radius);

/* Each cell: z_top of the highest layer whose stock (or target) section contains the cell centre,
   else floor. The stock map of a 3D stock also gets `voids`, from the layers that do not. In the target map a cell on a sloped surface is lowered to the surface's Z at its
   centre. *out is overwritten. */
void heightmap_from_layers(const Layers *layers, bool target, double tool_radius, HeightMap *out);
/* Independent check of the target map: rasterises `footprint` (the target bodies' own triangles
   projected on XY) on the map's grid and compares it with the cells above floor. True when they
   agree except along a rim one cell wide; otherwise false with the centre of a cell where they
   disagree in *x, *y. */
bool heightmap_matches_footprint(const HeightMap *target, const Shape *footprint, double *x, double *y);
void heightmap_copy(const HeightMap *src, HeightMap *dst);
void heightmap_free(HeightMap *h);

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
