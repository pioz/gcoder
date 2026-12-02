#ifndef GCODER_HEIGHTMAP_H
#define GCODER_HEIGHTMAP_H

#include "layers.h"

#include <math.h>
#include <stddef.h>

/* Height maps: the top surface of a body on a grid of cells, built from its layers. The stock's map
   is what the simulation cuts; the target's is what the result is compared with. */

/* The grid cell for a tool: tool_diameter / 40, clamped to [0.02, 0.05] mm. */
double heightmap_cell(double tool_diameter);
typedef struct { double x0, y0, cell; int nx, ny; } Grid;   /* cell (ix, iy) centre = x0 + (ix + 0.5) * cell, same for y */
/* The hollows of a 3D stock: per cell, the Z ranges under its top where there is no material, from
   the top down. Shared by the maps copied from the stock's (counted in refs), never changed. */
typedef struct { float top, bottom; int next; } Gap;      /* next: the gap below in the same cell, or -1;
                                                             bottom -INFINITY: nothing further down */
typedef struct { int *first; Gap *items; int count, cap; int refs; } Voids;   /* first: per cell, or -1 */

typedef struct {
    Grid grid;                    /* stock XY bounds + (tool radius + 2.0 mm) margin, cell = heightmap_cell(2 * tool radius) */
    float floor;                  /* "no material" value: stock_bottom - 1.0 */
    float *h;                     /* top surface Z per cell, row-major: h[iy * nx + ix] */
    Voids *voids;                 /* NULL for a solid stock. When a cut reaches the top of a gap, the
                                     surface drops to the gap's bottom: the next material down, or none */
} HeightMap;

/* Number of cells heightmap_from_layers allocates for these layers and tool radius (the same
   computation, so a size guard cannot drift from the allocation). */
double heightmap_cell_count(const Layers *layers, double tool_radius);

/* Each cell: z_top of the highest layer whose stock (or target) section contains the cell centre,
   else floor. The stock map of a 3D stock also gets `voids`, from the layers that do not. In the
   target map a cell on a sloped surface is lowered to the surface's Z at its centre. *out is
   overwritten. */
void heightmap_from_layers(const Layers *layers, bool target, double tool_radius, HeightMap *out);
/* Independent check of the target map: rasterises `footprint` (the target bodies' own triangles
   projected on XY) on the map's grid and compares it with the cells above floor. True when they
   agree except along a rim one cell wide; otherwise false with the centre of a cell where they
   disagree in *x, *y. */
bool heightmap_matches_footprint(const HeightMap *target, const Shape *footprint, double *x, double *y);
void heightmap_copy(const HeightMap *src, HeightMap *dst);
void heightmap_free(HeightMap *h);

/* ---- cells ---- */

static inline size_t grid_cell_count(const Grid *g) { return (size_t)g->nx * (size_t)g->ny; }
static inline double grid_cell_x(const Grid *g, int ix) { return g->x0 + (ix + 0.5) * g->cell; }
static inline double grid_cell_y(const Grid *g, int iy) { return g->y0 + (iy + 0.5) * g->cell; }

/* First index whose cell centre is at or after coordinate v. */
static inline int grid_first_centre_at_or_after(double origin, double cell, double v)
{
    return (int)ceil((v - origin) / cell - 0.5);
}

/* Last index whose cell centre is at or before coordinate v. */
static inline int grid_last_centre_at_or_before(double origin, double cell, double v)
{
    return (int)floor((v - origin) / cell - 0.5);
}

#endif
