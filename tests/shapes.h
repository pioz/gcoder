#ifndef GCODER_TEST_SHAPES_H
#define GCODER_TEST_SHAPES_H

#include "layers.h"
#include "mesh.h"

/* Meshes made of side walls only (no caps): enough for sectioning and Z levels.
   Unrelated to src/shape.h. */
typedef struct { double *xy; int n; } Loop;     /* closed, implicit last to first */
Loop loop_rect(double x0, double y0, double x1, double y1);      /* counter-clockwise */
Loop loop_circle(double cx, double cy, double diameter, int segments);   /* counter-clockwise */
void loop_free(Loop *l);
/* Appends outward-facing walls for a counter-clockwise loop (clockwise loops are holes). */
void shape_add_walls(Mesh *m, Loop loop, double z0, double z1);
/* Lower-left at the origin, z from 0 to thickness; holes are {x, y, diameter}. */
Mesh shape_plate(double w, double d, double thickness, const double (*holes)[3], int nholes, int segments);
/* A plate like shape_plate's, closed, with a ramp cut into its top: over x0..x1 the top rises from
   z_low at the front edge (y = 0) to the full thickness at y = run. With x0 = 0 and x1 = w the ramp
   is open at both sides; otherwise a vertical wall stands at each side that is inside the plate. */
Mesh shape_ramp_plate(double w, double d, double thickness, double x0, double x1, double run, double z_low);
/* A plate w wide in X whose top follows a profile in the YZ plane: n points {y, z} from the front
   edge to the back edge, y increasing. Closed except for the bottom, which the sections do not need. */
Mesh shape_profile_plate(double w, const double (*profile)[2], int n);
void shape_translate(Mesh *m, double dx, double dy, double dz);
/* The 60 x 30 x 3 plate most tests cut, and holes for it: clockwise wall loops from z0 to z1. */
Mesh plate(void);
/* The same plate with one hole of diameter d at (x, y), its wall in `segs` chords. */
Mesh plate_with_hole(double x, double y, double d, int segs);
void add_rect_hole(Mesh *m, double x0, double y0, double x1, double y1, double z0, double z1);
void add_circle_hole(Mesh *m, double x, double y, double d, double z0, double z1);   /* 64 segments */
/* Adds horizontal caps at the bottom and the top of a wall mesh, filled from its sections just
   inside its Z range, so that its XY projection is its footprint (the ledges of a stepped body are
   not added). For bodies that must be closed solids: targets run through job_run, and fixtures.
   A mesh that already has a face that is not a wall is left as it is. */
void shape_add_caps(Mesh *m);
/* layers_build with one body per role, warnings dropped. */
bool layers_build_one(const Mesh *stock, const Mesh *target, const Config *cfg, Layers *out, Error *err);

#endif
