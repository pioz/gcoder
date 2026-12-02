#ifndef GCODER_LAYERS_H
#define GCODER_LAYERS_H

#include "config.h"
#include "mesh.h"
#include "shape.h"

/* The part as a stack of horizontal slabs, each with a constant XY section for stock and target. */
typedef struct {
    double z_top, z_bottom;
    Shape stock, target;          /* sections at the layer's mid height */
    Shape cut;                    /* stock - target, opened by tolerance / 2 (thinner than tolerance is noise) */
    Shape removal;                /* where the tool has to clear this layer: `cut`, or more for a 3D stock (see Layers) */
    Shape keepout;                /* union of the target sections of this layer and all layers above (3D stock:
                                     within a few microns, see derive_cuts and OUTLINE_EPS in layers.c) */
} Layer;
/* One triangle of a sloped face, counter-clockwise seen from above. Its plane is
   z = p[0][2] + gx * (x - p[0][0]) + gy * (y - p[0][1]). */
typedef struct { double p[3][3]; double gx, gy; int body; } SlopeTri;   /* body: index of its target body */
/* A connected sloped part of the target's top surface: a ramp, a chamfer, a faceted curve. In the
   layers its region counts as target material up to z_max, so the 2.5D features stop there; the
   material between z_max and the surface is the job of a slope feature. */
typedef struct {
    SlopeTri *tri; int count;
    Shape region;                 /* XY projection of the triangles, less where the target stands above them */
    double z_min, z_max;          /* Z range of the triangles */
} SlopeSurface;

/* The Z of the surface's triangles at (x, y), whether or not the point is in its region; false when
   no triangle is there. */
bool surface_height_at(const SlopeSurface *s, double x, double y, double *z);
/* The lowest Z at which a flat tool of radius r centred at (cx, cy) touches the surface without
   cutting into it: the highest surface point under the tool's disc. -INFINITY when the disc is
   clear of the surface. */
double surface_tool_height(const SlopeSurface *s, double cx, double cy, double r);

/* A difference between stock and target too thin to be cut as a feature. Pieces at the same place
   in several layers are one group: they get one warning (see toolpath_report_ignored). */
typedef struct {
    Shape region;
    double z_bottom;              /* bottom of its layer */
    int group;                    /* 0 .. Layers.ignored_groups - 1, in the order the groups were found */
    double x, y, area;            /* centroid and area of the piece */
} IgnoredPiece;
/* What only a 3D stock has (Layers.stock_is_3d); empty otherwise. */
typedef struct {
    Shape through;                /* the cuts' footprint where the target has nothing at any height */
    Shape footprint;              /* union of the stock sections */
    double *ledges; int ledge_count;   /* the Z of the target's horizontal faces inside the stock, descending */
} Stock3D;
typedef struct {
    Layer *items; int count;      /* top to bottom */
    double stock_top, stock_bottom;
    IgnoredPiece *ignored; int ignored_count, ignored_groups;
    SlopeSurface *surfaces; int surface_count;       /* the target's sloped faces */
    /* A stock with sloped faces: a 3D body, such as a moulded part to be trimmed. Its sections change
       with Z, so material to cut is not found at every height of a cut. Each layer's `removal` is
       then every place with material to cut in this layer or in one below (the tool has to come down
       through it), plus stock3d.through at every layer. */
    bool stock_is_3d;
    Stock3D stock3d;
} Layers;

/* Checks the bodies, cuts them at every distinct vertex Z and derives the removal regions.
   The stock may be 2.5D (every face horizontal or vertical) or a 3D body with sloped faces. The
   sloped faces the target shares with the stock are left alone, whichever way they look. The
   target's other sloped faces must look up; they become out->surfaces, and the vertices lying on
   them add no Z level. A target face within about 0.6 degrees of vertical is a wall, and counts as
   target over its whole footprint.
   With a 2.5D stock neither body may have an undercut (a layer wider than the one below it). A 3D
   stock may have any; the error is then material to cut that lies under the target. A 3D layer's
   sections are the widest the body gets within the layer (top, middle and bottom united).
   Each role may hold several bodies: each body is sectioned on its own and the sections of a role
   are united. Where another target body stands on a sloped face, the face is not part of the surface.
   Errors: a sloped target face of its own that looks down, a section that is
   not closed, target material above, below or
   outside the stock (Z compared within tolerance), a target that does not reach the stock bottom, an
   undercut (a layer wider than the one below it) in either role. Differences thinner than
   tolerance are noise; each separate piece of more than 1e-3 mm2 dropped that way is kept in
   out->ignored, grouped with the pieces that share its place in other layers. `issues` (may be NULL)
   gets the warnings that are about the model alone. On failure *out is empty. */
bool layers_build(const MeshList *stock, const MeshList *target, const Config *cfg, Layers *out,
                  IssueList *issues, Error *err);
void layers_free(Layers *l);

#endif
