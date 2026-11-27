#ifndef GCODER_LAYERS_H
#define GCODER_LAYERS_H

#include "config.h"
#include "mesh.h"
#include "shape.h"

/* The part as a stack of horizontal slabs, each with a constant XY section for stock and target. */
typedef struct {
    double z_top, z_bottom;
    Shape stock, target;          /* sections at the layer's mid height */
    Shape removal;                /* stock - target, opened by tolerance / 2 (thinner than tolerance is noise) */
    Shape keepout;                /* union of the target sections of this layer and all layers above */
} Layer;
/* A difference between stock and target too thin to be cut as a feature, with the warning it got. */
typedef struct {
    Shape region;
    double z_bottom;              /* bottom of its layer */
    int issue;                    /* index of its "ignored_difference" warning in the issue list */
} IgnoredPiece;
typedef struct {
    Layer *items; int count;      /* top to bottom */
    double stock_top, stock_bottom;
    IgnoredPiece *ignored; int ignored_count;   /* empty when layers_build got no issue list */
} Layers;

/* Checks that all bodies are 2.5D, cut at every distinct vertex Z, and derives the removal regions.
   Each role may hold several bodies: each body is sectioned on its own and the sections of a role
   are united. Errors: not 2.5D, a section that is not closed, target material above, below or
   outside the stock (Z compared within tolerance), a target that does not reach the stock bottom, an
   undercut (a layer wider than the one below it) in either role. Differences thinner than
   tolerance are noise; each separate piece of more than 1e-3 mm2 dropped that way adds an
   "ignored_difference" warning to issues (may be NULL) and is kept in out->ignored, one warning for
   the pieces that share a place in several layers. On failure *out is empty. */
bool layers_build(const MeshList *stock, const MeshList *target, const Config *cfg, Layers *out,
                  IssueList *issues, Error *err);
void layers_free(Layers *l);

#endif
