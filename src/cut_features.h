#ifndef GCODER_CUT_FEATURES_H
#define GCODER_CUT_FEATURES_H

#include "config.h"
#include "layers.h"

typedef enum { FEAT_DRILL, FEAT_BORE, FEAT_CONTOUR, FEAT_POCKET, FEAT_SLOPE } FeatureKind;
typedef struct {
    FeatureKind kind;
    Shape region;                 /* material to remove (owned) */
    Shape keepout;                /* keepout of the feature's lowest layer (owned copy) */
    Shape material;               /* where the stock is, around the cut (owned). Only a pocket reads it: its tool
                                     centre may stand outside it. The stock section of the pocket's lowest layer,
                                     or for a 3D stock its footprint less the round holes. */
    double z_top, z_bottom;       /* material extent, before through_extra */
    bool through;                 /* the cut goes all the way: z_bottom is the stock bottom (3D stock: see features_find) */
    bool outer;                   /* region reaches the outside of the stock */
    double cx, cy;                /* circle centre for drill/bore, region centroid otherwise */
    double diameter;              /* drill/bore only, else 0 */
    const SlopeSurface *surface;       /* slope only: the sloped surface, owned by the Layers */
} Feature;
typedef struct { Feature *items; int count, cap; } FeatureList;

/* Turns the layers' removal regions into features, and each sloped surface into a slope: its
   region is the surface's footprint on the stock, z_top the top of the surface and z_bottom its
   lowest point, its keepout the target material that stands above that lowest point around it.
   Slopes point into `layers`, which must outlive the list.
   With a 3D stock (layers->stock_is_3d) a feature's Z range is that of the material to cut in its
   region, and `through` means the target has nothing under it at any height: the cut ends
   through_extra below the lowest material, wherever the stock's own bottom is.
   Errors: a circular hole smaller than the tool; with a 2.5D stock, a feature deeper than the flute
   length (a 3D stock: features_settle). On failure *out is empty. */
bool features_find(const Layers *layers, const Config *cfg, FeatureList *out, Error *err);
/* For a 3D stock, once the features are in cutting order: where each one's passes start, and the
   flute-length check. The cutter reaches beyond a feature's region, into material that may stand
   higher than the region's own: the passes start at the top of whatever is still to be cut where
   the cutter can be, so that none takes more than depth_per_pass. Material an earlier feature has
   cleared away does not count. The flute must then cover from
   that top, or from the top of the target right beside the feature (the walls the tool runs along),
   down to the bottom of the cut. Does nothing for a 2.5D stock, where features_find has checked
   the flute against the stock top. */
bool features_settle(const Layers *layers, FeatureList *ordered, const Config *cfg, Error *err);
/* True when cutting the feature leaves nothing of the layer's material inside its region: a pocket,
   a drill or a hole that one helix clears, down to its bottom. A contour only cuts a kerf. */
bool feature_clears_layer(const Feature *f, const Layer *L, const Config *cfg);
const char *feature_kind_name(FeatureKind k);     /* "drill" "bore" "contour" "pocket" "slope" */
void features_free(FeatureList *f);

#endif
