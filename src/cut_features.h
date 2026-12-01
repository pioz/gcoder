#ifndef GCODER_CUT_FEATURES_H
#define GCODER_CUT_FEATURES_H

#include "config.h"
#include "layers.h"

typedef enum { FEAT_DRILL, FEAT_BORE, FEAT_CONTOUR, FEAT_POCKET, FEAT_SLOPE } FeatureKind;
typedef struct {
    FeatureKind kind;
    Shape region;                 /* material to remove (owned) */
    Shape keepout;                /* keepout of the feature's lowest layer (owned copy) */
    Shape stock;                  /* stock section of the feature's lowest layer (owned copy) */
    double z_top, z_bottom;       /* material extent, before through_extra */
    bool through;                 /* z_bottom is the stock bottom */
    bool outer;                   /* region reaches the outside of the stock */
    double cx, cy;                /* circle centre for drill/bore, region centroid otherwise */
    double diameter;              /* drill/bore only, else 0 */
    const SlopeSurface *surface;       /* slope only: the sloped surface, owned by the Layers */
} Feature;
typedef struct { Feature *items; int count, cap; } FeatureList;

/* With a 3D stock (layers->stock_is_3d) a feature's Z range is that of the material to cut in its
   region, and `through` means the target has nothing under it at any height: the cut ends
   through_extra below the lowest material, wherever the stock's own bottom is.

   Turns the layers' removal regions into features, and each sloped surface into a slope: its
   region is the surface's footprint on the stock, z_top the top of the surface and z_bottom its
   lowest point, its keepout the target material that stands above that lowest point around it.
   Slopes point into `layers`, which must outlive the list. Errors: a circular hole smaller than the
   tool, a feature deeper than the flute length. On failure *out is empty. */
bool features_find(const Layers *layers, const Config *cfg, FeatureList *out, Error *err);
const char *feature_kind_name(FeatureKind k);     /* "drill" "bore" "contour" "pocket" "slope" */
void features_free(FeatureList *f);

#endif
