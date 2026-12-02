#ifndef GCODER_TOOLPATH_H
#define GCODER_TOOLPATH_H

#include "config.h"
#include "cut_features.h"
#include "layers.h"
#include "mesh.h"

typedef enum { MOVE_RAPID, MOVE_FEED, MOVE_ARC_CW, MOVE_ARC_CCW } MoveKind;
typedef struct {
    MoveKind kind;
    double x, y, z;               /* end point */
    double i, j;                  /* arc centre relative to the start point; 0 for lines */
    double feed;                  /* mm/min; 0 for rapids */
    int feature;                  /* index into the ordered FeatureList, -1 for travel */
} Move;
typedef struct { Move *items; int count, cap; double safe_z; } Toolpath;

/* Sorts in place: drill, bore, pocket, slope, inner contour, outer contour; nearest neighbour by (cx, cy)
   from (0, 0) inside each group. A feature that starts at or below another's bottom and whose
   region, grown by tool diameter + 2 x tolerance (the reach of its cutter), meets the other's region
   is moved after it. */
void features_order(FeatureList *features, const Config *cfg);

/* Turns the ordered features into moves. The first move is a rapid to (0, 0, safe_z); every rapid
   that changes XY is at safe_z; the path ends at safe_z. A feature whose cutting moves come closer
   than tool radius + fixture_clearance to a fixture's footprint adds a "fixture_collision" error to
   `issues` (one per feature and fixture); its moves are still generated. A fixture whose XY
   projection is (almost) empty, such as one exported as walls only, adds a "fixture_footprint"
   error. Fails only on invalid
   settings, leaving *out empty. */
bool toolpath_build(const Layers *layers, const FeatureList *ordered, const MeshList *fixtures,
                    const Config *cfg, Toolpath *out, IssueList *issues, Error *err);
void toolpath_free(Toolpath *tp);

/* Reports the differences too thin to cut (layers->ignored): one ISSUE_IGNORED_DIFFERENCE warning per
   group, inserted into `issues` at index `at` (where the warnings about the model go).
   A group is left out when the cutter takes its material anyway: every piece of it lies within tool
   radius + tolerance / 2 of feed moves that run at or below the bottom of the piece's layer. Such a
   piece is a thin film beside a real cut, not a change that went uncut. With tp NULL (nothing was
   planned) every group is reported.
   A 3D stock is different: two meshes of one curved face seldom share a tessellation, so it has
   hundreds of such films. They are not checked against the moves, and past MAX_IGNORED_WARNINGS they
   become a single warning, appended at the end and placed at the first of them. */
#define MAX_IGNORED_WARNINGS 10
void toolpath_report_ignored(const Layers *layers, const Toolpath *tp, const Config *cfg, IssueList *issues, int at);

#endif
