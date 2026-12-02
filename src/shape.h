#ifndef GCODER_SHAPE_H
#define GCODER_SHAPE_H

#include "mesh.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Planar geometry in millimetres (machine XY).

   Output parameters: every function that produces a list or a shape writes a fresh value into *out
   without reading or freeing what was there; the caller owns the result and releases it with the
   matching *_free. `out` may alias no input. */

typedef struct { double ax, ay, bx, by; } Seg2;
typedef struct { Seg2 *items; int count, cap; } SegList;
typedef struct { double *xy; int n; bool closed; } Polyline;   /* closed: implicit last to first */
typedef struct { Polyline *items; int count, cap; } PolylineList;

/* A region of the plane. Normalised: outer rings counter-clockwise, hole rings clockwise,
   no self-intersections, no repeated closing point. Shapes produced by the Clipper2 bridge list
   each outer ring followed by the holes directly inside it. */
typedef struct { double *xy; int n; } Ring;
typedef struct { Ring *items; int count, cap; } Shape;
typedef struct { Shape *items; int count, cap; } ShapeList;

/* pure C (shape.c) */

/* Triangle/plane intersections. A vertex exactly at z counts as above the plane, so faces lying in
   the plane contribute nothing and the segments of a closed mesh chain into closed loops.
   Zero-length intersections are dropped. */
void   mesh_section(const Mesh *m, double z, SegList *out);
double ring_area(const Ring *r);                                       /* signed: > 0 counter-clockwise */
double shape_area(const Shape *s);
bool   shape_is_empty(const Shape *s);
void   shape_bounds(const Shape *s, double min[2], double max[2]);    /* zeros when empty */
void   shape_centroid(const Shape *s, double c[2]);                    /* bounds centre when the area is 0 */
bool   shape_contains(const Shape *s, double x, double y);
double shape_boundary_distance(const Shape *s, double x, double y);    /* unsigned distance to the nearest edge */
/* Least-squares circle; true if the ring has >= 8 vertices, all within tol of it. */
bool   ring_fit_circle(const Ring *r, double tol, double *cx, double *cy, double *radius);
void   shape_copy(const Shape *src, Shape *dst);
void   shape_union_into(Shape *acc, const Shape *more);               /* acc becomes the union of the two */
void   shape_free(Shape *s);
double polyline_length(const Polyline *p);
void   seglist_free(SegList *l);
void   polylinelist_free(PolylineList *l);
void   shapelist_free(ShapeList *l);

/* Clipper2 bridge (clip.cpp). Integer coordinates at 1e5 units per mm. */

/* Chains the segments into loops, fills even-odd, normalises. Returns true when every chain closed on
   its own; false when at least one open chain had to be closed by a straight chord (the shape is
   still produced). */
bool shape_from_segments(const SegList *segs, Shape *out);
void shape_from_triangles_xy(const Mesh *m, Shape *out);               /* union of the projected triangles */
void shape_union(const Shape *a, const Shape *b, Shape *out);
void shape_difference(const Shape *a, const Shape *b, Shape *out);
void shape_intersection(const Shape *a, const Shape *b, Shape *out);
void shape_offset(const Shape *a, double delta, Shape *out);           /* round joins; negative shrinks */
/* Everything within r of at least one segment: the area swept by a disc of radius r. */
void shape_from_swept_segments(const SegList *segs, double r, Shape *out);
void shape_open(const Shape *a, double r, Shape *out);                 /* offset(-r) then offset(+r): drops slivers thinner than 2r */
void shape_split(const Shape *a, ShapeList *out);                      /* one Shape per outer ring, with its holes */
void shape_fill_holes(const Shape *a, Shape *out);                     /* outer rings only */
/* The same region with the vertices dropped that lie within eps of the line through their
   neighbours: the outline moves by at most eps. */
void shape_simplify(const Shape *a, double eps, Shape *out);
/* The boundary rings of `paths`, kept where they lie inside `clip`. A ring entirely inside comes back
   closed; otherwise open pieces, with pieces that meet at the ring's seam joined into one. Pieces
   follow their ring's direction. */
void shape_clip_rings(const Shape *paths, const Shape *clip, PolylineList *out);

#ifdef __cplusplus
}
#endif

#endif
