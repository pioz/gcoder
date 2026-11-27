#ifndef GCODER_MESH_H
#define GCODER_MESH_H

#include "util.h"

typedef struct {
    char name[128];
    double (*v)[3]; int nv;
    int (*t)[3]; int nt;
} Mesh;
typedef struct { Mesh *items; int count, cap; } MeshList;

/* Bounds of all vertices; zeros when the mesh is empty. */
void mesh_bounds(const Mesh *m, double min[3], double max[3]);
/* Bounds of all vertices of all meshes; zeros when there are none. */
void meshlist_bounds(const MeshList *l, double min[3], double max[3]);
/* Appends src's vertices and triangles to dst (dst's name is kept). */
void mesh_append(Mesh *dst, const Mesh *src);
void mesh_free(Mesh *m);
void meshlist_free(MeshList *l);

#endif
