#ifndef GCODER_STL_H
#define GCODER_STL_H

#include "mesh.h"

/* Binary or ASCII; the mesh name is the file stem. */
bool stl_read(const char *path, Mesh *out, Error *err);
/* Binary; used by tests. */
bool stl_write(const char *path, const Mesh *m, Error *err);
/* Writes the file stem of path (no directory, no extension) into out. */
void path_stem(const char *path, char *out, size_t size);

#endif
