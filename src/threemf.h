#ifndef GCODER_THREEMF_H
#define GCODER_THREEMF_H

#include "mesh.h"

/* One Mesh per <object> referenced by a build item, item transforms applied.
   Coordinates stay in the file's unit, returned in unit (e.g. "millimeter"). */
bool threemf_read(const char *path, MeshList *out, char unit[16], Error *err);
/* Millimetres per 3MF unit name; false when unknown. */
bool threemf_unit_scale(const char *unit, double *mm);

#endif
