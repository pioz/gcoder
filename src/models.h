#ifndef GCODER_MODELS_H
#define GCODER_MODELS_H

#include "config.h"
#include "mesh.h"

/* Every body matched by a role's name is kept on its own: overlapping bodies are sectioned one by
   one and their sections united, never merged into one mesh. A fixture body keeps its object name. */
typedef struct { MeshList stock, target, fixtures; } Models;

/* Loads the bodies named in cfg and moves them into machine coordinates (mm). */
bool models_load(const Config *cfg, Models *out, IssueList *issues, Error *err);
void models_free(Models *m);

/* Size is in the file's own unit; STL files report unit "unknown". */
typedef struct { char name[128]; double size[3]; char unit[16]; } ObjectInfo;
/* .3mf or .stl; the caller frees *out. */
bool models_inspect(const char *path, ObjectInfo **out, int *count, Error *err);

#endif
