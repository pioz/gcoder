#include "mesh.h"

#include <string.h>

void mesh_bounds(const Mesh *m, double min[3], double max[3])
{
    for (int k = 0; k < 3; k++) { min[k] = 0; max[k] = 0; }
    for (int i = 0; i < m->nv; i++)
        for (int k = 0; k < 3; k++) {
            double c = m->v[i][k];
            if (i == 0 || c < min[k]) min[k] = c;
            if (i == 0 || c > max[k]) max[k] = c;
        }
}

void meshlist_bounds(const MeshList *l, double min[3], double max[3])
{
    bool any = false;
    for (int k = 0; k < 3; k++) { min[k] = 0; max[k] = 0; }
    for (int i = 0; i < l->count; i++) {
        if (l->items[i].nv == 0) continue;
        double lo[3], hi[3];
        mesh_bounds(&l->items[i], lo, hi);
        for (int k = 0; k < 3; k++) {
            if (!any || lo[k] < min[k]) min[k] = lo[k];
            if (!any || hi[k] > max[k]) max[k] = hi[k];
        }
        any = true;
    }
}

void mesh_append(Mesh *dst, const Mesh *src)
{
    if (src->nv == 0 && src->nt == 0) return;
    double (*v)[3] = realloc(dst->v, (size_t)(dst->nv + src->nv) * sizeof *v);
    if (!v && dst->nv + src->nv > 0) abort();
    dst->v = v;
    int (*t)[3] = realloc(dst->t, (size_t)(dst->nt + src->nt) * sizeof *t);
    if (!t && dst->nt + src->nt > 0) abort();
    dst->t = t;
    if (src->nv) memcpy(dst->v + dst->nv, src->v, (size_t)src->nv * sizeof *src->v);
    for (int i = 0; i < src->nt; i++)
        for (int k = 0; k < 3; k++) dst->t[dst->nt + i][k] = src->t[i][k] + dst->nv;
    dst->nv += src->nv;
    dst->nt += src->nt;
}

void mesh_free(Mesh *m)
{
    free(m->v);
    free(m->t);
    memset(m, 0, sizeof *m);
}

void meshlist_free(MeshList *l)
{
    for (int i = 0; i < l->count; i++) mesh_free(&l->items[i]);
    free(l->items);
    memset(l, 0, sizeof *l);
}
