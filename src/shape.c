#include "shape.h"

#include <math.h>
#include <string.h>

void mesh_section(const Mesh *m, double z, SegList *out)
{
    memset(out, 0, sizeof *out);
    for (int i = 0; i < m->nt; i++) {
        const double *v[3];
        bool above[3];
        for (int k = 0; k < 3; k++) {
            v[k] = m->v[m->t[i][k]];
            above[k] = v[k][2] >= z;
        }
        if (above[0] == above[1] && above[1] == above[2]) continue;
        double p[2][2];
        int np = 0;
        for (int k = 0; k < 3; k++) {
            int j = (k + 1) % 3;
            if (above[k] == above[j]) continue;
            /* Interpolate from the vertex below to the one above, so an edge shared by two
               triangles gives bit-identical points. */
            const double *a = above[k] ? v[j] : v[k], *b = above[k] ? v[k] : v[j];
            double t = (z - a[2]) / (b[2] - a[2]);
            p[np][0] = a[0] + (b[0] - a[0]) * t;
            p[np][1] = a[1] + (b[1] - a[1]) * t;
            np++;
        }
        if (p[0][0] == p[1][0] && p[0][1] == p[1][1]) continue;
        Seg2 s = { p[0][0], p[0][1], p[1][0], p[1][1] };
        LIST_PUSH(out, s);
    }
}

double ring_area(const Ring *r)
{
    double a = 0;
    for (int i = 0, j = r->n - 1; i < r->n; j = i++)
        a += r->xy[2 * j] * r->xy[2 * i + 1] - r->xy[2 * i] * r->xy[2 * j + 1];
    return a / 2;
}

double shape_area(const Shape *s)
{
    double a = 0;
    for (int i = 0; i < s->count; i++) a += ring_area(&s->items[i]);
    return a;
}

bool shape_is_empty(const Shape *s) { return s->count == 0; }

void shape_bounds(const Shape *s, double min[2], double max[2])
{
    bool any = false;
    min[0] = min[1] = max[0] = max[1] = 0;
    for (int i = 0; i < s->count; i++) {
        const Ring *r = &s->items[i];
        for (int k = 0; k < r->n; k++) {
            for (int d = 0; d < 2; d++) {
                double c = r->xy[2 * k + d];
                if (!any || c < min[d]) min[d] = c;
                if (!any || c > max[d]) max[d] = c;
            }
            any = true;
        }
    }
}

void shape_centroid(const Shape *s, double c[2])
{
    /* Area-weighted ring centroids, relative to the first vertex to limit cancellation. */
    double a = 0, cx = 0, cy = 0, ox = 0, oy = 0;
    if (s->count > 0 && s->items[0].n > 0) { ox = s->items[0].xy[0]; oy = s->items[0].xy[1]; }
    for (int i = 0; i < s->count; i++) {
        const Ring *r = &s->items[i];
        for (int k = 0, j = r->n - 1; k < r->n; j = k++) {
            double x0 = r->xy[2 * j] - ox, y0 = r->xy[2 * j + 1] - oy;
            double x1 = r->xy[2 * k] - ox, y1 = r->xy[2 * k + 1] - oy;
            double cross = x0 * y1 - x1 * y0;
            a += cross;
            cx += (x0 + x1) * cross;
            cy += (y0 + y1) * cross;
        }
    }
    if (a != 0) {
        c[0] = ox + cx / (3 * a);
        c[1] = oy + cy / (3 * a);
    } else {
        double lo[2], hi[2];
        shape_bounds(s, lo, hi);
        c[0] = (lo[0] + hi[0]) / 2;
        c[1] = (lo[1] + hi[1]) / 2;
    }
}

bool shape_contains(const Shape *s, double x, double y)
{
    bool inside = false;
    for (int i = 0; i < s->count; i++) {
        const Ring *r = &s->items[i];
        for (int k = 0, j = r->n - 1; k < r->n; j = k++) {
            double xk = r->xy[2 * k], yk = r->xy[2 * k + 1], xj = r->xy[2 * j], yj = r->xy[2 * j + 1];
            if ((yk > y) != (yj > y) && x < xk + (xj - xk) * (y - yk) / (yj - yk)) inside = !inside;
        }
    }
    return inside;
}

static double segment_distance(double px, double py, double ax, double ay, double bx, double by)
{
    double dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy;
    double t = len2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / len2 : 0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    return hypot(px - (ax + t * dx), py - (ay + t * dy));
}

double shape_boundary_distance(const Shape *s, double x, double y)
{
    double best = INFINITY;
    for (int i = 0; i < s->count; i++) {
        const Ring *r = &s->items[i];
        for (int k = 0, j = r->n - 1; k < r->n; j = k++) {
            double d = segment_distance(x, y, r->xy[2 * j], r->xy[2 * j + 1], r->xy[2 * k], r->xy[2 * k + 1]);
            if (d < best) best = d;
        }
    }
    return best;
}

bool ring_fit_circle(const Ring *r, double tol, double *cx, double *cy, double *radius)
{
    if (r->n < 8) return false;
    /* Algebraic (Kasa) fit x² + y² + D x + E y + F = 0 on mean-centred coordinates. */
    double mx = 0, my = 0;
    for (int i = 0; i < r->n; i++) { mx += r->xy[2 * i]; my += r->xy[2 * i + 1]; }
    mx /= r->n; my /= r->n;
    double suu = 0, svv = 0, suv = 0, suw = 0, svw = 0, sw = 0;
    for (int i = 0; i < r->n; i++) {
        double u = r->xy[2 * i] - mx, v = r->xy[2 * i + 1] - my, w = u * u + v * v;
        suu += u * u; svv += v * v; suv += u * v;
        suw += u * w; svw += v * w; sw += w;
    }
    double det = suu * svv - suv * suv;
    if (!(fabs(det) > 1e-12 * (suu + svv) * (suu + svv))) return false;
    double d = -(suw * svv - svw * suv) / det;
    double e = -(svw * suu - suw * suv) / det;
    double f = -sw / r->n;
    double ccx = -d / 2, ccy = -e / 2, r2 = ccx * ccx + ccy * ccy - f;
    if (!(r2 > 0)) return false;
    double rad = sqrt(r2);
    for (int i = 0; i < r->n; i++) {
        double dist = hypot(r->xy[2 * i] - mx - ccx, r->xy[2 * i + 1] - my - ccy);
        if (fabs(dist - rad) > tol) return false;
    }
    *cx = mx + ccx;
    *cy = my + ccy;
    *radius = rad;
    return true;
}

void shape_copy(const Shape *src, Shape *dst)
{
    memset(dst, 0, sizeof *dst);
    for (int i = 0; i < src->count; i++) {
        Ring r = { malloc((size_t)src->items[i].n * 2 * sizeof(double)), src->items[i].n };
        if (!r.xy && r.n > 0) abort();
        if (r.n > 0) memcpy(r.xy, src->items[i].xy, (size_t)r.n * 2 * sizeof(double));
        LIST_PUSH(dst, r);
    }
}

void shape_free(Shape *s)
{
    for (int i = 0; i < s->count; i++) free(s->items[i].xy);
    free(s->items);
    memset(s, 0, sizeof *s);
}

double polyline_length(const Polyline *p)
{
    double len = 0;
    for (int i = 1; i < p->n; i++)
        len += hypot(p->xy[2 * i] - p->xy[2 * i - 2], p->xy[2 * i + 1] - p->xy[2 * i - 1]);
    if (p->closed && p->n > 1)
        len += hypot(p->xy[0] - p->xy[2 * p->n - 2], p->xy[1] - p->xy[2 * p->n - 1]);
    return len;
}

void seglist_free(SegList *l)
{
    free(l->items);
    memset(l, 0, sizeof *l);
}

void polylinelist_free(PolylineList *l)
{
    for (int i = 0; i < l->count; i++) free(l->items[i].xy);
    free(l->items);
    memset(l, 0, sizeof *l);
}

void shapelist_free(ShapeList *l)
{
    for (int i = 0; i < l->count; i++) shape_free(&l->items[i]);
    free(l->items);
    memset(l, 0, sizeof *l);
}

void shape_union_into(Shape *acc, const Shape *more)
{
    Shape u;
    shape_union(acc, more, &u);
    shape_free(acc);
    *acc = u;
}
