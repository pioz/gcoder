/* raylib and mesh.h both name a type Mesh: raylib's is seen here as RlMesh. */
#define Mesh RlMesh
#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#undef Mesh

#include "viewer.h"

#include "player.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Machine coordinates are Z up; raylib's world is Y up. Machine (x, y, z) is drawn at (x, z, -y),
   a proper rotation, so nothing is mirrored. */

#define WIN_W 1280
#define WIN_H 800
#define FONT_SIZE 20
#define BAR_H 84                  /* controls bar at the bottom */
#define MAX_RENDER_SIDE 1024      /* rendered surface cells on the long side, at most */
#define CHUNK 64                  /* rendered cells per mesh chunk side */
#define SPEED_MIN 0.1
#define SPEED_MAX 200.0
#define PLAY_SECONDS 30.0         /* the initial speed plays the job in about this long */
#define MAX_BANNER_LINES 8
#ifndef SHOT_FRAMES
#define SHOT_FRAMES 3             /* frames rendered before a screenshot is taken */
#endif
#define CLASSIFY_PERIOD 0.3       /* s: Compare reclassifies at most this often while playing or dragging, */
#define CLASSIFY_SHARE 5.0        /* and no sooner than this many times its own duration */
#define TARGET_LIFT 0.03          /* mm: target faces drawn just outside the material they share */

static const Color BG = { 34, 37, 43, 255 };
static const Color PANEL = { 20, 22, 26, 220 };
static const Color TEXT = { 230, 232, 236, 255 };
static const Color TEXT_DIM = { 150, 156, 166, 255 };
static const Color ACCENT = { 70, 160, 255, 255 };
static const Color STOCK_TOP = { 178, 182, 192, 255 };
static const Color STOCK_DEEP = { 92, 112, 150, 255 };
static const Color CMP_OK = { 165, 168, 175, 255 };
static const Color CMP_LEFT = { 240, 150, 30, 255 };
static const Color CMP_GOUGE = { 225, 40, 120, 255 };
static const Color TARGET_COL = { 90, 200, 255, 70 };
static const Color FIXTURE_COL = { 215, 50, 50, 255 };
static const Color TOOL_COL = { 235, 190, 70, 255 };
static const Color PATH_RAPID = { 140, 150, 175, 150 };
static const Color PATH_CUT = { 40, 190, 255, 255 };
static const Color PATH_RAPID_DONE = { 70, 130, 80, 150 };
static const Color PATH_CUT_DONE = { 90, 235, 110, 255 };
static const Color ERROR_COL = { 230, 40, 40, 255 };
static const Color WARN_COL = { 245, 185, 40, 255 };

static Vector3 W(double x, double y, double z) { return (Vector3){ (float)x, (float)z, (float)-y }; }

/* ---- text ---- */

static Font font;
static bool font_is_ttf;          /* false: raylib's bitmap font, which has no em dash */
static float font_spacing = 2;    /* extra pixels between glyphs: the bitmap font needs some */

/* A monospace TrueType font rasterised for the framebuffer's scale (HiDPI), or raylib's default font.
   raylib reads only .ttf/.otf files, so collections such as Menlo.ttc cannot be used. */
static void load_font(void)
{
    static const char *const paths[] = {
        "/System/Library/Fonts/SFNSMono.ttf", "/System/Library/Fonts/Monaco.ttf",
        "/System/Library/Fonts/Supplemental/Andale Mono.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", "/usr/share/fonts/TTF/DejaVuSansMono.ttf",
        "/usr/share/fonts/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
        "C:/Windows/Fonts/consola.ttf", "C:/Windows/Fonts/lucon.ttf", "C:/Windows/Fonts/cour.ttf", NULL };
    static const int extra[] = { 0x00B0, 0x00B5, 0x00D7, 0x2013, 0x2014, 0x2026 };   /* ° µ × – — … */
    int cps[95 + sizeof extra / sizeof *extra], n = 0;
    for (int c = 32; c < 127; c++) cps[n++] = c;
    for (size_t k = 0; k < sizeof extra / sizeof *extra; k++) cps[n++] = extra[k];
    float scale = GetScreenWidth() > 0 ? (float)GetRenderWidth() / (float)GetScreenWidth() : 1;
    int px = (int)lroundf(FONT_SIZE * (scale > 1 ? scale : 1));
    font = GetFontDefault();
    font_is_ttf = false;
    for (int i = 0; paths[i]; i++) {
        if (!FileExists(paths[i])) continue;
        Font f = LoadFontEx(paths[i], px, cps, n);
        if (f.texture.id == 0 || f.texture.id == GetFontDefault().texture.id) continue;
        SetTextureFilter(f.texture, TEXTURE_FILTER_BILINEAR);
        font = f;
        font_is_ttf = true;
        font_spacing = 0;
        return;
    }
}

static float text_w(const char *s) { return MeasureTextEx(font, s, FONT_SIZE, font_spacing).x; }
static void text(const char *s, float x, float y, Color c)
{
    DrawTextEx(font, s, (Vector2){ x, y }, FONT_SIZE, font_spacing, c);
}

/* Greedy word wrap into lines[]; returns the number of lines (at most max). */
static int wrap(const char *s, float maxw, char lines[][256], int max)
{
    int n = 0;
    char line[256] = "";
    while (*s && n < max) {
        while (*s == ' ') s++;
        const char *e = s;
        while (*e && *e != ' ') e++;
        char word[256];
        int wl = (int)(e - s) < 255 ? (int)(e - s) : 255;
        memcpy(word, s, (size_t)wl);
        word[wl] = 0;
        char trial[sizeof line + sizeof word + 1];
        snprintf(trial, sizeof trial, "%s%s%s", line, line[0] ? " " : "", word);
        if (line[0] && text_w(trial) > maxw) {
            snprintf(lines[n++], 256, "%s", line);
            snprintf(line, sizeof line, "%s", word);
        } else {
            /* a line that cannot be broken any further is cut at the buffer's width */
            snprintf(line, sizeof line, "%.*s", (int)sizeof line - 1, trial);
        }
        s = e;
    }
    if (line[0] && n < max) snprintf(lines[n++], 256, "%s", line);
    return n;
}

static void fmt_time(double s, char *out, size_t n)
{
    int t = (int)floor(s);
    snprintf(out, n, "%d:%02d", t / 60, t % 60);
}

/* ---- the stock surface, drawn at reduced resolution in mesh chunks ---- */

typedef struct {
    Grid grid;                    /* the simulation grid */
    int block;                    /* simulation cells per rendered cell side */
    int rnx, rny;                 /* rendered grid */
    float *h;                     /* rendered heights: minimum over each block */
    unsigned char *cls;           /* rendered Compare class: the most severe SimClass in each block */
    float floor, top, bottom;     /* "no material", stock top and bottom */
    bool compare;
    int cnx, cny;                 /* chunks */
    RlMesh *meshes;               /* vertexCount 0: nothing uploaded */
    bool *stale;
} Surface;

static void block_min(const HeightMap *src, int block, int rx, int ry, float *out)
{
    const Grid *g = &src->grid;
    int x0 = rx * block, y0 = ry * block;
    int x1 = x0 + block < g->nx ? x0 + block : g->nx, y1 = y0 + block < g->ny ? y0 + block : g->ny;
    float m = INFINITY;
    for (int iy = y0; iy < y1; iy++) {
        const float *row = &src->h[(size_t)iy * (size_t)g->nx];
        for (int ix = x0; ix < x1; ix++) if (row[ix] < m) m = row[ix];
    }
    *out = m;
}

static void surface_init(Surface *S, const HeightMap *stock, float top, float bottom)
{
    memset(S, 0, sizeof *S);
    S->grid = stock->grid;
    int side = S->grid.nx > S->grid.ny ? S->grid.nx : S->grid.ny;
    S->block = (side + MAX_RENDER_SIDE - 1) / MAX_RENDER_SIDE;
    if (S->block < 1) S->block = 1;
    S->rnx = (S->grid.nx + S->block - 1) / S->block;
    S->rny = (S->grid.ny + S->block - 1) / S->block;
    S->floor = stock->floor;
    S->top = top;
    S->bottom = bottom;
    size_t n = (size_t)S->rnx * (size_t)S->rny;
    S->h = malloc(n * sizeof *S->h);
    S->cls = calloc(n ? n : 1, 1);
    S->cnx = (S->rnx + CHUNK - 1) / CHUNK;
    S->cny = (S->rny + CHUNK - 1) / CHUNK;
    S->meshes = calloc((size_t)S->cnx * (size_t)S->cny, sizeof *S->meshes);
    S->stale = calloc((size_t)S->cnx * (size_t)S->cny, sizeof *S->stale);
    if (!S->h || !S->cls || !S->meshes || !S->stale) abort();
    for (size_t i = 0; i < n; i++) S->h[i] = S->floor;
}

/* Takes a full-resolution classification (sim_classify): each rendered cell gets the most severe class
   of its block (gouged > left > ok); only chunks whose classes changed are rebuilt. */
static void surface_set_classes(Surface *S, const unsigned char *full)
{
    static const int rank[3] = { [SIM_CLASS_OK] = 0, [SIM_CLASS_LEFT] = 1, [SIM_CLASS_GOUGED] = 2 };
    const Grid *g = &S->grid;
    for (int ry = 0; ry < S->rny; ry++)
        for (int rx = 0; rx < S->rnx; rx++) {
            int x0 = rx * S->block, y0 = ry * S->block;
            int x1 = x0 + S->block < g->nx ? x0 + S->block : g->nx, y1 = y0 + S->block < g->ny ? y0 + S->block : g->ny;
            unsigned char worst = SIM_CLASS_OK;
            for (int iy = y0; iy < y1 && worst != SIM_CLASS_GOUGED; iy++)
                for (int ix = x0; ix < x1; ix++) {
                    unsigned char k = full[(size_t)iy * (size_t)g->nx + (size_t)ix];
                    if (rank[k] > rank[worst]) worst = k;
                }
            unsigned char *dst = &S->cls[(size_t)ry * (size_t)S->rnx + (size_t)rx];
            if (*dst != worst) {
                *dst = worst;
                S->stale[(ry / CHUNK) * S->cnx + rx / CHUNK] = true;
            }
        }
}

static void surface_mark_all(Surface *S)
{
    for (int i = 0; i < S->cnx * S->cny; i++) S->stale[i] = true;
}

/* Resamples the simulation cells [ix0..ix1] x [iy0..iy1] and marks the chunks that show them (walls
   depend on neighbours, so one rendered cell around too). */
static void surface_update(Surface *S, const HeightMap *h, int ix0, int iy0, int ix1, int iy1)
{
    if (ix0 > ix1 || iy0 > iy1) return;
    int rx0 = ix0 / S->block, rx1 = ix1 / S->block, ry0 = iy0 / S->block, ry1 = iy1 / S->block;
    for (int ry = ry0; ry <= ry1; ry++)
        for (int rx = rx0; rx <= rx1; rx++)
            block_min(h, S->block, rx, ry, &S->h[(size_t)ry * (size_t)S->rnx + (size_t)rx]);
    int cx0 = (rx0 - 1) / CHUNK, cx1 = (rx1 + 1) / CHUNK, cy0 = (ry0 - 1) / CHUNK, cy1 = (ry1 + 1) / CHUNK;
    if (rx0 - 1 < 0) cx0 = 0;
    if (ry0 - 1 < 0) cy0 = 0;
    if (cx1 > S->cnx - 1) cx1 = S->cnx - 1;
    if (cy1 > S->cny - 1) cy1 = S->cny - 1;
    for (int cy = cy0; cy <= cy1; cy++)
        for (int cx = cx0; cx <= cx1; cx++) S->stale[cy * S->cnx + cx] = true;
}

static float surface_h(const Surface *S, int rx, int ry)
{
    if (rx < 0 || ry < 0 || rx >= S->rnx || ry >= S->rny) return S->floor;
    return S->h[(size_t)ry * (size_t)S->rnx + (size_t)rx];
}

static Color scale(Color c, float k)
{
    return (Color){ (unsigned char)(c.r * k), (unsigned char)(c.g * k), (unsigned char)(c.b * k), c.a };
}

static Color lerp_color(Color a, Color b, float u)
{
    return (Color){ (unsigned char)(a.r + (b.r - a.r) * u), (unsigned char)(a.g + (b.g - a.g) * u),
                    (unsigned char)(a.b + (b.b - a.b) * u), 255 };
}

static Color cell_color(const Surface *S, int rx, int ry, float h)
{
    if (S->compare) {
        unsigned char k = S->cls[(size_t)ry * (size_t)S->rnx + (size_t)rx];
        return k == SIM_CLASS_GOUGED ? CMP_GOUGE : k == SIM_CLASS_LEFT ? CMP_LEFT : CMP_OK;
    }
    float range = S->top - S->bottom;
    float u = range > 0 ? (S->top - h) / range : 0;
    return lerp_color(STOCK_TOP, STOCK_DEEP, u < 0 ? 0 : u > 1 ? 1 : u);
}

typedef struct { float *pos; unsigned char *col; int n, cap; } VertBuf;

static void vb_push(VertBuf *b, Vector3 p, Color c)
{
    if (b->n == b->cap) {
        b->cap = b->cap ? 2 * b->cap : 6144;
        b->pos = realloc(b->pos, (size_t)b->cap * 3 * sizeof *b->pos);
        b->col = realloc(b->col, (size_t)b->cap * 4);
        if (!b->pos || !b->col) abort();
    }
    float *p3 = &b->pos[3 * b->n];
    unsigned char *c4 = &b->col[4 * b->n];
    p3[0] = p.x; p3[1] = p.y; p3[2] = p.z;
    c4[0] = c.r; c4[1] = c.g; c4[2] = c.b; c4[3] = c.a;
    b->n++;
}

static void vb_quad(VertBuf *b, Vector3 p0, Vector3 p1, Vector3 p2, Vector3 p3, Color c)
{
    vb_push(b, p0, c); vb_push(b, p1, c); vb_push(b, p2, c);
    vb_push(b, p0, c); vb_push(b, p2, c); vb_push(b, p3, c);
}

/* Moves the buffer into a GPU mesh (the mesh owns the arrays afterwards). */
static RlMesh vb_mesh(VertBuf *b)
{
    RlMesh m = { 0 };
    if (b->n == 0) { free(b->pos); free(b->col); memset(b, 0, sizeof *b); return m; }
    m.vertexCount = b->n;
    m.triangleCount = b->n / 3;
    m.vertices = realloc(b->pos, (size_t)b->n * 3 * sizeof *b->pos);
    m.colors = realloc(b->col, (size_t)b->n * 4);
    if (!m.vertices || !m.colors) abort();
    memset(b, 0, sizeof *b);
    UploadMesh(&m, false);
    return m;
}

static void chunk_build(Surface *S, int cx, int cy)
{
    VertBuf b = { 0 };
    const Grid *g = &S->grid;
    double side = S->block * g->cell;
    int rx_end = (cx + 1) * CHUNK < S->rnx ? (cx + 1) * CHUNK : S->rnx;
    int ry_end = (cy + 1) * CHUNK < S->rny ? (cy + 1) * CHUNK : S->rny;
    for (int ry = cy * CHUNK; ry < ry_end; ry++)
        for (int rx = cx * CHUNK; rx < rx_end; rx++) {
            float h = surface_h(S, rx, ry);
            if (h <= S->floor) continue;
            double x0 = g->x0 + rx * side, y0 = g->y0 + ry * side;
            double x1 = fmin(x0 + side, g->x0 + g->nx * g->cell), y1 = fmin(y0 + side, g->y0 + g->ny * g->cell);
            Color c = cell_color(S, rx, ry, h);
            vb_quad(&b, W(x0, y0, h), W(x1, y0, h), W(x1, y1, h), W(x0, y1, h), c);
            /* walls down to each lower neighbour (or the stock bottom where there is no material) */
            static const int dx[4] = { -1, 1, 0, 0 }, dy[4] = { 0, 0, -1, 1 };
            static const float shade[4] = { 0.70f, 0.55f, 0.82f, 0.60f };   /* -X +X -Y +Y */
            for (int k = 0; k < 4; k++) {
                float nh = surface_h(S, rx + dx[k], ry + dy[k]);
                float lo = nh > S->bottom ? nh : S->bottom;
                if (lo >= h) continue;
                Color wc = scale(c, shade[k]);
                double ax, ay, bx, by;
                if (k == 0) { ax = x0; ay = y0; bx = x0; by = y1; }
                else if (k == 1) { ax = x1; ay = y0; bx = x1; by = y1; }
                else if (k == 2) { ax = x0; ay = y0; bx = x1; by = y0; }
                else { ax = x0; ay = y1; bx = x1; by = y1; }
                vb_quad(&b, W(ax, ay, lo), W(bx, by, lo), W(bx, by, h), W(ax, ay, h), wc);
            }
        }
    RlMesh *m = &S->meshes[cy * S->cnx + cx];
    if (m->vertexCount) UnloadMesh(*m);
    *m = vb_mesh(&b);
}

static void surface_rebuild(Surface *S)
{
    for (int cy = 0; cy < S->cny; cy++)
        for (int cx = 0; cx < S->cnx; cx++)
            if (S->stale[cy * S->cnx + cx]) {
                chunk_build(S, cx, cy);
                S->stale[cy * S->cnx + cx] = false;
            }
}

static void surface_draw(const Surface *S, Material mat)
{
    for (int i = 0; i < S->cnx * S->cny; i++)
        if (S->meshes[i].vertexCount) DrawMesh(S->meshes[i], mat, MatrixIdentity());
}

static void surface_free(Surface *S)
{
    for (int i = 0; i < S->cnx * S->cny; i++)
        if (S->meshes[i].vertexCount) UnloadMesh(S->meshes[i]);
    free(S->meshes);
    free(S->stale);
    free(S->h);
    free(S->cls);
}

/* ---- bodies (target, fixtures) ---- */

/* Flat-shaded triangles; the light comes from the front-left above. Each triangle is moved `lift` mm
   along its normal (by winding), so that faces lying on the stock surface do not flicker against it. */
static RlMesh body_mesh(const Mesh *src, Color c, double lift)
{
    VertBuf b = { 0 };
    const double L[3] = { -0.40, -0.55, 0.73 };
    for (int i = 0; i < src->nt; i++) {
        const double *p0 = src->v[src->t[i][0]], *p1 = src->v[src->t[i][1]], *p2 = src->v[src->t[i][2]];
        double u[3] = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
        double v[3] = { p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2] };
        double n[3] = { u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0] };
        double len = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        double d = len > 0 ? fabs(n[0] * L[0] + n[1] * L[1] + n[2] * L[2]) / len : 0;
        Color fc = scale(c, (float)(0.45 + 0.55 * d));
        double o[3] = { 0, 0, 0 };
        if (len > 0) for (int k = 0; k < 3; k++) o[k] = n[k] / len * lift;
        vb_push(&b, W(p0[0] + o[0], p0[1] + o[1], p0[2] + o[2]), fc);
        vb_push(&b, W(p1[0] + o[0], p1[1] + o[1], p1[2] + o[2]), fc);
        vb_push(&b, W(p2[0] + o[0], p2[1] + o[1], p2[2] + o[2]), fc);
    }
    return vb_mesh(&b);
}

/* ---- camera ---- */

typedef struct {
    double tx, ty, tz;            /* orbit centre, machine coordinates */
    double yaw, pitch, dist;      /* direction from the centre to the eye */
    double fovy;
} Orbit;

static Camera3D orbit_camera(const Orbit *o)
{
    double cp = cos(o->pitch);
    double ex = o->tx + o->dist * cp * cos(o->yaw), ey = o->ty + o->dist * cp * sin(o->yaw);
    double ez = o->tz + o->dist * sin(o->pitch);
    Camera3D c = { .position = W(ex, ey, ez), .target = W(o->tx, o->ty, o->tz), .up = { 0, 1, 0 },
                   .fovy = (float)o->fovy, .projection = CAMERA_PERSPECTIVE };
    return c;
}

/* Moves the orbit centre in the view plane by a screen-pixel delta. */
static void orbit_pan(Orbit *o, double dx, double dy, int screen_h)
{
    double k = 2 * o->dist * tan(o->fovy * PI / 360) / (screen_h > 0 ? screen_h : 1);
    /* right = (-sin yaw, cos yaw, 0) seen from the eye; up = forward x right */
    double rx = sin(o->yaw), ry = -cos(o->yaw);
    double ux = -sin(o->pitch) * cos(o->yaw), uy = -sin(o->pitch) * sin(o->yaw), uz = cos(o->pitch);
    o->tx += k * (-dx * rx + dy * ux);
    o->ty += k * (-dx * ry + dy * uy);
    o->tz += k * (dy * uz);
}

/* ---- state ---- */

enum { DRAG_NONE, DRAG_TIMELINE, DRAG_SPEED, DRAG_ORBIT, DRAG_PAN };

typedef struct {
    const Job *job;
    Player *player;
    Surface surface;
    Material mat;
    RlMesh target;
    RlMesh path_done, path_todo;  /* the path in run colours, and in pending colours in reverse order */
    RlMesh *fixtures; int nfixtures;
    Orbit orbit;
    double speed;
    bool playing;
    bool show_target, show_fixtures, show_path, show_warnings;
    int drag;
    const char **lines; int nlines;   /* gcode lines (pointers into a copy) */
    char *gcode_copy;
    double diag;                  /* stock XY diagonal */
    int nwarnings, nerrors;
    bool showing_result;          /* the surface shows job->result_h */
    bool has_moves;               /* false: nothing to play, the timeline is disabled */
    bool has_map;                 /* the job has heightmaps */
    unsigned char *classes;       /* full-resolution Compare classes (sim_classify) */
    bool classes_stale;           /* the shown surface changed since they were computed */
    double classes_time;          /* GetTime() of the last classification */
    double classes_cost;          /* seconds it took */
} View;

static double seg_start(const SegmentList *s, int i) { return i > 0 ? s->items[i - 1].t_end : 0; }

static void split_lines(View *v)
{
    const StrBuf *g = &v->job->gcode;
    if (!g->data) return;
    v->gcode_copy = malloc(g->len + 1);
    if (!v->gcode_copy) abort();
    memcpy(v->gcode_copy, g->data, g->len);
    v->gcode_copy[g->len] = 0;
    int cap = 0;
    for (char *p = v->gcode_copy; ; ) {
        if (v->nlines == cap) {
            cap = cap ? 2 * cap : 256;
            v->lines = realloc(v->lines, (size_t)cap * sizeof *v->lines);
            if (!v->lines) abort();
        }
        v->lines[v->nlines++] = p;
        char *e = strchr(p, '\n');
        if (!e) break;
        *e = 0;
        if (e > p && e[-1] == '\r') e[-1] = 0;
        p = e + 1;
    }
}

static void view_frame_stock(View *v)
{
    double lo[3], hi[3];
    meshlist_bounds(&v->job->models.stock, lo, hi);
    double dx = hi[0] - lo[0], dy = hi[1] - lo[1], dz = hi[2] - lo[2];
    v->diag = sqrt(dx * dx + dy * dy);
    if (v->diag <= 0) v->diag = 10;
    v->orbit = (Orbit){ .tx = (lo[0] + hi[0]) / 2, .ty = (lo[1] + hi[1]) / 2, .tz = (lo[2] + hi[2]) / 2,
                        .yaw = -0.75 * PI, .pitch = 0.62, .fovy = 40 };
    double size = sqrt(v->diag * v->diag + dz * dz);
    v->orbit.dist = 0.62 * size / tan(v->orbit.fovy * PI / 360);
}

/* ---- scene ---- */

static Color path_color(const Segment *g, bool done)
{
    return done ? (g->cutting ? PATH_CUT_DONE : PATH_RAPID_DONE) : (g->cutting ? PATH_CUT : PATH_RAPID);
}

/* The whole path as one GPU mesh in a single colouring (`done` or not), uploaded once. Each segment is
   a degenerate triangle (a, b, b), which wire mode draws as the line a-b. In reverse order the mesh
   starts with the last segment, so that a prefix of it is any tail of the path. */
static RlMesh path_mesh(const SegmentList *s, bool done, bool reversed)
{
    VertBuf b = { 0 };
    for (int k = 0; k < s->count; k++) {
        const Segment *g = &s->items[reversed ? s->count - 1 - k : k];
        Color c = path_color(g, done);
        Vector3 p = W(g->x0, g->y0, g->z0), q = W(g->x1, g->y1, g->z1);
        vb_push(&b, p, c); vb_push(&b, q, c); vb_push(&b, q, c);
    }
    return vb_mesh(&b);
}

/* Segments before `cur` in the run colours, after it in the pending ones, `cur` split at the tool. Only
   the split segment is drawn in immediate mode; the rest are prefixes of the two uploaded meshes. */
static void draw_path(const View *v, int cur, const double tool[3], unsigned char alpha)
{
    const SegmentList *s = &v->job->segments;
    int ndone = cur < s->count ? cur : s->count, ntodo = s->count - cur - 1;
    Material m = v->mat;
    m.maps[MATERIAL_MAP_DIFFUSE].color = (Color){ 255, 255, 255, alpha };
    rlDrawRenderBatchActive();
    rlEnableWireMode();
    if (ndone > 0) { RlMesh d = v->path_done; d.vertexCount = 3 * ndone; DrawMesh(d, m, MatrixIdentity()); }
    if (ntodo > 0) { RlMesh t = v->path_todo; t.vertexCount = 3 * ntodo; DrawMesh(t, m, MatrixIdentity()); }
    rlDisableWireMode();
    if (cur >= 0 && cur < s->count) {
        const Segment *g = &s->items[cur];
        Color d = path_color(g, true), c = path_color(g, false);
        d.a = (unsigned char)(d.a * alpha / 255);
        c.a = (unsigned char)(c.a * alpha / 255);
        Vector3 a = W(g->x0, g->y0, g->z0), b = W(g->x1, g->y1, g->z1), t = W(tool[0], tool[1], tool[2]);
        DrawLine3D(a, t, d);
        DrawLine3D(t, b, c);
    }
}

static double pin_height(const View *v) { return fmax(3.0, 0.08 * v->diag); }

static void draw_scene(View *v, Camera3D cam)
{
    const Job *job = v->job;
    double tool[3];
    player_tool(v->player, tool);
    int cur = player_segment(v->player);
    if (cur >= 0 && player_time(v->player) >= player_duration(v->player)) cur = job->segments.count;

    BeginMode3D(cam);
    rlDisableBackfaceCulling();
    surface_draw(&v->surface, v->mat);
    if (v->show_fixtures)
        for (int i = 0; i < v->nfixtures; i++)
            if (v->fixtures[i].vertexCount) DrawMesh(v->fixtures[i], v->mat, MatrixIdentity());

    /* tool: flute as a cylinder standing on the tip */
    double r = tool_radius(&job->cfg), fl = job->cfg.flute_length;
    DrawCylinder(W(tool[0], tool[1], tool[2]), (float)r, (float)r, (float)fl, 32, TOOL_COL);
    DrawCylinderWires(W(tool[0], tool[1], tool[2]), (float)r, (float)r, (float)fl, 16, scale(TOOL_COL, 0.6f));
    DrawCylinder(W(tool[0], tool[1], tool[2] + fl), (float)(r * 1.6), (float)(r * 1.6), (float)(fl * 1.5), 32,
                 (Color){ 150, 150, 160, 255 });

    /* origin marker */
    float ax = (float)fmax(5.0, 0.12 * v->diag);
    DrawLine3D(W(0, 0, 0), W(ax, 0, 0), RED);
    DrawLine3D(W(0, 0, 0), W(0, ax, 0), GREEN);
    DrawLine3D(W(0, 0, 0), W(0, 0, ax), (Color){ 60, 120, 255, 255 });
    DrawSphere(W(0, 0, 0), ax * 0.04f, WHITE);

    /* issue markers */
    double top = job->layers.stock_top, ph = pin_height(v);
    for (int i = 0; i < job->issues.count; i++) {
        const Issue *is = &job->issues.items[i];
        if (!is->has_location) continue;
        Color c = is->severity == SEV_ERROR ? ERROR_COL : WARN_COL;
        DrawCylinderEx(W(is->x, is->y, top), W(is->x, is->y, top + ph), 0, (float)(ph * 0.05), 8, c);
        DrawSphere(W(is->x, is->y, top + ph), (float)(ph * 0.12), c);
    }

    if (v->show_path) {
        rlDrawRenderBatchActive();
        rlDisableDepthTest();                         /* the path inside the material, faintly */
        draw_path(v, cur, tool, 60);
        rlDrawRenderBatchActive();
        rlEnableDepthTest();
        draw_path(v, cur, tool, 255);
    }

    if (v->show_target && v->target.vertexCount) {
        rlDrawRenderBatchActive();
        rlDisableDepthMask();
        DrawMesh(v->target, v->mat, MatrixIdentity());
        rlDrawRenderBatchActive();
        rlEnableDepthMask();
    }
    EndMode3D();

    /* labels drawn over the scene */
    Vector3 fwd = Vector3Subtract(cam.target, cam.position);
    struct { double x, y, z; const char *s; Color c; } labels[3] = {
        { ax * 1.08, 0, 0, "X", RED }, { 0, ax * 1.08, 0, "Y", GREEN }, { 0, 0, ax * 1.08, "Z", (Color){ 90, 150, 255, 255 } } };
    for (int k = 0; k < 3; k++) {
        Vector3 p = W(labels[k].x, labels[k].y, labels[k].z);
        Vector3 d = { p.x - cam.position.x, p.y - cam.position.y, p.z - cam.position.z };
        if (d.x * fwd.x + d.y * fwd.y + d.z * fwd.z <= 0) continue;
        Vector2 sp = GetWorldToScreen(p, cam);
        text(labels[k].s, sp.x - 5, sp.y - 10, labels[k].c);
    }
    int num = 0;
    for (int i = 0; i < job->issues.count; i++) {
        const Issue *is = &job->issues.items[i];
        if (!is->has_location) continue;
        num++;
        Vector3 p = W(is->x, is->y, top + ph * 1.25);
        Vector3 d = { p.x - cam.position.x, p.y - cam.position.y, p.z - cam.position.z };
        if (d.x * fwd.x + d.y * fwd.y + d.z * fwd.z <= 0) continue;
        Vector2 sp = GetWorldToScreen(p, cam);
        char lbl[16];
        snprintf(lbl, sizeof lbl, "%d", num);
        float w = text_w(lbl) + 10;
        DrawRectangleRec((Rectangle){ sp.x - w / 2, sp.y - 13, w, 24 }, is->severity == SEV_ERROR ? ERROR_COL : WARN_COL);
        text(lbl, sp.x - w / 2 + 5, sp.y - 11, (Color){ 20, 20, 20, 255 });
    }
}

/* ---- controls ---- */

typedef struct {
    Rectangle bar, play, timeline, speed, warn_btn, warn_panel;
    Rectangle checks[4];
    float time_x, speed_text_x;
    float banner_h;
} Layout;

static const char *const CHECK_NAMES[4] = { "Target", "Fixtures", "Path", "Compare" };

static bool *check_value(View *v, int k)
{
    switch (k) {
    case 0: return &v->show_target;
    case 1: return &v->show_fixtures;
    case 2: return &v->show_path;
    default: return &v->surface.compare;
    }
}

/* The located issues are numbered 1, 2, ... in list order; 0 for an issue without a location. */
static int issue_number(const Job *job, int i)
{
    if (!job->issues.items[i].has_location) return 0;
    int n = 0;
    for (int k = 0; k <= i; k++) n += job->issues.items[k].has_location;
    return n;
}

static void issue_text(const Job *job, int i, char *out, size_t n)
{
    int num = issue_number(job, i);
    if (num) snprintf(out, n, "[%d] %s", num, job->issues.items[i].message);
    else snprintf(out, n, "%s", job->issues.items[i].message);
}

/* Wrapped lines of the rejected-job banner (title excluded). */
static int banner_lines(const View *v, float maxw, char lines[][256])
{
    int n = 0, shown = 0;
    for (int i = 0; i < v->job->issues.count && n < MAX_BANNER_LINES; i++) {
        if (v->job->issues.items[i].severity != SEV_ERROR) continue;
        char msg[300];
        issue_text(v->job, i, msg, sizeof msg);
        n += wrap(msg, maxw, lines + n, MAX_BANNER_LINES - n);
        shown++;
    }
    if (shown < v->nerrors) {
        if (n == MAX_BANNER_LINES) n--;
        snprintf(lines[n++], 256, "... and %d more", v->nerrors - shown);
    }
    return n;
}

static Layout layout(const View *v)
{
    Layout L;
    memset(&L, 0, sizeof L);
    float w = (float)GetScreenWidth(), h = (float)GetScreenHeight();
    L.bar = (Rectangle){ 0, h - BAR_H, w, BAR_H };
    float y1 = h - BAR_H + 8, y2 = y1 + 42;
    L.play = (Rectangle){ 12, y1, 44, 32 };
    L.time_x = w - 190;
    L.timeline = (Rectangle){ 72, y1 + 8, L.time_x - 72 - 32, 16 };
    L.speed = (Rectangle){ 12 + text_w("Speed") + 24, y2 + 8, 200, 16 };
    L.speed_text_x = L.speed.x + L.speed.width + 24;
    float x = L.speed_text_x + text_w("200.0x") + 30;
    for (int k = 0; k < 4; k++) {
        L.checks[k] = (Rectangle){ x, y2 + 6, 22 + 8 + text_w(CHECK_NAMES[k]), 22 };
        x += L.checks[k].width + 24;
    }
    if (v->nwarnings > 0) {
        char s[64];
        snprintf(s, sizeof s, "Warnings (%d)", v->nwarnings);
        float bw = text_w(s) + 24;
        L.warn_btn = (Rectangle){ w - bw - 12, y2 + 2, bw, 30 };
    }
    if (job_rejected(v->job)) {
        char lines[MAX_BANNER_LINES][256];
        L.banner_h = 16 + 26.0f * (1 + banner_lines(v, w - 40, lines));
    }
    L.warn_panel = (Rectangle){ w - 520, L.banner_h + 10, 508, h - BAR_H - L.banner_h - 20 };
    return L;
}

static double speed_from_u(double u) { return SPEED_MIN * pow(SPEED_MAX / SPEED_MIN, u); }
static double u_from_speed(double s) { return log(s / SPEED_MIN) / log(SPEED_MAX / SPEED_MIN); }

static double slider_u(Rectangle r, float mx)
{
    double u = (mx - r.x) / r.width;
    return u < 0 ? 0 : u > 1 ? 1 : u;
}

static Rectangle grow(Rectangle r, float d) { return (Rectangle){ r.x - d, r.y - d, r.width + 2 * d, r.height + 2 * d }; }

static bool over_ui(const View *v, const Layout *L, Vector2 m)
{
    if (CheckCollisionPointRec(m, L->bar)) return true;
    if (v->show_warnings && v->nwarnings > 0 && CheckCollisionPointRec(m, L->warn_panel)) return true;
    return false;
}

static void seek(View *v, double t) { player_seek(v->player, t); }

static void step_segment(View *v, int dir)
{
    const SegmentList *s = &v->job->segments;
    int i = player_segment(v->player);
    double t = player_time(v->player);
    v->playing = false;
    if (i < 0) return;
    if (dir > 0) { seek(v, s->items[i].t_end); return; }
    double start = seg_start(s, i);
    if (t > start + 1e-9) seek(v, start);
    else if (i > 0) seek(v, seg_start(s, i - 1));
}

static void handle_input(View *v, const Layout *L)
{
    Vector2 m = GetMousePosition();
    double dur = player_duration(v->player);

    if (IsKeyPressed(KEY_SPACE) && v->has_moves) {
        if (!v->playing && player_time(v->player) >= dur) seek(v, 0);
        v->playing = !v->playing;
    }
    if (IsKeyPressed(KEY_RIGHT) || IsKeyPressedRepeat(KEY_RIGHT)) step_segment(v, 1);
    if (IsKeyPressed(KEY_LEFT) || IsKeyPressedRepeat(KEY_LEFT)) step_segment(v, -1);
    if (IsKeyPressed(KEY_W) && v->nwarnings > 0) v->show_warnings = !v->show_warnings;

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        if (v->has_moves && CheckCollisionPointRec(m, grow(L->timeline, 8))) v->drag = DRAG_TIMELINE;
        else if (CheckCollisionPointRec(m, grow(L->speed, 8))) v->drag = DRAG_SPEED;
        else if (v->has_moves && CheckCollisionPointRec(m, L->play)) {
            if (!v->playing && player_time(v->player) >= dur) seek(v, 0);
            v->playing = !v->playing;
        } else if (v->nwarnings > 0 && CheckCollisionPointRec(m, L->warn_btn)) {
            v->show_warnings = !v->show_warnings;
        } else {
            bool hit = false;
            for (int k = 0; k < 4 && !hit; k++)
                if (CheckCollisionPointRec(m, L->checks[k])) {
                    bool *b = check_value(v, k);
                    *b = !*b;
                    if (k == 3) { surface_mark_all(&v->surface); v->classes_stale = true; }
                    hit = true;
                }
            if (!hit && !over_ui(v, L, m)) v->drag = DRAG_ORBIT;
        }
    }
    if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT) && !over_ui(v, L, m)) v->drag = DRAG_PAN;
    if ((v->drag == DRAG_PAN && !IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
        || (v->drag != DRAG_PAN && v->drag != DRAG_NONE && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)))
        v->drag = DRAG_NONE;

    Vector2 d = GetMouseDelta();
    switch (v->drag) {
    case DRAG_TIMELINE: seek(v, slider_u(L->timeline, m.x) * dur); break;
    case DRAG_SPEED: v->speed = speed_from_u(slider_u(L->speed, m.x)); break;
    case DRAG_ORBIT:
        v->orbit.yaw -= d.x * 0.006;
        v->orbit.pitch += d.y * 0.006;
        if (v->orbit.pitch > 1.55) v->orbit.pitch = 1.55;
        if (v->orbit.pitch < -1.55) v->orbit.pitch = -1.55;
        break;
    case DRAG_PAN: orbit_pan(&v->orbit, d.x, d.y, GetScreenHeight()); break;
    default: break;
    }
    float wheel = GetMouseWheelMove();
    if (wheel != 0 && !over_ui(v, L, m)) v->orbit.dist *= pow(0.88, wheel);

    if (v->playing && v->drag != DRAG_TIMELINE) {
        double t = player_time(v->player) + GetFrameTime() * v->speed;
        if (t >= dur) { t = dur; v->playing = false; }
        seek(v, t);
    }
}

static void draw_slider(Rectangle r, double u, Color fill)
{
    DrawRectangleRounded(r, 0.5f, 6, (Color){ 60, 64, 72, 255 });
    DrawRectangleRounded((Rectangle){ r.x, r.y, (float)(r.width * u), r.height }, 0.5f, 6, fill);
    DrawCircleV((Vector2){ (float)(r.x + r.width * u), r.y + r.height / 2 }, r.height * 0.8f, TEXT);
}

static void draw_controls(const View *v, const Layout *L)
{
    const Job *job = v->job;
    DrawRectangleRec(L->bar, PANEL);
    /* play / pause */
    Rectangle p = L->play;
    DrawRectangleRounded(p, 0.3f, 6, (Color){ 60, 64, 72, 255 });
    float cx = p.x + p.width / 2, cy = p.y + p.height / 2;
    if (v->playing) {
        DrawRectangleRec((Rectangle){ cx - 8, cy - 9, 5, 18 }, TEXT);
        DrawRectangleRec((Rectangle){ cx + 3, cy - 9, 5, 18 }, TEXT);
    } else {
        DrawTriangle((Vector2){ cx - 6, cy - 10 }, (Vector2){ cx - 6, cy + 10 }, (Vector2){ cx + 10, cy }, TEXT);
    }
    /* timeline */
    double dur = player_duration(v->player), t = player_time(v->player);
    if (v->has_moves) draw_slider(L->timeline, dur > 0 ? t / dur : 0, ACCENT);
    else {
        DrawRectangleRounded(L->timeline, 0.5f, 6, (Color){ 45, 48, 54, 255 });
        text("no moves to play", L->timeline.x + 12, L->timeline.y - 2, TEXT_DIM);
    }
    char a[32], b[32], s[96];
    fmt_time(t, a, sizeof a);
    fmt_time(dur, b, sizeof b);
    snprintf(s, sizeof s, "%s / %s", a, b);
    text(s, L->time_x, L->play.y + 6, TEXT);
    /* speed */
    text("Speed", 12, L->speed.y - 2, TEXT_DIM);
    draw_slider(L->speed, u_from_speed(v->speed), (Color){ 120, 130, 150, 255 });
    snprintf(s, sizeof s, "%.1fx", v->speed);
    text(s, L->speed_text_x, L->speed.y - 2, TEXT);
    /* checkboxes */
    View *mv = (View *)v;
    for (int k = 0; k < 4; k++) {
        Rectangle r = L->checks[k];
        Rectangle box = { r.x, r.y, 22, 22 };
        DrawRectangleLinesEx(box, 2, TEXT_DIM);
        if (*check_value(mv, k)) DrawRectangleRec(grow(box, -5), ACCENT);
        text(CHECK_NAMES[k], r.x + 30, r.y + 1, TEXT);
    }
    if (v->nwarnings > 0) {
        snprintf(s, sizeof s, "Warnings (%d)", v->nwarnings);
        DrawRectangleRounded(L->warn_btn, 0.3f, 6, v->show_warnings ? WARN_COL : (Color){ 60, 64, 72, 255 });
        text(s, L->warn_btn.x + 12, L->warn_btn.y + 5, v->show_warnings ? (Color){ 20, 20, 20, 255 } : WARN_COL);
    }

    /* readout */
    double tool[3];
    player_tool(v->player, tool);
    int si = player_segment(v->player);
    char l1[160] = "", l2[96], l3[96];
    if (si >= 0) {
        int line = job->segments.items[si].line;
        const char *src = line >= 1 && line <= v->nlines ? v->lines[line - 1] : "";
        snprintf(l1, sizeof l1, "Line %d: %.70s", line, src);
    }
    snprintf(l2, sizeof l2, "X %.3f   Y %.3f   Z %.3f", tool[0], tool[1], tool[2]);
    snprintf(l3, sizeof l3, "%s / %s%s", a, b, v->playing ? "" : "   (paused)");
    const char *hint = "Drag: orbit   Right drag: pan   Wheel: zoom   Space: play   Left/Right: step";
    float pw = fmaxf(fmaxf(text_w(l1), text_w(l2)), fmaxf(text_w(l3), text_w(hint))) + 24;
    float py = L->banner_h + 10;
    DrawRectangleRec((Rectangle){ 10, py, pw, 4 * 26 + 14 }, PANEL);
    text(l1, 22, py + 8, TEXT);
    text(l2, 22, py + 34, TEXT);
    text(l3, 22, py + 60, TEXT);
    text(hint, 22, py + 86, TEXT_DIM);

    /* the verified result is shown at the end */
    if (v->showing_result) {
        const char *cap = font_is_ttf ? "Final result \xE2\x80\x94 loose pieces removed" : "Final result: loose pieces removed";
        float cw = text_w(cap) + 28, cx0 = (GetScreenWidth() - cw) / 2, cy0 = L->bar.y - 46;
        DrawRectangleRounded((Rectangle){ cx0, cy0, cw, 34 }, 0.3f, 6, PANEL);
        text(cap, cx0 + 14, cy0 + 7, ACCENT);
    }

    /* compare legend */
    if (v->surface.compare) {
        static const char *const names[3] = { "Within tolerance", "Material left", "Gouged" };
        const Color cols[3] = { CMP_OK, CMP_LEFT, CMP_GOUGE };
        float lw = text_w(names[0]) + 54, lh = 3 * 26 + 14;
        float lx = GetScreenWidth() - lw - 12, ly = L->bar.y - lh - 10;
        DrawRectangleRec((Rectangle){ lx, ly, lw, lh }, PANEL);
        for (int k = 0; k < 3; k++) {
            DrawRectangleRec((Rectangle){ lx + 12, ly + 10 + 26 * k, 20, 18 }, cols[k]);
            text(names[k], lx + 42, ly + 9 + 26 * k, TEXT);
        }
    }

    /* rejected job */
    if (job_rejected(job)) {
        float w = (float)GetScreenWidth();
        DrawRectangleRec((Rectangle){ 0, 0, w, L->banner_h }, (Color){ 170, 25, 30, 240 });
        float x = 20, y = 10;
        if (font_is_ttf) {
            text("Job rejected \xE2\x80\x94 gcode not written", x, y, WHITE);
        } else {
            text("Job rejected", x, y, WHITE);
            x += text_w("Job rejected") + 8;
            DrawRectangleRec((Rectangle){ x, y + 9, 20, 2 }, WHITE);     /* the bitmap font has no em dash */
            text("gcode not written", x + 28, y, WHITE);
        }
        char lines[MAX_BANNER_LINES][256];
        int n = banner_lines(v, w - 40, lines);
        for (int i = 0; i < n; i++) text(lines[i], 20, y + 26 * (i + 1), (Color){ 255, 225, 225, 255 });
    }

    /* warnings panel */
    if (v->show_warnings && v->nwarnings > 0) {
        Rectangle r = L->warn_panel;
        DrawRectangleRec(r, PANEL);
        char head[64];
        snprintf(head, sizeof head, "Warnings (%d)   W: close", v->nwarnings);
        text(head, r.x + 12, r.y + 8, WARN_COL);
        float y = r.y + 40;
        for (int i = 0; i < job->issues.count && y < r.y + r.height - 26; i++) {
            if (job->issues.items[i].severity != SEV_WARNING) continue;
            char msg[300], lines[12][256];
            issue_text(job, i, msg, sizeof msg);
            int n = wrap(msg, r.width - 24, lines, 12);
            for (int k = 0; k < n && y < r.y + r.height - 26; k++, y += 24) text(lines[k], r.x + 12, y, TEXT);
            y += 8;
        }
    }
}

/* ---- run ---- */

/* At the end of the job the verified result is shown: as in verification, loose pieces (slugs, trimmed
   corners) have come free and are gone. Before that, the player's surface. */
/* Compare classes come from sim_classify on the shown surface, recomputed when it changed: at once when
   paused, and while playing or dragging the timeline at most every CLASSIFY_PERIOD, or CLASSIFY_SHARE
   times the last classification's duration when that is longer (large maps take a while). */
static void sync_surface(View *v)
{
    if (!v->has_map) return;
    int x0, y0, x1, y1;
    player_dirty_rect(v->player, &x0, &y0, &x1, &y1);
    bool at_end = v->has_moves && player_time(v->player) >= player_duration(v->player);
    if (at_end != v->showing_result) {
        v->showing_result = at_end;
        x0 = y0 = 0;
        x1 = v->job->result_h.grid.nx - 1;
        y1 = v->job->result_h.grid.ny - 1;
    }
    const HeightMap *shown = at_end ? &v->job->result_h : player_surface(v->player);
    if (x0 <= x1 && y0 <= y1) v->classes_stale = true;
    surface_update(&v->surface, shown, x0, y0, x1, y1);
    if (v->surface.compare && v->classes_stale) {
        bool busy = v->playing || v->drag == DRAG_TIMELINE;
        double period = fmax(CLASSIFY_PERIOD, CLASSIFY_SHARE * v->classes_cost);
        if (!busy || GetTime() - v->classes_time >= period) {
            double start = GetTime();
            sim_classify(shown, &v->job->target_h, v->job->layers.stock_bottom, &v->job->cfg, v->classes);
            surface_set_classes(&v->surface, v->classes);
            v->classes_stale = false;
            v->classes_time = GetTime();
            v->classes_cost = v->classes_time - start;
        }
    }
    surface_rebuild(&v->surface);
}

static void render(View *v, const Layout *L)
{
    Camera3D cam = orbit_camera(&v->orbit);
    BeginDrawing();
    ClearBackground(BG);
    draw_scene(v, cam);
    draw_controls(v, L);
}

static bool save_screen(const char *path)
{
    rlDrawRenderBatchActive();
    Image img = { .width = GetRenderWidth(), .height = GetRenderHeight(), .mipmaps = 1,
                  .format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 };
    img.data = rlReadScreenPixels(img.width, img.height);
    bool ok = img.data && ExportImage(img, path);
    UnloadImage(img);
    return ok;
}

static const char *base_name(const char *path)
{
    const char *s = strrchr(path, '/');
    return s ? s + 1 : path;
}

int viewer_run(const Job *job, const char *screenshot_path, double screenshot_time)
{
    View v;
    memset(&v, 0, sizeof v);
    v.job = job;
    v.has_moves = job->segments.count > 0;
    v.has_map = job->stock_h.h != NULL && job->target_h.h != NULL && job->result_h.h != NULL;
    v.classes_stale = true;
    v.show_target = v.show_fixtures = v.show_path = true;
    for (int i = 0; i < job->issues.count; i++) {
        if (job->issues.items[i].severity == SEV_ERROR) v.nerrors++;
        else v.nwarnings++;
    }

    char title[1200];
    snprintf(title, sizeof title, "gcoder \xE2\x80\x94 %s", base_name(job->cfg.output));
    SetTraceLogLevel(LOG_WARNING);
#ifdef VIEWER_PROFILE
    unsigned flags = FLAG_MSAA_4X_HINT;                 /* frame times without waiting for the display */
#else
    unsigned flags = FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT;
#endif
    if (!screenshot_path) flags |= FLAG_WINDOW_RESIZABLE;
    SetConfigFlags(flags);
    InitWindow(WIN_W, WIN_H, title);
    if (!IsWindowReady()) {
        fprintf(stderr, "error: cannot open the viewer window\n");
        return 1;
    }
    SetTargetFPS(60);
    load_font();
    v.mat = LoadMaterialDefault();

    view_frame_stock(&v);
    rlSetClipPlanes(fmax(0.05, v.diag * 0.005), v.diag * 200 + 1000);
    /* without heightmaps the player runs on one empty cell, so that the readout still works */
    float empty_cell = 0;
    HeightMap empty = { .grid = { .cell = 1, .nx = 1, .ny = 1 }, .floor = 0, .h = &empty_cell };
    v.player = player_new(v.has_map ? &job->stock_h : &empty, &job->segments, tool_radius(&job->cfg),
                          job->layers.stock_bottom);
    if (v.has_map) {
        surface_init(&v.surface, &job->stock_h, (float)job->layers.stock_top, (float)job->layers.stock_bottom);
        v.classes = malloc((size_t)job->stock_h.grid.nx * (size_t)job->stock_h.grid.ny + 1);
        if (!v.classes) abort();
    }
    {
        Mesh all;             /* drawn as one mesh: overlaps do not matter on screen */
        memset(&all, 0, sizeof all);
        for (int i = 0; i < job->models.target.count; i++) mesh_append(&all, &job->models.target.items[i]);
        v.target = body_mesh(&all, TARGET_COL, TARGET_LIFT);
        mesh_free(&all);
    }
    v.nfixtures = job->models.fixtures.count;
    v.fixtures = calloc((size_t)(v.nfixtures ? v.nfixtures : 1), sizeof *v.fixtures);
    if (!v.fixtures) abort();
    for (int i = 0; i < v.nfixtures; i++) v.fixtures[i] = body_mesh(&job->models.fixtures.items[i], FIXTURE_COL, 0);
    v.path_done = path_mesh(&job->segments, true, false);
    v.path_todo = path_mesh(&job->segments, false, true);
    split_lines(&v);
    double dur = player_duration(v.player);
    v.speed = fmin(SPEED_MAX, fmax(SPEED_MIN, dur / PLAY_SECONDS));

    int code = 0;
    if (screenshot_path) {
        seek(&v, screenshot_time);
        v.surface.compare = v.has_moves && player_time(v.player) >= dur;   /* the finished part against the target */
#ifdef VIEWER_PROFILE
        /* Development only (not built by CMake): plays from screenshot_time at the initial speed, without
           the frame cap, and prints the frame times. Compare is on when GCODER_PROFILE_COMPARE is set, the
           path off when GCODER_PROFILE_NO_PATH is. */
        SetTargetFPS(0);
        v.surface.compare = getenv("GCODER_PROFILE_COMPARE") != NULL;
        v.show_path = getenv("GCODER_PROFILE_NO_PATH") == NULL;
        v.playing = true;
        double worst = 0, sum = 0, last = GetTime();
        int counted = 0, worst_f = -1;
#endif
        for (int f = 0; f < SHOT_FRAMES; f++) {
#ifdef VIEWER_PROFILE
            if (f > 0) seek(&v, player_time(v.player) + v.speed / 60.0);
#endif
            sync_surface(&v);
            Layout L = layout(&v);
            render(&v, &L);
            if (f == SHOT_FRAMES - 1 && !save_screen(screenshot_path)) {
                fprintf(stderr, "error: cannot write %s\n", screenshot_path);
                code = 1;
            }
            EndDrawing();
#ifdef VIEWER_PROFILE
            double now = GetTime();
            if (f >= 10 && f < SHOT_FRAMES - 1) {      /* the last frame also saves the PNG */
                sum += now - last;
                if (now - last > worst) { worst = now - last; worst_f = f; }
                counted++;
            }
            last = now;
#endif
        }
#ifdef VIEWER_PROFILE
        fprintf(stderr, "profile: %d segments, %d frames, mean %.2f ms, worst %.2f ms (frame %d)\n",
                job->segments.count, counted, 1000 * sum / (counted ? counted : 1), 1000 * worst, worst_f);
#endif
    } else {
        while (!WindowShouldClose()) {
            Layout L = layout(&v);
            handle_input(&v, &L);
            sync_surface(&v);
            L = layout(&v);
            render(&v, &L);
            EndDrawing();
        }
    }

    free(v.lines);
    free(v.gcode_copy);
    for (int i = 0; i < v.nfixtures; i++) if (v.fixtures[i].vertexCount) UnloadMesh(v.fixtures[i]);
    free(v.fixtures);
    if (v.target.vertexCount) UnloadMesh(v.target);
    if (v.path_done.vertexCount) UnloadMesh(v.path_done);
    if (v.path_todo.vertexCount) UnloadMesh(v.path_todo);
    surface_free(&v.surface);
    free(v.classes);
    player_free(v.player);
    if (font_is_ttf) UnloadFont(font);
    UnloadMaterial(v.mat);
    CloseWindow();
    return code;
}
