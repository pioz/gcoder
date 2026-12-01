/* extern "C" bridge between the Shape types of shape.h and Clipper2. The only C++ file of the project:
   no C++ exception leaves it (any one is reported and aborts, like an allocation failure in C). */

#include "shape.h"

#include "clipper2/clipper.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <map>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

using namespace Clipper2Lib;

namespace {

const double SCALE = 1e5;                 /* integer units per mm */
const double ARC_TOLERANCE = 0.002 * SCALE;

int64_t to_units(double mm) { return static_cast<int64_t>(std::llround(mm * SCALE)); }
double to_mm(int64_t units) { return static_cast<double>(units) / SCALE; }

template <typename List, typename T> void push(List *l, const T &v)
{
    if (l->count == l->cap) {
        l->cap = l->cap ? l->cap * 2 : 8;
        void *p = std::realloc(l->items, static_cast<size_t>(l->cap) * sizeof *l->items);
        if (!p) std::abort();
        l->items = static_cast<decltype(l->items)>(p);
    }
    l->items[l->count++] = v;
}

double *alloc_xy(size_t n)
{
    double *xy = static_cast<double *>(std::malloc((n ? n : 1) * 2 * sizeof(double)));
    if (!xy) std::abort();
    return xy;
}

/* Runs f; a C++ exception becomes a message and abort() instead of crossing into C. */
template <typename F> void guarded(const char *what, F f)
{
    try {
        f();
    } catch (const std::exception &e) {
        std::fprintf(stderr, "gcoder: %s: %s\n", what, e.what());
        std::abort();
    } catch (...) {
        std::fprintf(stderr, "gcoder: %s: unknown error\n", what);
        std::abort();
    }
}

/* A Clipper call that reports failure would otherwise leave an empty or partial result that reads as
   "no material": make it a fatal internal error (guarded() reports it and aborts). */
void must(bool ok)
{
    if (!ok) throw std::runtime_error("Clipper2 could not complete the operation (internal error)");
}

/* Twice the signed area, exact enough for orientation in integer units. */
double area2(const Path64 &p)
{
    double a = 0;
    for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
        a += static_cast<double>(p[j].x) * static_cast<double>(p[i].y) - static_cast<double>(p[i].x) * static_cast<double>(p[j].y);
    return a;
}

/* The input coordinates behind each rounded point, so that vertices a result shares with its inputs
   come back exactly as given and only new vertices carry the rounding to 1e-5 mm. */
class ExactPoints {
public:
    Point64 add(double x, double y)
    {
        Point64 q(to_units(x), to_units(y));
        map_.emplace(key(q), std::make_pair(x, y));
        return q;
    }
    void restore(const Point64 &q, double *x, double *y) const
    {
        auto it = map_.find(key(q));
        if (it != map_.end()) { *x = it->second.first; *y = it->second.second; }
        else { *x = to_mm(q.x); *y = to_mm(q.y); }
    }
private:
    struct Hash {
        size_t operator()(const std::pair<int64_t, int64_t> &k) const
        {
            return std::hash<int64_t>()(k.first) ^ (std::hash<int64_t>()(k.second) * 0x9e3779b97f4a7c15ULL);
        }
    };
    static std::pair<int64_t, int64_t> key(const Point64 &q) { return { q.x, q.y }; }
    std::unordered_map<std::pair<int64_t, int64_t>, std::pair<double, double>, Hash> map_;
};

void restore(const ExactPoints *ex, const Point64 &q, double *x, double *y)
{
    if (ex) ex->restore(q, x, y);
    else { *x = to_mm(q.x); *y = to_mm(q.y); }
}

/* Rounds to units, dropping consecutive duplicates and the repeated closing point. */
Path64 ring_path(const double *xy, int n, ExactPoints *ex)
{
    Path64 p;
    p.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; i++) {
        Point64 q = ex ? ex->add(xy[2 * i], xy[2 * i + 1]) : Point64(to_units(xy[2 * i]), to_units(xy[2 * i + 1]));
        if (p.empty() || !(p.back() == q)) p.push_back(q);
    }
    while (p.size() > 1 && p.back() == p.front()) p.pop_back();
    return p;
}

Paths64 shape_paths(const Shape *s, ExactPoints *ex, bool outer_only = false)
{
    Paths64 ps;
    for (int i = 0; i < s->count; i++) {
        if (outer_only && ring_area(&s->items[i]) <= 0) continue;
        Path64 p = ring_path(s->items[i].xy, s->items[i].n, ex);
        if (p.size() >= 3) ps.push_back(std::move(p));
    }
    return ps;
}

/* Appends p as a ring, counter-clockwise when outer, clockwise when a hole. */
void push_ring(Shape *out, const Path64 &p, bool outer, const ExactPoints *ex)
{
    if (p.size() < 3) return;
    double a = area2(p);
    if (a == 0) return;
    bool reverse = (a > 0) != outer;
    Ring r = { alloc_xy(p.size()), static_cast<int>(p.size()) };
    for (size_t i = 0; i < p.size(); i++) {
        restore(ex, p[reverse ? p.size() - 1 - i : i], &r.xy[2 * i], &r.xy[2 * i + 1]);
    }
    push(out, r);
}

/* An outer node, then its holes, then the islands inside those holes. */
void push_outer(Shape *out, const PolyPath64 &outer, const ExactPoints *ex)
{
    push_ring(out, outer.Polygon(), true, ex);
    for (const auto &hole : outer) push_ring(out, hole->Polygon(), false, ex);
    for (const auto &hole : outer)
        for (const auto &island : *hole) push_outer(out, *island, ex);
}

void tree_to_shape(const PolyTree64 &tree, Shape *out, const ExactPoints *ex)
{
    for (const auto &outer : tree) push_outer(out, *outer, ex);
}

void boolean_op(ClipType ct, const Shape *a, const Shape *b, Shape *out)
{
    std::memset(out, 0, sizeof *out);
    guarded("polygon boolean", [&] {
        ExactPoints ex;
        Clipper64 c;
        c.AddSubject(shape_paths(a, &ex));
        c.AddClip(shape_paths(b, &ex));
        PolyTree64 tree;
        must(c.Execute(ct, FillRule::NonZero, tree));
        tree_to_shape(tree, out, &ex);
    });
}

void offset_paths(const Paths64 &in, double delta, PolyTree64 &tree)
{
    ClipperOffset co(2.0, ARC_TOLERANCE);
    co.AddPaths(in, JoinType::Round, EndType::Polygon);
    co.Execute(delta * SCALE, tree);
    must(co.ErrorCode() == 0);
}

/* Chains segments into loops through their (rounded) shared endpoints. A chain that does not close
   on its own is closed by a straight chord and clears *all_closed. */
Paths64 chain_segments(const SegList *segs, ExactPoints *ex, bool *all_closed)
{
    std::vector<std::pair<Point64, Point64>> s;
    s.reserve(static_cast<size_t>(segs->count));
    for (int i = 0; i < segs->count; i++) {
        Point64 a = ex->add(segs->items[i].ax, segs->items[i].ay);
        Point64 b = ex->add(segs->items[i].bx, segs->items[i].by);
        if (!(a == b)) s.emplace_back(a, b);
    }
    std::map<std::pair<int64_t, int64_t>, std::vector<int>> at;
    for (size_t i = 0; i < s.size(); i++) {
        at[{ s[i].first.x, s[i].first.y }].push_back(static_cast<int>(i));
        at[{ s[i].second.x, s[i].second.y }].push_back(static_cast<int>(i));
    }
    std::vector<bool> used(s.size(), false);
    /* The unused segment touching p, and its other end; false when there is none. */
    auto next = [&](const Point64 &p, Point64 &other) {
        for (int i : at[{ p.x, p.y }]) {
            if (used[static_cast<size_t>(i)]) continue;
            used[static_cast<size_t>(i)] = true;
            other = s[static_cast<size_t>(i)].first == p ? s[static_cast<size_t>(i)].second : s[static_cast<size_t>(i)].first;
            return true;
        }
        return false;
    };
    Paths64 loops;
    for (size_t i = 0; i < s.size(); i++) {
        if (used[i]) continue;
        used[i] = true;
        Path64 fwd = { s[i].first, s[i].second };
        Point64 q;
        while (!(fwd.back() == fwd.front()) && next(fwd.back(), q)) fwd.push_back(q);
        if (fwd.back() == fwd.front()) {
            fwd.pop_back();
        } else {
            Path64 back;     /* an open chain: extend it from its start as well */
            Point64 head = fwd.front();
            while (next(head, q)) { back.push_back(q); head = q; }
            Path64 joined(back.rbegin(), back.rend());
            joined.insert(joined.end(), fwd.begin(), fwd.end());
            fwd.swap(joined);
            if (fwd.back() == fwd.front()) fwd.pop_back();
            else *all_closed = false;
        }
        if (fwd.size() >= 3) loops.push_back(std::move(fwd));
    }
    return loops;
}

Polyline make_polyline(const Path64 &p, bool closed, const ExactPoints *ex)
{
    Polyline pl = { alloc_xy(p.size()), 0, closed };
    for (size_t i = 0; i < p.size(); i++) {
        const Point64 &q = p[i];
        if (i > 0 && q == p[i - 1]) continue;
        restore(ex, q, &pl.xy[2 * pl.n], &pl.xy[2 * pl.n + 1]);
        pl.n++;
    }
    return pl;
}

/* Index along `ring` of the edge nearest q, plus the fraction along it: a position on the loop. */
double ring_position(const Path64 &ring, const Point64 &q)
{
    double best = INFINITY, pos = 0;
    for (size_t i = 0; i < ring.size(); i++) {
        const Point64 &a = ring[i], &b = ring[(i + 1) % ring.size()];
        double dx = static_cast<double>(b.x - a.x), dy = static_cast<double>(b.y - a.y);
        double px = static_cast<double>(q.x - a.x), py = static_cast<double>(q.y - a.y);
        double len2 = dx * dx + dy * dy, t = len2 > 0 ? (px * dx + py * dy) / len2 : 0;
        t = t < 0 ? 0 : t > 1 ? 1 : t;
        double d = std::hypot(px - t * dx, py - t * dy);
        if (d < best) { best = d; pos = static_cast<double>(i) + t; }
    }
    return pos;
}

/* Reverses `piece` if it runs against the ring's direction. */
void follow_ring(const Path64 &ring, Path64 &piece)
{
    if (piece.size() < 2) return;
    /* The midpoint of the first edge has a well-defined position; compare it with the first point. */
    const Point64 &a = piece[0], &b = piece[1];
    Point64 mid((a.x + b.x) / 2, (a.y + b.y) / 2);
    double n = static_cast<double>(ring.size());
    double d = ring_position(ring, mid) - ring_position(ring, a);
    if (d > n / 2) d -= n;
    if (d < -n / 2) d += n;
    if (d < 0) std::reverse(piece.begin(), piece.end());
}

void clip_one_ring(const Path64 &ring, const Paths64 &clip, PolylineList *out, const ExactPoints *ex)
{
    Path64 open = ring;
    open.push_back(ring.front());
    Clipper64 c;
    c.AddOpenSubject({ open });
    c.AddClip(clip);
    Paths64 closed, pieces;
    must(c.Execute(ClipType::Intersection, FillRule::NonZero, closed, pieces));
    for (Path64 &p : pieces) follow_ring(ring, p);

    const Point64 &seam = ring.front();
    if (pieces.size() == 1 && pieces[0].size() > 2 && pieces[0].front() == seam && pieces[0].back() == seam) {
        Path64 loop = pieces[0];
        loop.pop_back();
        push(out, make_polyline(loop, true, ex));
        return;
    }
    /* The piece ending at the seam continues into the piece starting there. */
    int ending = -1, starting = -1;
    for (size_t i = 0; i < pieces.size(); i++) {
        if (pieces[i].back() == seam && ending < 0) ending = static_cast<int>(i);
        else if (pieces[i].front() == seam && starting < 0) starting = static_cast<int>(i);
    }
    if (ending >= 0 && starting >= 0 && ending != starting) {
        Path64 &e = pieces[static_cast<size_t>(ending)];
        Path64 &s = pieces[static_cast<size_t>(starting)];
        e.insert(e.end(), s.begin() + 1, s.end());
        s.clear();
    }
    for (const Path64 &p : pieces)
        if (p.size() >= 2) push(out, make_polyline(p, false, ex));
}

} // namespace

extern "C" {

bool shape_from_segments(const SegList *segs, Shape *out)
{
    std::memset(out, 0, sizeof *out);
    bool all_closed = true;
    guarded("shape_from_segments", [&] {
        ExactPoints ex;
        Clipper64 c;
        c.AddSubject(chain_segments(segs, &ex, &all_closed));
        PolyTree64 tree;
        must(c.Execute(ClipType::Union, FillRule::EvenOdd, tree));
        tree_to_shape(tree, out, &ex);
    });
    return all_closed;
}

void shape_from_triangles_xy(const Mesh *m, Shape *out)
{
    std::memset(out, 0, sizeof *out);
    guarded("shape_from_triangles_xy", [&] {
        ExactPoints ex;
        Paths64 tris;
        for (int i = 0; i < m->nt; i++) {
            Path64 t;
            for (int k = 0; k < 3; k++) {
                const double *v = m->v[m->t[i][k]];
                t.push_back(ex.add(v[0], v[1]));
            }
            double a = area2(t);
            if (a == 0) continue;            /* vertical faces project to nothing */
            if (a < 0) std::reverse(t.begin(), t.end());
            tris.push_back(std::move(t));
        }
        Clipper64 c;
        c.AddSubject(tris);
        PolyTree64 tree;
        must(c.Execute(ClipType::Union, FillRule::NonZero, tree));
        tree_to_shape(tree, out, &ex);
    });
}

void shape_union(const Shape *a, const Shape *b, Shape *out) { boolean_op(ClipType::Union, a, b, out); }
void shape_difference(const Shape *a, const Shape *b, Shape *out) { boolean_op(ClipType::Difference, a, b, out); }
void shape_intersection(const Shape *a, const Shape *b, Shape *out) { boolean_op(ClipType::Intersection, a, b, out); }

void shape_offset(const Shape *a, double delta, Shape *out)
{
    std::memset(out, 0, sizeof *out);
    guarded("shape_offset", [&] {
        PolyTree64 tree;
        offset_paths(shape_paths(a, nullptr), delta, tree);
        tree_to_shape(tree, out, nullptr);
    });
}

void shape_from_swept_segments(const SegList *segs, double r, Shape *out)
{
    std::memset(out, 0, sizeof *out);
    if (segs->count == 0) return;
    guarded("shape_from_swept_segments", [&] {
        Paths64 ps;
        for (int i = 0; i < segs->count; i++) {
            const Seg2 &s = segs->items[i];
            ps.push_back({ Point64(to_units(s.ax), to_units(s.ay)), Point64(to_units(s.bx), to_units(s.by)) });
        }
        ClipperOffset co(2.0, ARC_TOLERANCE);
        co.AddPaths(ps, JoinType::Round, EndType::Round);
        PolyTree64 tree;
        co.Execute(r * SCALE, tree);
        must(co.ErrorCode() == 0);
        tree_to_shape(tree, out, nullptr);
    });
}

void shape_open(const Shape *a, double r, Shape *out)
{
    std::memset(out, 0, sizeof *out);
    guarded("shape_open", [&] {
        PolyTree64 shrunk, grown;
        offset_paths(shape_paths(a, nullptr), -r, shrunk);
        offset_paths(PolyTreeToPaths64(shrunk), r, grown);
        tree_to_shape(grown, out, nullptr);
    });
}

void shape_split(const Shape *a, ShapeList *out)
{
    std::memset(out, 0, sizeof *out);
    guarded("shape_split", [&] {
        ExactPoints ex;
        Clipper64 c;
        c.AddSubject(shape_paths(a, &ex));
        PolyTree64 tree;
        must(c.Execute(ClipType::Union, FillRule::NonZero, tree));
        std::vector<const PolyPath64 *> outers;
        for (const auto &o : tree) outers.push_back(o.get());
        for (size_t i = 0; i < outers.size(); i++) {
            Shape s = { nullptr, 0, 0 };
            push_ring(&s, outers[i]->Polygon(), true, &ex);
            for (const auto &hole : *outers[i]) {
                push_ring(&s, hole->Polygon(), false, &ex);
                for (const auto &island : *hole) outers.push_back(island.get());
            }
            push(out, s);
        }
    });
}

void shape_simplify(const Shape *a, double eps, Shape *out)
{
    std::memset(out, 0, sizeof *out);
    guarded("shape_simplify", [&] {
        Clipper64 c;
        c.AddSubject(SimplifyPaths(shape_paths(a, nullptr), eps * SCALE, true));
        PolyTree64 tree;
        must(c.Execute(ClipType::Union, FillRule::NonZero, tree));    /* dropping vertices can make rings touch */
        tree_to_shape(tree, out, nullptr);
    });
}

void shape_fill_holes(const Shape *a, Shape *out)
{
    std::memset(out, 0, sizeof *out);
    guarded("shape_fill_holes", [&] {
        ExactPoints ex;
        Clipper64 c;
        c.AddSubject(shape_paths(a, &ex, true));
        PolyTree64 tree;
        must(c.Execute(ClipType::Union, FillRule::NonZero, tree));
        for (const auto &o : tree) push_ring(out, o->Polygon(), true, &ex);
    });
}

void shape_clip_rings(const Shape *paths, const Shape *clip, PolylineList *out)
{
    std::memset(out, 0, sizeof *out);
    guarded("shape_clip_rings", [&] {
        ExactPoints ex;
        Paths64 c = shape_paths(clip, &ex);
        for (int i = 0; i < paths->count; i++) {
            Path64 ring = ring_path(paths->items[i].xy, paths->items[i].n, &ex);
            if (ring.size() >= 2) clip_one_ring(ring, c, out, &ex);
        }
    });
}

} // extern "C"
