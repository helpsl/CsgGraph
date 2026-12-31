#include <CsgGraph/Design.hpp>
#include <CsgGraph/Pieces.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <utility>

// The same operations as Parser.cpp evaluates, each on lists of convex polyhedra instead of
// solids. A cut splits what it meets along the tool's faces and drops what is inside.

namespace csg {

namespace {

using nlohmann::json;
constexpr double kPi = std::numbers::pi;

struct V2 {
    double x = 0, y = 0;
    V2 operator+(V2 o) const { return {x + o.x, y + o.y}; }
    V2 operator-(V2 o) const { return {x - o.x, y - o.y}; }
    V2 operator*(double k) const { return {x * k, y * k}; }
};
double dot(V2 a, V2 b) { return a.x * b.x + a.y * b.y; }
double cross(V2 a, V2 b) { return a.x * b.y - a.y * b.x; }
double length(V2 a) { return std::hypot(a.x, a.y); }

struct V3 {
    double x = 0, y = 0, z = 0;
    V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    V3 operator-() const { return {-x, -y, -z}; }
    V3 operator*(double k) const { return {x * k, y * k, z * k}; }
    double operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
    double& operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
};
double dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 cross(const V3& a, const V3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
double length(const V3& a) { return std::sqrt(dot(a, a)); }
V3 unit(const V3& a) {
    const double l = length(a);
    return l > 0 ? a * (1 / l) : V3{0, 0, 1};
}
V3 min(const V3& a, const V3& b) { return {std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z)}; }
V3 max(const V3& a, const V3& b) { return {std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z)}; }

// Columns x, y, z (a rotation, or a reflection) times scale, then moved.
struct Place {
    V3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1}, at;
    double scale = 1;
    V3 turn(const V3& p) const { return x * p.x + y * p.y + z * p.z; }
    V3 operator()(const V3& p) const { return turn(p) * scale + at; }
    bool mirrors() const { return dot(cross(x, y), z) < 0; }
};

Place about(const V3& axis, double angle, const V3& through = {}) {
    const V3 a = unit(axis);
    const double c = std::cos(angle), s = std::sin(angle);
    auto turned = [&](const V3& p) { return p * c + cross(a, p) * s + a * (dot(a, p) * (1 - c)); };
    Place r;
    r.x = turned({1, 0, 0}), r.y = turned({0, 1, 0}), r.z = turned({0, 0, 1});
    r.at = through - r.turn(through);
    return r;
}

// gp_Ax2's X direction for a given main direction: where OpenCASCADE starts a circle or a profile.
V3 startX(const V3& v) {
    const double a = std::abs(v.x), b = std::abs(v.y), c = std::abs(v.z);
    V3 d;
    if (b <= a && b <= c)
        d = a > c ? V3{-v.z, 0, v.x} : V3{v.z, 0, -v.x};
    else if (a <= b && a <= c)
        d = b > c ? V3{0, -v.z, v.y} : V3{0, v.z, -v.y};
    else
        d = a > b ? V3{-v.y, v.x, 0} : V3{v.y, -v.x, 0};
    return unit(d);
}

struct Face {
    std::vector<int> v;   // counter-clockwise from outside
    V3 n;
    double d = 0;         // n . p + d is 0 on it, less inside
};

struct Exact {   // what a polyhedron stands for, while nothing has cut it
    Piece::Kind kind = Piece::Kind::Hull;
    V3 at, x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    V3 size;
};

struct Convex {
    std::vector<V3> v;
    std::vector<Face> f;
    V3 lo, hi;
    std::optional<Exact> exact;
};
using Pieces = std::vector<Convex>;

struct TooMany : std::runtime_error {
    TooMany() : std::runtime_error("too many pieces") {}
};

void measure(Convex& c) {
    c.lo = c.hi = c.v.front();
    for (const V3& p : c.v)
        c.lo = min(c.lo, p), c.hi = max(c.hi, p);
}

// From its faces' corners (either way round): corners in one place made one, faces with no area dropped.
std::optional<Convex> solid(const std::vector<std::vector<V3>>& faces) {
    Convex c;
    auto index = [&](const V3& p) {
        for (size_t i = 0; i < c.v.size(); ++i)
            if (std::abs(c.v[i].x - p.x) < 1e-6 && std::abs(c.v[i].y - p.y) < 1e-6 && std::abs(c.v[i].z - p.z) < 1e-6)
                return static_cast<int>(i);
        c.v.push_back(p);
        return static_cast<int>(c.v.size() - 1);
    };
    for (const auto& corners : faces) {
        Face f;
        for (const V3& p : corners) {
            const int i = index(p);
            if (f.v.empty() || (f.v.back() != i && f.v.front() != i))
                f.v.push_back(i);
        }
        if (f.v.size() >= 3)
            c.f.push_back(std::move(f));
    }
    if (c.v.size() < 4 || c.f.size() < 4)
        return std::nullopt;
    V3 middle;
    for (const V3& p : c.v)
        middle = middle + p;
    middle = middle * (1.0 / static_cast<double>(c.v.size()));
    for (auto it = c.f.begin(); it != c.f.end();) {
        V3 n;   // (Newell)
        for (size_t i = 0; i < it->v.size(); ++i)
            n = n + cross(c.v[it->v[i]] - middle, c.v[it->v[(i + 1) % it->v.size()]] - middle);
        if (length(n) < 1e-9) {
            it = c.f.erase(it);
            continue;
        }
        it->n = unit(n);
        double d = 0;
        for (int i : it->v)
            d -= dot(it->n, c.v[i]);
        it->d = d / static_cast<double>(it->v.size());
        if (dot(it->n, middle) + it->d > 0) {
            it->n = -it->n, it->d = -it->d;
            std::reverse(it->v.begin(), it->v.end());
        }
        ++it;
    }
    measure(c);
    if (c.f.size() < 4 || std::min({c.hi.x - c.lo.x, c.hi.y - c.lo.y, c.hi.z - c.lo.z}) < 1e-6)
        return std::nullopt;
    return c;
}

// Between two outlines of as many corners, each corner joined to its like.
std::optional<Convex> between(const std::vector<V3>& a, const std::vector<V3>& b) {
    std::vector<std::vector<V3>> faces{a, b};
    for (size_t i = 0, n = a.size(); i < n; ++i)
        faces.push_back({a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]});
    return solid(faces);
}

// The hull of any points: those nearer each other than kApart taken as one, and each moved by up to a
// thousandth of a mm so no four lie in one plane. None if they are flat (or, with attempt, if it went wrong).
std::optional<Convex> hullOf(std::vector<V3> p, uint32_t attempt = 0) {
    constexpr double kApart = 0.05;
    std::sort(p.begin(), p.end(), [](const V3& a, const V3& b) { return std::tie(a.x, a.y, a.z) < std::tie(b.x, b.y, b.z); });
    {
        std::vector<V3> apart;
        for (const V3& q : p) {
            bool near = false;
            for (size_t i = apart.size(); i-- > 0 && q.x - apart[i].x < kApart && !near;)
                near = length(q - apart[i]) < kApart;
            if (!near)
                apart.push_back(q);
        }
        p = std::move(apart);
    }
    if (p.size() < 4)
        return std::nullopt;
    uint32_t seed = 1 + attempt;
    auto jitter = [&] {
        seed = seed * 1664525u + 1013904223u;
        return (static_cast<double>(seed >> 8) / 8388608.0 - 1.0) * 1e-3;
    };
    for (V3& q : p)
        q = q + V3{jitter(), jitter(), jitter()};
    // four far apart to start from
    int a = 0, b = 0, c = 0, d = 0;
    for (size_t i = 0; i < p.size(); ++i)
        if (p[i].x < p[a].x)
            a = static_cast<int>(i);
    double far = 0;
    for (size_t i = 0; i < p.size(); ++i)
        if (const double l = length(p[i] - p[a]); l > far)
            far = l, b = static_cast<int>(i);
    far = 0;
    const V3 ab = unit(p[b] - p[a]);
    for (size_t i = 0; i < p.size(); ++i)
        if (const double l = length(cross(p[i] - p[a], ab)); l > far)
            far = l, c = static_cast<int>(i);
    if (far < 1e-2)
        return std::nullopt;
    far = 0;
    const V3 n = unit(cross(p[b] - p[a], p[c] - p[a]));
    for (size_t i = 0; i < p.size(); ++i)
        if (const double l = std::abs(dot(p[i] - p[a], n)); l > far)
            far = l, d = static_cast<int>(i);
    if (far < 1e-2)
        return std::nullopt;
    struct Tri {
        std::array<int, 3> v;
        V3 n;
        double d;
    };
    const V3 inside = (p[a] + p[b] + p[c] + p[d]) * 0.25;
    std::vector<Tri> tris;
    auto add = [&](int i, int j, int k) {
        Tri t{{i, j, k}, cross(p[j] - p[i], p[k] - p[i]), 0};
        const double l = length(t.n);
        t.n = l > 1e-14 ? t.n * (1 / l) : V3{};
        t.d = -dot(t.n, p[i]);
        tris.push_back(t);
    };
    for (const auto& t : {std::array{a, b, c}, std::array{a, b, d}, std::array{a, c, d}, std::array{b, c, d}}) {
        const V3 m = cross(p[t[1]] - p[t[0]], p[t[2]] - p[t[0]]);
        dot(m, inside - p[t[0]]) > 0 ? add(t[0], t[2], t[1]) : add(t[0], t[1], t[2]);
    }
    std::vector<std::pair<int, int>> edges;
    for (size_t i = 0; i < p.size(); ++i) {
        const int at = static_cast<int>(i);
        if (at == a || at == b || at == c || at == d)
            continue;
        edges.clear();
        std::vector<Tri> kept;
        for (const Tri& t : tris) {
            if (dot(t.n, p[i] - p[t.v[0]]) > 1e-9) {
                for (int k = 0; k < 3; ++k)
                    edges.emplace_back(t.v[k], t.v[(k + 1) % 3]);
            } else {
                kept.push_back(t);
            }
        }
        if (edges.empty())
            continue;
        tris = std::move(kept);
        std::sort(edges.begin(), edges.end());
        for (const auto& [from, to] : edges)
            if (!std::binary_search(edges.begin(), edges.end(), std::pair{to, from}))
                add(from, to, at);
        if (tris.size() > 2 * p.size())   // (more than any hull has: a point on a face's plane, to rounding)
            return attempt < 4 ? hullOf(std::move(p), attempt + 1) : std::nullopt;
    }
    Convex out;
    std::vector<int> index(p.size(), -1);
    for (const Tri& t : tris) {
        // (a sliver along an edge says nothing of where the surface faces)
        const double longest = std::max({length(p[t.v[1]] - p[t.v[0]]), length(p[t.v[2]] - p[t.v[1]]), length(p[t.v[0]] - p[t.v[2]])});
        const double area = length(cross(p[t.v[1]] - p[t.v[0]], p[t.v[2]] - p[t.v[0]]));
        Face f;
        for (int k : t.v) {
            if (index[k] < 0)
                index[k] = static_cast<int>(out.v.size()), out.v.push_back(p[k]);
            f.v.push_back(index[k]);
        }
        if (area < 1e-2 * longest)
            f.n = {};
        else
            f.n = t.n, f.d = t.d;
        out.f.push_back(std::move(f));
    }
    if (out.v.size() < 4)
        return std::nullopt;
    measure(out);
    return out;
}

// Its faces' planes, one for each that differ.
std::vector<std::pair<V3, double>> planes(const Convex& c) {
    std::vector<std::pair<V3, double>> out;
    for (const Face& f : c.f) {
        if (dot(f.n, f.n) < 0.5)
            continue;
        bool same = false;
        for (const auto& [n, d] : out)
            if (dot(n, f.n) > 0.999999 && std::abs(dot(n, c.v[f.v[0]]) + d) < 1e-2) {
                same = true;
                break;
            }
        if (!same)
            out.emplace_back(f.n, f.d);
    }
    return out;
}

// The part of c where n . p + d is not above 0. None: nothing is left; whole: all of it is.
std::optional<Convex> below(const Convex& c, const V3& n, double d, bool& whole) {
    constexpr double kOn = 1e-5;
    std::vector<double> s(c.v.size());
    double most = -1e300, least = 1e300;
    for (size_t i = 0; i < c.v.size(); ++i) {
        s[i] = dot(n, c.v[i]) + d;
        if (std::abs(s[i]) < kOn)
            s[i] = 0;
        most = std::max(most, s[i]), least = std::min(least, s[i]);
    }
    whole = most <= 1e-4;
    if (whole || least >= -1e-4)
        return std::nullopt;
    Convex out;
    std::vector<int> moved(c.v.size(), -1);
    std::map<std::pair<int, int>, int> crossed;
    std::vector<int> cut;   // the corners on the plane
    auto keep = [&](int i) {
        if (moved[i] < 0) {
            moved[i] = static_cast<int>(out.v.size());
            out.v.push_back(c.v[i]);
            if (s[i] == 0)
                cut.push_back(moved[i]);
        }
        return moved[i];
    };
    for (const Face& f : c.f) {
        Face g{{}, f.n, f.d};
        for (size_t k = 0; k < f.v.size(); ++k) {
            const int i = f.v[k], j = f.v[(k + 1) % f.v.size()];
            if (s[i] <= 0)
                g.v.push_back(keep(i));
            if ((s[i] < 0 && s[j] > 0) || (s[i] > 0 && s[j] < 0)) {
                auto [it, fresh] = crossed.try_emplace(std::minmax(i, j), static_cast<int>(out.v.size()));
                if (fresh) {
                    out.v.push_back(c.v[i] + (c.v[j] - c.v[i]) * (s[i] / (s[i] - s[j])));
                    cut.push_back(it->second);
                }
                g.v.push_back(it->second);
            }
        }
        if (g.v.size() >= 3)
            out.f.push_back(std::move(g));
    }
    if (cut.size() < 3 || out.v.size() < 4 || out.f.size() < 3)
        return std::nullopt;
    V3 middle;
    for (int i : cut)
        middle = middle + out.v[i];
    middle = middle * (1.0 / static_cast<double>(cut.size()));
    const V3 u = startX(n), w = cross(n, u);
    std::vector<std::pair<double, int>> round;
    for (int i : cut) {
        const V3 r = out.v[i] - middle;
        round.emplace_back(std::atan2(dot(r, w), dot(r, u)), i);
    }
    std::sort(round.begin(), round.end());
    Face cap{{}, n, d};
    for (const auto& [angle, i] : round)
        cap.v.push_back(i);
    out.f.push_back(std::move(cap));
    measure(out);
    return out;
}

Pieces moved(Pieces ps, const Place& m) {
    for (Convex& c : ps) {
        for (V3& p : c.v)
            p = m(p);
        for (Face& f : c.f) {
            if (dot(f.n, f.n) > 0.5) {
                f.n = m.turn(f.n);
                f.d = f.d * m.scale - dot(f.n, m.at);
            }
            if (m.mirrors())
                std::reverse(f.v.begin(), f.v.end());
        }
        if (c.exact) {
            Exact& e = *c.exact;
            e.at = m(e.at), e.x = m.turn(e.x), e.y = m.turn(e.y), e.z = m.turn(e.z), e.size = e.size * m.scale;
            if (m.mirrors())
                e.x = -e.x;   // (all of them look the same mirrored)
        }
        measure(c);
    }
    return ps;
}

// How far p is outside c (less than 0: inside); near corners a little less than it is.
double outside(const Convex& c, const V3& p) {
    double most = -1e300;
    for (const Face& f : c.f)
        if (dot(f.n, f.n) > 0.5)
            most = std::max(most, dot(f.n, p) + f.d);
    return most;
}
double outsideBox(const Convex& c, const V3& p) {
    const V3 a = max(max(c.lo - p, p - c.hi), V3{});
    return length(a);
}

// Whether they share more than their surfaces (within by; less than 0: whether they come that near).
bool meet(const Convex& a, const Convex& b, double by) {
    for (int k = 0; k < 3; ++k)
        if (a.hi[k] < b.lo[k] + by || b.hi[k] < a.lo[k] + by)
            return false;
    auto apart = [by](const Convex& a, const Convex& b) {
        for (const Face& f : a.f) {
            if (dot(f.n, f.n) < 0.5)
                continue;
            double least = 1e300;
            for (const V3& p : b.v)
                least = std::min(least, dot(f.n, p) + f.d);
            if (least > -by)
                return true;
        }
        return false;
    };
    return !apart(a, b) && !apart(b, a);
}

// How thin it is, at least: the deepest any plane of its own sees it.
double thickness(const Convex& c) {
    double least = 1e300;
    for (const Face& f : c.f) {
        if (dot(f.n, f.n) < 0.5)
            continue;
        double deepest = 0;
        for (const V3& p : c.v)
            deepest = std::max(deepest, -(dot(f.n, p) + f.d));
        least = std::min(least, deepest);
    }
    return least;
}

// The box these fit, smallest side first: along the axes, or along their own spread if that is smaller.
struct Around {
    std::array<double, 3> size{1e300, 1e300, 1e300};
    std::array<V3, 3> axis;
    V3 middle;
};
Around sizes(const std::vector<const Convex*>& ps) {
    V3 middle;
    double n = 0;
    for (const Convex* c : ps)
        for (const V3& p : c->v)
            middle = middle + p, ++n;
    middle = middle * (1 / n);
    double a[3][3] = {};
    for (const Convex* c : ps)
        for (const V3& q : c->v) {
            const V3 p = q - middle;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    a[i][j] += p[i] * p[j];
        }
    double r[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};   // (Jacobi)
    for (int sweep = 0; sweep < 24; ++sweep)
        for (const auto& [i, j] : {std::pair{0, 1}, std::pair{0, 2}, std::pair{1, 2}}) {
            if (std::abs(a[i][j]) < 1e-12)
                continue;
            const double t = 0.5 * std::atan2(2 * a[i][j], a[j][j] - a[i][i]), c = std::cos(t), s = std::sin(t);
            for (int k = 0; k < 3; ++k) {
                const double x = a[k][i], y = a[k][j];
                a[k][i] = c * x - s * y, a[k][j] = s * x + c * y;
            }
            for (int k = 0; k < 3; ++k) {
                const double x = a[i][k], y = a[j][k];
                a[i][k] = c * x - s * y, a[j][k] = s * x + c * y;
            }
            for (int k = 0; k < 3; ++k) {
                const double x = r[k][i], y = r[k][j];
                r[k][i] = c * x - s * y, r[k][j] = s * x + c * y;
            }
        }
    Around best;
    for (int which = 0; which < 2; ++which) {
        std::array<std::pair<double, int>, 3> e;
        Around now;
        for (int k = 0; k < 3; ++k) {
            const V3 axis = which ? V3{r[0][k], r[1][k], r[2][k]} : V3{k == 0 ? 1. : 0., k == 1 ? 1. : 0., k == 2 ? 1. : 0.};
            double lo = 1e300, hi = -1e300;
            for (const Convex* c : ps)
                for (const V3& p : c->v)
                    lo = std::min(lo, dot(axis, p)), hi = std::max(hi, dot(axis, p));
            e[k] = {hi - lo, k};
            now.axis[k] = axis;
            now.middle = now.middle + axis * ((lo + hi) / 2);
        }
        std::sort(e.begin(), e.end());
        const auto axes = now.axis;
        for (int k = 0; k < 3; ++k)
            now.size[k] = e[k].first, now.axis[k] = axes[e[k].second];
        if (now.size[0] * now.size[1] * now.size[2] < best.size[0] * best.size[1] * best.size[2])
            best = now;
    }
    return best;
}

// ---- curves -------------------------------------------------------------

template <typename V>
double span(const V& a, const V& b) { return length(b - a); }

// The cubic C2 curve OpenCASCADE's GeomAPI_Interpolate puts through points: knots by the chords' lengths, the
// ends' tangents (where not given) those of the cubic through the four points there. perSpan points for each
// span, and the last.
template <typename V>
std::vector<V> curveThrough(const std::vector<V>& p, int perSpan, const V* first = nullptr, const V* last = nullptr) {
    const size_t n = p.size();
    if (n < 3)
        return p;
    std::vector<double> t(n, 0.0);
    for (size_t i = 1; i < n; ++i)
        t[i] = t[i - 1] + std::max(1e-9, span(p[i - 1], p[i]));
    const size_t k = std::min<size_t>(n - 1, 3);
    auto end = [&](bool atLast) {
        auto T = [&](size_t j) { return atLast ? t[n - 1 - j] : t[j]; };
        auto P = [&](size_t j) { return atLast ? p[n - 1 - j] : p[j]; };
        V out = P(0) * 0.0;
        double own = 0;
        for (size_t j = 1; j <= k; ++j) {
            own += 1 / (T(0) - T(j));
            double w = 1 / (T(j) - T(0));
            for (size_t m = 1; m <= k; ++m)
                if (m != j)
                    w *= (T(0) - T(m)) / (T(j) - T(m));
            out = out + P(j) * w;
        }
        return out + P(0) * own;
    };
    std::vector<V> m(n);
    m[0] = first ? *first : end(false);
    m[n - 1] = last ? *last : end(true);
    // (the inner tangents: a tridiagonal system)
    std::vector<double> c(n, 0.0);
    std::vector<V> r(n);
    r[0] = m[0];
    for (size_t i = 1; i + 1 < n; ++i) {
        const double a = 1 / (t[i] - t[i - 1]), b = 1 / (t[i + 1] - t[i]);
        const V rhs = (p[i] - p[i - 1]) * (3 * a * a) + (p[i + 1] - p[i]) * (3 * b * b);
        const double w = 2 * (a + b) - a * c[i - 1];
        c[i] = b / w;
        r[i] = (rhs - r[i - 1] * a) * (1 / w);
    }
    for (size_t i = n - 2; i >= 1; --i)
        m[i] = r[i] - m[i + 1] * c[i];
    std::vector<V> out;
    for (size_t i = 0; i + 1 < n; ++i) {
        const double h = t[i + 1] - t[i];
        for (int j = 0; j < perSpan; ++j) {
            const double u = static_cast<double>(j) / perSpan, u2 = u * u, u3 = u2 * u;
            out.push_back(p[i] * (2 * u3 - 3 * u2 + 1) + m[i] * (h * (u3 - 2 * u2 + u)) + p[i + 1] * (3 * u2 - 2 * u3) +
                          m[i + 1] * (h * (u3 - u2)));
        }
    }
    out.push_back(p.back());
    return out;
}

// Fewer points, none left out farther than by from the line without it.
template <typename V>
void thin(const std::vector<V>& p, size_t from, size_t to, double by, std::vector<V>& out) {
    double most = 0;
    size_t at = from;
    const V d = p[to] - p[from];
    const double l2 = dot(d, d);
    for (size_t i = from + 1; i < to; ++i) {
        const double u = l2 > 0 ? std::clamp(dot(p[i] - p[from], d) / l2, 0.0, 1.0) : 0.0;
        if (const double e = length(p[i] - p[from] - d * u); e > most)
            most = e, at = i;
    }
    if (most > by) {
        thin(p, from, at, by, out);
        thin(p, at, to, by, out);
    } else {
        out.push_back(p[to]);
    }
}
template <typename V>
std::vector<V> thinned(const std::vector<V>& p, double by) {
    if (p.size() < 3)
        return p;
    std::vector<V> out{p[0]};
    thin(p, 0, p.size() - 1, by, out);
    return out;
}

int sides(double radius, double angle, double chord) {
    const double full = 2 * kPi;
    if (radius <= chord)
        return std::max(3, static_cast<int>(8 * angle / full));
    const double n = angle / (2 * std::acos(std::max(-1.0, 1 - chord / radius)));
    return static_cast<int>(std::min(std::max({std::ceil(n), 8 * angle / full, 1.0}), 64.0));
}
// Halfway between a round thing's corners on its circle and its flats on it.
double fit(double angle) { return 0.5 * (1 + 1 / std::cos(angle / 2)); }

double area(const std::vector<V2>& p) {
    double a = 0;
    for (size_t i = 0; i < p.size(); ++i)
        a += cross(p[i], p[(i + 1) % p.size()]);
    return a / 2;
}

class Deriver {
public:
    explicit Deriver(const PieceQuality& q) : q(q) {}

    // A Cut or Common in it that is made as outlines (turnedAbout).
    bool cutsTurned(const json& o) const {
        if (o.is_object())
            if (const auto t = o.find("type"); t != o.end() && (*t == "Cut" || *t == "Common") && turnedAbout(o))
                return true;
        if (o.is_structured())
            for (const json& c : o)
                if (c.is_structured() && cutsTurned(c))
                    return true;
        return false;
    }

    Pieces run(const json& document) {
        if (document.contains("library"))
            library = &document.at("library");
        return node(document.at("operation"));
    }

private:
    const PieceQuality& q;
    const json* library = nullptr;
    std::unordered_map<std::string, Pieces> instances;   // of the library, made once
    std::vector<std::string> within;

    static double number(const json& n, const char* key) { return n.at(key).get<double>(); }
    static double number(const json& n, const char* key, double without) { return n.value(key, without); }
    static V3 vector(const json& a) { return {a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()}; }

    void check(size_t count) const {
        if (count > 2 * static_cast<size_t>(q.mostPieces))
            throw TooMany();
    }

    // ---- outlines --------------------------------------------------------

    std::vector<V2> outline(const json& o) const {
        struct Corner {
            V2 p;
            double r = 0;
        };
        std::vector<Corner> c;
        for (const auto& row : o.at("profile"))
            c.push_back({{row.at(0).get<double>(), row.at(1).get<double>()}, row.size() > 2 ? row.at(2).get<double>() : 0.0});
        if (c.size() > 1 && length(c.front().p - c.back().p) < 1e-9)
            c.pop_back();
        const size_t n = c.size();
        if (n < 3)
            throw std::runtime_error("an outline of fewer than 3 points");
        const double fine = 0.35 * q.chord;
        std::vector<V2> out;
        if (o.value("smooth", false)) {
            std::vector<V2> p;
            for (const Corner& k : c)
                p.push_back(k.p);
            // (closed: it starts with the tangent of the cubic through its first four points, and ends with it)
            std::vector<V2> lead(p.begin(), p.begin() + static_cast<std::ptrdiff_t>(std::min<size_t>(n, 4)));
            p.push_back(p.front());
            double t[4] = {};
            for (size_t i = 1; i < lead.size(); ++i)
                t[i] = t[i - 1] + std::max(1e-9, length(lead[i] - lead[i - 1]));
            V2 tangent{};
            const size_t k = n == 3 ? 2 : lead.size() - 1;
            double own = 0;
            for (size_t j = 1; j <= k; ++j) {
                own -= 1 / t[j];
                double w = 1 / t[j];
                for (size_t m = 1; m <= k; ++m)
                    if (m != j)
                        w *= -t[m] / (t[j] - t[m]);
                tangent = tangent + lead[j] * w;
            }
            tangent = tangent + lead[0] * own;
            const std::vector<V2> curve = curveThrough(p, 8, &tangent, &tangent);
            // (thinned in two halves: a closed one has no ends)
            const size_t half = curve.size() / 2;
            out.push_back(curve[0]);
            thin(curve, 0, half, fine, out);
            thin(curve, half, curve.size() - 1, fine, out);
            out.pop_back();
            return out;
        }
        std::vector<const json*> curves(n, nullptr);
        if (o.contains("curves"))
            for (const auto& k : o.at("curves"))
                if (const int from = k.value("from", -1); from >= 0 && from < static_cast<int>(n))
                    curves[from] = &k;
        for (size_t i = 0; i < n;) {
            if (curves[i]) {
                const size_t to = curves[i]->at("to").get<size_t>();
                if (to >= n || to < i + 2)
                    throw std::runtime_error("an outline's curve out of order");
                std::vector<V2> p;
                for (size_t k = i; k <= to; ++k)
                    p.push_back(c[k].p);
                V2 a, b;
                const bool hasA = curves[i]->contains("startTangent"), hasB = curves[i]->contains("endTangent");
                if (hasA)
                    a = {(*curves[i])["startTangent"].at(0).get<double>(), (*curves[i])["startTangent"].at(1).get<double>()}, a = a * (1 / length(a));
                if (hasB)
                    b = {(*curves[i])["endTangent"].at(0).get<double>(), (*curves[i])["endTangent"].at(1).get<double>()}, b = b * (1 / length(b));
                const std::vector<V2> curve = thinned(curveThrough(p, 8, hasA ? &a : nullptr, hasB ? &b : nullptr), fine);
                out.insert(out.end(), curve.begin(), curve.end() - 1);
                i = to;
                if (to == n - 1) {
                    out.push_back(c[to].p);
                    break;
                }
                continue;
            }
            const V2 b = c[i].p;
            const double r = c[i].r;
            if (r > 0) {
                V2 u = c[(i + n - 1) % n].p - b, v = c[(i + 1) % n].p - b;
                const double lu = length(u), lv = length(v);
                if (lu > 1e-9 && lv > 1e-9) {
                    u = u * (1 / lu), v = v * (1 / lv);
                    const double angle = std::acos(std::clamp(dot(u, v), -1.0, 1.0));
                    if (angle > 1e-4 && angle < kPi - 1e-4) {
                        const double sweep = kPi - angle;
                        const V2 half = (u + v) * (1 / length(u + v)), centre = b + half * (r / std::sin(angle / 2));
                        const V2 from = b + u * (r / std::tan(angle / 2)) - centre, to = b + v * (r / std::tan(angle / 2)) - centre;
                        const double way = cross(from, to) > 0 ? 1 : -1;
                        const int k = std::clamp(static_cast<int>(std::ceil(sweep / (2 * std::acos(std::max(0.0, 1 - std::min(q.chord, 0.3 * r) / r))))), 1, 24);
                        for (int j = 0; j <= k; ++j) {
                            const double w = way * sweep * j / k;
                            out.push_back(centre + V2{from.x * std::cos(w) - from.y * std::sin(w), from.x * std::sin(w) + from.y * std::cos(w)});
                        }
                        ++i;
                        continue;
                    }
                }
            }
            out.push_back(b);
            ++i;
        }
        std::vector<V2> apart;
        for (size_t i = 0; i < out.size(); ++i)
            if (length(out[i] - out[(i + out.size() - 1) % out.size()]) > 1e-4)
                apart.push_back(out[i]);
        return apart;
    }

    // An outline as convex ones, each a list of the outline's corners' numbers. It may lose corners less than
    // give out of line.
    static std::vector<std::vector<int>> convexParts(std::vector<V2>& p, double give = 0.7) {
        if (area(p) < 0)
            std::reverse(p.begin(), p.end());
        auto turn = [&](int a, int b, int c) { return cross(p[b] - p[a], p[c] - p[a]); };
        auto isConvex = [&](const std::vector<int>& k) {
            const size_t n = k.size();
            for (size_t i = 0; i < n; ++i)
                if (turn(k[(i + n - 1) % n], k[i], k[(i + 1) % n]) < -1e-6)
                    return false;
            return true;
        };
        std::vector<int> all(p.size());
        std::iota(all.begin(), all.end(), 0);
        if (isConvex(all))
            return {all};
        while (p.size() > 4 && give > 0) {
            double least = give;
            size_t at = p.size();
            for (size_t i = 0; i < p.size(); ++i) {
                const V2 a = p[(i + p.size() - 1) % p.size()], c = p[(i + 1) % p.size()];
                const double l = length(c - a), d = l > 1e-9 ? std::abs(cross(p[i] - a, c - a)) / l : 0.0;
                if (d < least)
                    least = d, at = i;
            }
            if (at == p.size())
                break;
            p.erase(p.begin() + static_cast<std::ptrdiff_t>(at));
        }
        all.resize(p.size());
        std::iota(all.begin(), all.end(), 0);
        std::vector<std::vector<int>> out;
        std::vector<int> left = all;
        while (left.size() > 3) {   // (ears off)
            const size_t n = left.size();
            size_t ear = n;
            for (size_t i = 0; i < n && ear == n; ++i) {
                const int a = left[(i + n - 1) % n], b = left[i], c = left[(i + 1) % n];
                if (turn(a, b, c) <= 1e-9)
                    continue;
                bool clear = true;
                for (int k : left)
                    if (k != a && k != b && k != c && turn(a, b, k) >= -1e-9 && turn(b, c, k) >= -1e-9 && turn(c, a, k) >= -1e-9) {
                        clear = false;
                        break;
                    }
                if (clear)
                    ear = i;
            }
            if (ear == n) {   // (none: the flattest corner goes)
                double least = 1e300;
                for (size_t i = 0; i < n; ++i)
                    if (const double a = std::abs(turn(left[(i + n - 1) % n], left[i], left[(i + 1) % n])); a < least)
                        least = a, ear = i;
            } else {
                out.push_back({left[(ear + n - 1) % n], left[ear], left[(ear + 1) % n]});
            }
            left.erase(left.begin() + static_cast<std::ptrdiff_t>(ear));
        }
        if (left.size() == 3)
            out.push_back(left);
        // two that share an edge made one where that stays convex
        for (bool changed = true; changed;) {
            changed = false;
            for (size_t i = 0; i < out.size() && !changed; ++i)
                for (size_t j = i + 1; j < out.size() && !changed; ++j) {
                    const auto &a = out[i], &b = out[j];
                    for (size_t k = 0; k < a.size() && !changed; ++k)
                        for (size_t m = 0; m < b.size() && !changed; ++m) {
                            if (a[k] != b[(m + 1) % b.size()] || a[(k + 1) % a.size()] != b[m])
                                continue;
                            std::vector<int> both;
                            for (size_t s = 1; s <= a.size(); ++s)
                                both.push_back(a[(k + s) % a.size()]);
                            for (size_t s = 2; s < b.size(); ++s)
                                both.push_back(b[(m + s) % b.size()]);
                            if (both.size() <= 64 && isConvex(both)) {
                                out[i] = std::move(both);
                                out.erase(out.begin() + static_cast<std::ptrdiff_t>(j));
                                changed = true;
                            }
                        }
                }
        }
        return out;
    }
    static std::vector<std::vector<V2>> convexOutlines(std::vector<V2> p) {
        std::vector<std::vector<V2>> out;
        for (const auto& part : convexParts(p)) {
            std::vector<V2> c;
            for (int i : part)
                c.push_back(p[i]);
            out.push_back(std::move(c));
        }
        return out;
    }

    // ---- solids ----------------------------------------------------------

    static Exact boxOf(const V3& corner, const V3& a, const V3& b, const V3& c) {
        Exact e;
        e.kind = Piece::Kind::Box;
        e.at = corner + (a + b + c) * 0.5;
        e.x = unit(a), e.y = unit(b), e.z = unit(c);
        e.size = V3{length(a), length(b), length(c)} * 0.5;
        if (dot(cross(e.x, e.y), e.z) < 0)
            e.z = -e.z;
        return e;
    }

    static void prism(const std::vector<V2>& p, double z0, double z1, Pieces& out) {
        std::vector<V3> a, b;
        for (const V2& k : p)
            a.push_back({k.x, k.y, z0}), b.push_back({k.x, k.y, z1});
        auto c = between(a, b);
        if (!c)
            return;
        if (p.size() == 4) {
            bool square = true;
            for (int i = 0; i < 4; ++i) {
                const V2 u = p[(i + 1) % 4] - p[i], v = p[(i + 2) % 4] - p[(i + 1) % 4];
                square = square && std::abs(dot(u, v)) < 1e-3 * length(u) * length(v);
            }
            if (square)
                c->exact = boxOf(a[0], a[1] - a[0], a[3] - a[0], b[0] - a[0]);
        }
        out.push_back(std::move(*c));
    }

    // Round about z, r0 at z0 to r1 at z1.
    void turned(double r0, double r1, double z0, double z1, Pieces& out) const {
        turned(r0, r1, z0, z1, sides(std::max(r0, r1), 2 * kPi, q.chord), out);
    }
    static void turned(double r0, double r1, double z0, double z1, int n, Pieces& out) {
        const double m = fit(2 * kPi / n);
        std::vector<V3> a, b;
        for (int i = 0; i < n; ++i) {
            const double w = 2 * kPi * i / n;
            a.push_back({r0 * m * std::cos(w), r0 * m * std::sin(w), z0});
            b.push_back({r1 * m * std::cos(w), r1 * m * std::sin(w), z1});
        }
        auto c = between(a, b);
        if (!c)
            return;
        if (r0 == r1)
            c->exact = Exact{Piece::Kind::Cylinder, {0, 0, (z0 + z1) / 2}, {0, 1, 0}, {0, 0, 1}, {1, 0, 0}, {r0, std::abs(z1 - z0) / 2, 0}};
        out.push_back(std::move(*c));
    }

    void ball(double r, Pieces& out) const {
        const int rows = std::clamp((sides(r, 2 * kPi, q.chord) + 1) / 2, 6, 16), n = 2 * rows;   // (16: 5 mm off at 2.3 m)
        const double half = 0.5 * (1 + 1 / (std::cos(kPi / n) * std::cos(kPi / n)));
        std::vector<std::vector<V3>> faces;
        auto at = [&](int i, int j) {
            const double a = 2 * kPi * i / n, b = -kPi / 2 + kPi * j / rows;
            return V3{std::cos(a) * std::cos(b), std::sin(a) * std::cos(b), std::sin(b)} * (r * half);
        };
        for (int j = 0; j < rows; ++j)
            for (int i = 0; i < n; ++i)
                faces.push_back({at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)});
        if (auto c = solid(faces)) {
            c->exact = Exact{Piece::Kind::Sphere, {}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {r, 0, 0}};
            out.push_back(std::move(*c));
        }
    }

    // A rod from a to b; with ends, rounded ones past them.
    static void rod(const V3& a, const V3& b, double r, bool ends, Pieces& out) {
        const double l = length(b - a);
        if (l < 1e-6)
            return;
        const V3 d = (b - a) * (1 / l), x = startX(d), y = cross(d, x);
        constexpr int n = 8;
        std::vector<V3> p, s;
        for (int i = 0; i < n; ++i) {
            const double w = 2 * kPi * i / n, m = r * fit(2 * kPi / n);
            const V3 e = x * (m * std::cos(w)) + y * (m * std::sin(w));
            p.push_back(a + e), s.push_back(b + e);
        }
        if (auto c = between(p, s)) {
            c->exact = Exact{ends ? Piece::Kind::Capsule : Piece::Kind::Cylinder, (a + b) * 0.5, y, d, x, {r, l / 2, 0}};
            out.push_back(std::move(*c));
        }
    }
    static void knuckle(const V3& at, double r, Pieces& out) {
        PieceQuality any;
        Pieces one;
        Deriver(any).ball(r, one);
        Place m;
        m.at = at;
        one = moved(std::move(one), m);
        out.insert(out.end(), std::make_move_iterator(one.begin()), std::make_move_iterator(one.end()));
    }

    void revolve(const json& o, Pieces& out) const {
        std::vector<V2> p = outline(o);
        const double degrees = number(o, "angleDegrees", 360.0);
        const bool full = degrees >= 360 - 1e-9;
        const double angle = (full ? 360.0 : degrees) * kPi / 180;
        double widest = 0;
        for (V2& k : p)
            k.x = std::max(k.x, 0.0), widest = std::max(widest, k.x);
        const int n = std::max(sides(widest, angle, q.chord), full ? 3 : 1);   // (all its parts the same, so they meet)
        for (const auto& c : convexOutlines(p))
            spun(c, n, angle, SIZE_MAX, out);
    }
    // A convex outline (x: how far from z) turned about z through angle, in n steps; in one piece where that is convex
    // and takes no more corners than most.
    void spun(const std::vector<V2>& c, int n, double angle, size_t most, Pieces& out) const {
        const bool full = angle >= 2 * kPi - 1e-9;
        const double step = angle / n, m = fit(step);
        auto at = [&](const V2& k, int i) { return V3{k.x * m * std::cos(i * step), k.x * m * std::sin(i * step), k.y}; };
        double r = 0, lo = 1e300, hi = -1e300, axisLo = 1e300, axisHi = -1e300;
        for (const V2& k : c) {
            r = std::max(r, k.x), lo = std::min(lo, k.y), hi = std::max(hi, k.y);
            if (k.x < 1e-4)
                axisLo = std::min(axisLo, k.y), axisHi = std::max(axisHi, k.y);
        }
        if (r < 1e-6)
            return;
        // convex as it is where it holds the axis over its whole height
        if (full && static_cast<size_t>(n) * c.size() <= most && axisLo <= lo + 1e-3 && axisHi >= hi - 1e-3) {
            bool straight = c.size() == 4;
            for (const V2& k : c)
                straight = straight && (k.x < 1e-4 || std::abs(k.x - r) < 1e-4) && (std::abs(k.y - lo) < 1e-4 || std::abs(k.y - hi) < 1e-4);
            if (straight) {
                turned(r, r, lo, hi, n, out);
                return;
            }
            std::vector<std::vector<V3>> faces;
            for (size_t k = 0; k < c.size(); ++k) {
                const V2 &a = c[k], &b = c[(k + 1) % c.size()];
                if (a.x < 1e-4 && b.x < 1e-4)
                    continue;
                if (std::abs(a.y - b.y) < 1e-6 && (a.x < 1e-4 || b.x < 1e-4)) {   // (an end's disc)
                    std::vector<V3> disc;
                    for (int i = 0; i < n; ++i)
                        disc.push_back(at(a.x > b.x ? a : b, i));
                    faces.push_back(std::move(disc));
                    continue;
                }
                for (int i = 0; i < n; ++i)
                    faces.push_back({at(a, i), at(b, i), at(b, i + 1), at(a, i + 1)});
            }
            if (auto s = solid(faces))
                out.push_back(std::move(*s));
            return;
        }
        for (int i = 0; i < n; ++i) {
            std::vector<V3> a, b;
            for (const V2& k : c)
                a.push_back(at(k, i)), b.push_back(at(k, i + 1));
            if (auto s = between(a, b))
                out.push_back(std::move(*s));
        }
        check(out.size());
    }

    // ---- turned shapes cut by turned shapes --------------------------------
    //
    // A shell cut out of a sphere, a cove cut by a ring: all about one axis. As solids, the ball that is cut or cuts
    // has only so many sides (12.9 m across, 60 mm off); as outlines beside that axis, as many as the curve needs.
    struct Lathe {
        V3 at, axis{0, 0, 1};
        bool any = false, round = false;            // a ball alone: about any axis; it has a ball or a ring in it
        std::vector<std::vector<V2>> parts;         // convex, x: how far from the axis, y: along it from at
    };
    static std::vector<V2> clipped(const std::vector<V2>& c, const V2& on, const V2& n) {   // (what is below: against n)
        std::vector<V2> out;
        for (size_t i = 0; i < c.size(); ++i) {
            const V2 &a = c[i], &b = c[(i + 1) % c.size()];
            const double da = dot(a - on, n), db = dot(b - on, n);
            if (da <= 1e-9)
                out.push_back(a);
            if ((da < -1e-9 && db > 1e-9) || (da > 1e-9 && db < -1e-9))
                out.push_back(a + (b - a) * (da / (da - db)));
        }
        return out;
    }
    static bool wide(const std::vector<V2>& c) {   // (a sliver under 0.2 mm isn't)
        double longest = 0;
        for (size_t i = 0; i < c.size(); ++i)
            for (size_t j = 0; j < i; ++j)
                longest = std::max(longest, length(c[i] - c[j]));
        return c.size() >= 3 && std::abs(area(c)) > 0.1 * longest;
    }
    static V2 outward(const V2& a, const V2& b) {   // (of an edge, the outline counter-clockwise)
        const V2 d = b - a;
        const double l = length(d);
        return l > 1e-12 ? V2{d.y / l, -d.x / l} : V2{0, 0};
    }
    static std::vector<V2> meeting(std::vector<V2> c, const std::vector<V2>& with) {
        for (size_t i = 0; i < with.size() && c.size() >= 3; ++i)
            c = clipped(c, with[i], outward(with[i], with[(i + 1) % with.size()]));
        return c;
    }
    static void without(std::vector<std::vector<V2>>& parts, const std::vector<V2>& tool) {
        std::vector<std::vector<V2>> out;
        for (std::vector<V2>& c : parts) {
            if (!wide(meeting(c, tool))) {
                out.push_back(std::move(c));
                continue;
            }
            for (size_t i = 0; i < tool.size() && c.size() >= 3; ++i) {
                const V2 n = outward(tool[i], tool[(i + 1) % tool.size()]);
                if (auto off = clipped(c, tool[i], n * -1.0); wide(off))
                    out.push_back(std::move(off));
                c = clipped(c, tool[i], n);
            }
        }
        parts = std::move(out);
    }
    std::vector<V2> arc(const V2& centre, double r, double from, double to) const {
        const double chord = std::min(q.chord, 0.3 * r);
        const int n = std::clamp(static_cast<int>(std::ceil((to - from) / (2 * std::acos(1 - chord / r)))), 8, 512);
        const double m = r * fit((to - from) / n);
        std::vector<V2> out;
        for (int i = 0; i <= n; ++i)
            out.push_back(centre + V2{std::cos(from + (to - from) * i / n), std::sin(from + (to - from) * i / n)} * m);
        return out;
    }
    std::optional<Lathe> lathe(const json& o) const {
        const std::string type = o.at("type").get<std::string>();
        Lathe l;
        if (type == "MakeSphere") {
            l.any = l.round = true;
            l.parts.push_back(arc({0, 0}, number(o, "radius"), -kPi / 2, kPi / 2));
            for (V2& p : l.parts[0])
                p.x = std::max(p.x, 0.0);
        } else if (type == "MakeTorus") {
            const double r = number(o, "minorRadius"), R = number(o, "majorRadius");
            if (r >= R)
                return std::nullopt;
            l.axis = {0, 1, 0}, l.round = true;
            l.parts.push_back(arc({R, 0}, r, 0, 2 * kPi));
            l.parts[0].pop_back();
        } else if (type == "MakeCylinder" || type == "MakeCone") {
            const bool cone = type == "MakeCone";
            const double h = number(o, "height"), a = number(o, cone ? "bottomRadius" : "radius"), b = cone ? number(o, "topRadius") : a;
            std::vector<V2> c;
            for (const V2& p : {V2{0, 0}, V2{a, 0}, V2{b, h}, V2{0, h}})
                if (c.empty() || length(p - c.back()) > 1e-9)
                    c.push_back(p);
            if (area(c) < 0)
                std::reverse(c.begin(), c.end());
            l.parts.push_back(std::move(c));
        } else if (type == "Revolve") {
            if (number(o, "angleDegrees", 360.0) < 360 - 1e-9)
                return std::nullopt;
            std::vector<V2> p = outline(o);
            for (V2& k : p)
                k.x = std::max(k.x, 0.0);
            l.parts = convexOutlines(p);
            for (auto& c : l.parts)
                if (area(c) < 0)
                    std::reverse(c.begin(), c.end());
        } else if (type == "ClearTags") {
            auto of = lathe(o.at("shape"));
            if (!of)
                return of;
            l = std::move(*of);
        } else if (type == "Cut" || type == "Common" || type == "Fuse") {
            const bool cuts = type == "Cut";
            std::vector<Lathe> all;
            size_t objects = 0;
            for (const char* of : {cuts ? "objects" : "shapes", "tools"}) {
                if (!o.contains(of))
                    continue;
                for (const auto& c : o.at(of)) {
                    auto one = lathe(c);
                    if (!one)
                        return std::nullopt;
                    all.push_back(std::move(*one));
                }
                if (!objects)
                    objects = all.size();
            }
            if (all.empty())
                return std::nullopt;
            const auto main = std::find_if(all.begin(), all.end(), [](const Lathe& k) { return !k.any; });
            const V3 at = main == all.end() ? all[0].at : main->at, axis = main == all.end() ? all[0].axis : main->axis;
            l.at = at, l.axis = axis, l.any = false;
            for (Lathe& k : all) {   // (onto the one axis, or it isn't one)
                const double along = dot(k.at - at, axis), same = k.any ? 1.0 : dot(k.axis, axis);
                if (length(k.at - at - axis * along) > 1e-3 || std::abs(same) < 1 - 1e-9)
                    return std::nullopt;
                l.round = l.round || k.round;
                for (auto& c : k.parts) {
                    for (V2& p : c)
                        p.y = along + (same < 0 ? -p.y : p.y);
                    if (same < 0)
                        std::reverse(c.begin(), c.end());
                }
            }
            for (size_t i = 0; i < all.size(); ++i) {
                auto& k = all[i].parts;
                if (i == 0 || (cuts && i < objects) || type == "Fuse") {
                    l.parts.insert(l.parts.end(), std::make_move_iterator(k.begin()), std::make_move_iterator(k.end()));
                } else if (cuts) {
                    double r = 0, lo = 1e300, hi = -1e300;
                    for (const auto& c : k)
                        for (const V2& p : c)
                            r = std::max(r, p.x), lo = std::min(lo, p.y), hi = std::max(hi, p.y);
                    if (std::min(2 * r, hi - lo) >= q.smallestHole)
                        for (const auto& c : k)
                            without(l.parts, c);
                } else {
                    std::vector<std::vector<V2>> both;
                    for (const auto& a : l.parts)
                        for (const auto& b : k)
                            if (auto c = meeting(a, b); wide(c))
                                both.push_back(std::move(c));
                    l.parts = std::move(both);
                }
                if (l.parts.size() > q.mostPieces)
                    return std::nullopt;
            }
        } else {
            return std::nullopt;
        }
        if (o.contains("transform")) {
            const Place m = place(o.at("transform"));
            l.at = m(l.at), l.axis = m.turn(l.axis);
            for (auto& c : l.parts)
                for (V2& p : c)
                    p = p * m.scale;
        }
        return l;
    }
    // (in the frame of what holds it: its own transform is in it)
    std::optional<Pieces> turnedAbout(const json& o) const {
        const auto l = lathe(o);
        if (!l || !l->round || l->parts.empty())
            return std::nullopt;
        double widest = 0;
        for (const auto& c : l->parts)
            for (const V2& p : c)
                widest = std::max(widest, p.x);
        Pieces out;
        for (const auto& c : l->parts)
            spun(c, std::max(sides(widest, 2 * kPi, q.chord), 3), 2 * kPi, kMostHullPoints, out);
        Place m;
        m.z = l->axis, m.x = startX(l->axis), m.y = cross(m.z, m.x), m.at = l->at;
        return moved(std::move(out), m);
    }

    std::vector<V3> path(const json& o) const {
        std::vector<V3> p;
        for (const auto& k : o.at("pathPoints"))
            if (const V3 at = vector(k); p.empty() || length(at - p.back()) > 1e-6)
                p.push_back(at);
        if (p.size() < 2)
            throw std::runtime_error("a path of fewer than 2 points");
        if (o.value("pathType", "Linear") == "Spline")
            return thinned(curveThrough(p, 10), q.chord);
        const double bend = o.contains("bendRadius") ? number(o, "bendRadius") : 0.0;
        if (bend > 0 && p.size() > 2) {
            std::vector<V3> out{p[0]};
            for (size_t i = 1; i + 1 < p.size(); ++i) {
                const V3 u = unit(p[i - 1] - p[i]), v = unit(p[i + 1] - p[i]);
                const double angle = std::acos(std::clamp(dot(u, v), -1.0, 1.0));
                if (angle > kPi - 1e-3) {
                    out.push_back(p[i]);
                    continue;
                }
                const double cut = bend / std::tan(angle / 2), sweep = kPi - angle;
                const V3 centre = p[i] + unit(u + v) * (bend / std::sin(angle / 2));
                const V3 a = p[i] + u * cut - centre, b = p[i] + v * cut - centre;
                const int k = std::max(1, static_cast<int>(std::ceil(sweep / (2 * std::acos(std::max(0.0, 1 - std::min(q.chord, 0.3 * bend) / bend))))));
                for (int j = 0; j <= k; ++j) {
                    const double w = sweep * j / k;
                    out.push_back(centre + (a * std::sin(sweep - w) + b * std::sin(w)) * (1 / std::sin(sweep)));
                }
            }
            out.push_back(p.back());
            p = std::move(out);
        }
        std::vector<V3> apart{p[0]};
        for (const V3& k : p)
            if (length(k - apart.back()) > 1e-4)
                apart.push_back(k);
        return apart.size() > 30 ? thinned(apart, q.chord) : apart;
    }

    void sweep(const json& o, Pieces& out) const {
        const std::vector<V3> p = path(o);
        const size_t n = p.size() - 1;
        if (o.contains("radius")) {
            const double r = number(o, "radius");
            std::vector<double> along{0};
            for (size_t i = 0; i < n; ++i)
                along.push_back(along.back() + length(p[i + 1] - p[i]));
            for (size_t i = 0; i < n; ++i) {   // (flat at its two ends, as it is drawn)
                const bool last = i == 0 || i + 1 == n;
                if (last || std::min(along[i], along[n] - along[i + 1]) > 0.8 * r) {
                    rod(p[i], p[i + 1], r, !last, out);
                    continue;
                }
                // (too near one for a round end: a slice between the planes halfway to its neighbours)
                std::array<std::vector<V3>, 2> ring;
                const V3 way = unit(p[i + 1] - p[i]), x = startX(way), y = cross(way, x);
                const int k = sides(r, 2 * kPi, q.chord);
                for (int e = 0; e < 2; ++e) {
                    const V3 mitre = unit(way + unit(e ? p[i + 2] - p[i + 1] : p[i] - p[i - 1]));
                    for (int j = 0; j < k; ++j) {
                        const double a = 2 * kPi * j / k, m = r * fit(2 * kPi / k);
                        const V3 at = x * (m * std::cos(a)) + y * (m * std::sin(a));
                        ring[e].push_back(p[i + e] + at - way * (dot(at, mitre) / std::max(0.2, dot(way, mitre))));
                    }
                }
                if (auto s = between(ring[0], ring[1]))
                    out.push_back(std::move(*s));
            }
            if (n == 2 && dot(unit(p[1] - p[0]), unit(p[2] - p[1])) < 0.98)
                knuckle(p[1], r, out);
            return;
        }
        V3 before = unit(p[1] - p[0]), x = startX(before);
        std::vector<std::pair<V3, V3>> frames;   // a leg's way, and its profile's x (turned no more than the way is)
        for (size_t i = 0; i < n; ++i) {
            const V3 way = unit(p[i + 1] - p[i]), axis = cross(before, way);
            if (const double s = length(axis); s > 1e-9)
                x = about(axis, std::atan2(s, dot(before, way))).turn(x);
            frames.emplace_back(way, x);
            before = way;
        }
        for (const auto& c : convexOutlines(outline(o))) {
            std::vector<std::vector<V3>> rings;
            for (size_t i = 0; i <= n; ++i) {
                const auto& [way, x] = frames[std::min(i, n - 1)];
                const V3 y = cross(way, x);
                V3 mitre;
                double along = 0;
                if (i > 0 && i < n)
                    mitre = unit(frames[i - 1].first + way), along = dot(way, mitre);
                std::vector<V3> ring;
                for (const V2& k : c) {
                    V3 r = x * k.x + y * k.y;
                    if (along > 0.2)
                        r = r - way * (dot(r, mitre) / along);
                    ring.push_back(p[i] + r);
                }
                rings.push_back(std::move(ring));
            }
            for (size_t i = 0; i < n; ++i) {
                auto s = between(rings[i], rings[i + 1]);
                if (!s)
                    continue;
                if (n == 1 && c.size() == 4) {
                    const auto& a = rings[0];
                    if (std::abs(dot(unit(a[1] - a[0]), unit(a[3] - a[0]))) < 1e-3 && length(a[0] + a[2] - a[1] - a[3]) < 1e-3)
                        s->exact = boxOf(a[0], a[1] - a[0], a[3] - a[0], rings[1][0] - a[0]);
                }
                out.push_back(std::move(*s));
            }
            check(out.size());
        }
    }

    void loft(const json& o, Pieces& out) const {
        std::vector<std::vector<V2>> flat;
        std::vector<Place> places;
        for (const auto& s : o.at("shapes")) {
            const json& section = s.value("type", "") == "Instance" ? library->at(s.at("ref").get<std::string>()) : s;
            flat.push_back(outline(section));
            places.push_back(s.contains("transform") ? place(s.at("transform")) : Place{});
        }
        if (flat.size() < 2)
            throw std::runtime_error("a loft of fewer than 2 sections");
        // As many corners in each, so each corner has its like: where they differ, points spaced evenly round it.
        bool alike = true;
        for (const auto& s : flat)
            alike = alike && s.size() == flat[0].size() && (area(s) > 0) == (area(flat[0]) > 0);
        if (!alike)
            for (auto& s : flat) {
                constexpr int kPoints = 36;
                if (area(s) < 0)
                    std::reverse(s.begin() + 1, s.end());
                std::vector<double> t{0};
                for (size_t i = 0; i < s.size(); ++i)
                    t.push_back(t.back() + length(s[(i + 1) % s.size()] - s[i]));
                std::vector<V2> even;
                for (int k = 0; k < kPoints; ++k) {
                    const double at = t.back() * k / kPoints;
                    const size_t i = std::min<size_t>(static_cast<size_t>(std::upper_bound(t.begin(), t.end(), at) - t.begin()) - 1, s.size() - 1);
                    even.push_back(s[i] + (s[(i + 1) % s.size()] - s[i]) * ((at - t[i]) / std::max(1e-9, t[i + 1] - t[i])));
                }
                s = std::move(even);
            }
        // (a section's convex parts, by the first one's corners: only where all are of that shape)
        std::vector<std::vector<int>> parts;
        std::vector<int> all(flat[0].size());
        std::iota(all.begin(), all.end(), 0);
        {
            std::vector<V2> first = flat[0];
            const bool back = area(first) < 0;
            parts = convexParts(first, 0.0);
            if (back)
                for (auto& part : parts)
                    for (int& i : part)
                        i = static_cast<int>(first.size()) - 1 - i;
        }
        const size_t corners = flat[0].size();
        std::vector<std::vector<V3>> rings(flat.size());
        for (size_t s = 0; s < flat.size(); ++s)
            for (const V2& k : flat[s])
                rings[s].push_back(places[s]({k.x, k.y, 0}));
        if (rings.size() > 2 && !o.value("ruled", false)) {   // smooth along it: more sections, where it curves
            constexpr int kMore = 8;
            std::vector<std::vector<V3>> fine;
            if (rings.size() <= 9) {
                // (OpenCASCADE puts one polynomial through up to 9: it swings out where they are unevenly spaced, by
                // tens of mm on a bag. By how far the corners go from each to the next.)
                const size_t n = rings.size();
                std::vector<double> t(n, 0.0);
                for (size_t s = 1; s < n; ++s) {
                    double far = 0;
                    for (size_t i = 0; i < corners; ++i)
                        far += length(rings[s][i] - rings[s - 1][i]);
                    t[s] = t[s - 1] + std::max(1e-9, far);
                }
                for (size_t s = 0; s + 1 < n; ++s)
                    for (int k = 0; k < kMore; ++k) {
                        const double at = t[s] + (t[s + 1] - t[s]) * k / kMore;
                        std::vector<V3> ring(corners);
                        for (size_t j = 0; j < n; ++j) {
                            double w = 1;
                            for (size_t m = 0; m < n; ++m)
                                if (m != j)
                                    w *= (at - t[m]) / (t[j] - t[m]);
                            for (size_t i = 0; i < corners; ++i)
                                ring[i] = ring[i] + rings[j][i] * w;
                        }
                        fine.push_back(std::move(ring));
                    }
                fine.push_back(rings.back());
            } else {
                for (size_t i = 0; i < corners; ++i) {
                    std::vector<V3> along;
                    for (const auto& r : rings)
                        along.push_back(r[i]);
                    const std::vector<V3> c = curveThrough(along, kMore);
                    fine.resize(c.size());
                    for (size_t k = 0; k < c.size(); ++k)
                        fine[k].push_back(c[k]);
                }
            }
            std::vector<std::vector<V3>> kept{fine.front()};
            for (size_t from = 0; from + 1 < fine.size();) {   // (as far on as stays within the chord)
                size_t to = from + 1;
                for (size_t next = to + 1; next < fine.size(); ++next) {
                    bool near = true;
                    for (size_t k = from + 1; k < next && near; ++k)
                        for (size_t i = 0; i < corners && near; ++i) {
                            const V3 a = fine[from][i], d = fine[next][i] - a, e = fine[k][i] - a;
                            const double l2 = dot(d, d);
                            near = length(e - d * (l2 > 0 ? std::clamp(dot(e, d) / l2, 0.0, 1.0) : 0.0)) <= q.chord;
                        }
                    if (!near)
                        break;
                    to = next;
                }
                kept.push_back(fine[to]);
                from = to;
            }
            rings = std::move(kept);
        }
        for (size_t s = 0; s + 1 < rings.size(); ++s)
            for (const auto& part : parts) {
                std::vector<V3> p;
                for (int i : part)
                    p.push_back(rings[s][i]), p.push_back(rings[s + 1][i]);
                if (auto c = hullOf(std::move(p)))
                    out.push_back(std::move(*c));
            }
        check(out.size());
    }

    // ---- between solids --------------------------------------------------

    // What of each of ps is outside tool.
    void subtract(Pieces& ps, const Convex& tool) const {
        const auto sides = planes(tool);
        Pieces out;
        for (Convex& piece : ps) {
            if (!meet(piece, tool, 1e-3)) {
                out.push_back(std::move(piece));
                continue;
            }
            // (the plane that takes most off first: fewer pieces)
            std::vector<std::pair<double, size_t>> order;
            for (size_t i = 0; i < sides.size(); ++i) {
                double most = -1e300;
                for (const V3& p : piece.v)
                    most = std::max(most, dot(sides[i].first, p) + sides[i].second);
                order.emplace_back(-most, i);
            }
            std::sort(order.begin(), order.end());
            std::optional<Convex> left = std::move(piece);
            for (const auto& [most, i] : order) {
                const auto& [n, d] = sides[i];
                bool whole = false;
                auto off = below(*left, -n, -d, whole);
                if (whole) {   // (none of it inside after all)
                    out.push_back(std::move(*left));
                    left.reset();
                    break;
                }
                auto in = below(*left, n, d, whole);
                if (whole)
                    continue;
                if (off && thickness(*off) > 0.3)
                    out.push_back(std::move(*off));
                if (!in)
                    break;
                left = std::move(in);
            }
            check(out.size());
        }
        ps = std::move(out);
    }

    Pieces cut(const json& o) {
        Pieces out;
        for (const auto& c : o.at("objects"))
            append(out, node(c));
        if (out.empty())
            return out;
        const Pieces whole = out;
        for (const auto& c : o.at("tools")) {
            Pieces tools = node(c);
            // A tool of several pieces apart is several holes, each cut or not by its own size.
            std::vector<int> group(tools.size(), -1);
            int groups = 0;
            for (size_t i = 0; i < tools.size(); ++i) {
                if (group[i] >= 0)
                    continue;
                std::vector<size_t> todo{i};
                group[i] = groups;
                while (!todo.empty()) {
                    const size_t a = todo.back();
                    todo.pop_back();
                    for (size_t b = 0; b < tools.size(); ++b)
                        if (group[b] < 0 && meet(tools[a], tools[b], -1e-2))
                            group[b] = groups, todo.push_back(b);
                }
                ++groups;
            }
            for (int g = 0; g < groups; ++g) {
                std::vector<const Convex*> of;
                for (size_t i = 0; i < tools.size(); ++i)
                    if (group[i] == g)
                        of.push_back(&tools[i]);
                const auto e = sizes(of).size;
                if (e[1] < q.smallestHole || e[0] < 1)
                    continue;
                for (const Convex* t : of)
                    subtract(out, *t);
            }
        }
        return out.empty() ? whole : out;   // (a wall too thin to be left as pieces: solid)
    }

    Pieces common(const json& o) {
        Pieces out;
        bool first = true;
        for (const auto& c : o.at("shapes")) {
            Pieces other = node(c);
            if (std::exchange(first, false)) {
                out = std::move(other);
                continue;
            }
            Pieces both;
            for (const Convex& a : out)
                for (const Convex& b : other) {
                    if (!meet(a, b, 1e-3))
                        continue;
                    if (std::all_of(b.v.begin(), b.v.end(), [&](const V3& p) { return outside(a, p) < 1e-3; })) {
                        both.push_back(b);
                        continue;
                    }
                    std::optional<Convex> left = a;
                    for (const auto& [n, d] : planes(b)) {
                        bool whole = false;
                        auto in = below(*left, n, d, whole);
                        if (whole)
                            continue;
                        left = std::move(in);
                        if (!left)
                            break;
                    }
                    if (left && thickness(*left) > 1e-2)
                        both.push_back(std::move(*left));
                    check(both.size());
                }
            out = std::move(both);
        }
        return out;
    }

    static void append(Pieces& to, Pieces from) {
        to.insert(to.end(), std::make_move_iterator(from.begin()), std::make_move_iterator(from.end()));
    }

    static Place place(const json& t) {
        Place m;
        if (t.contains("rotation"))
            m = about(vector(t.at("rotation").at("axis")), number(t.at("rotation"), "angleDegrees") * kPi / 180);
        m.scale = number(t, "scale", 1.0);
        m.at = t.contains("translation") ? vector(t.at("translation")) : V3{};
        return m;
    }

    Pieces node(const json& o) {
        const std::string type = o.at("type").get<std::string>();
        if (type == "Cut" || type == "Common")
            if (auto turned = turnedAbout(o)) {
                check(turned->size());
                return std::move(*turned);
            }
        Pieces out;
        if (type == "MakeBox") {
            const double x = number(o, "dx"), y = number(o, "dy");
            prism({{0, 0}, {x, 0}, {x, y}, {0, y}}, 0, number(o, "dz"), out);
        } else if (type == "MakeCylinder") {
            turned(number(o, "radius"), number(o, "radius"), 0, number(o, "height"), out);
        } else if (type == "MakeCone") {
            turned(number(o, "bottomRadius"), number(o, "topRadius"), 0, number(o, "height"), out);
        } else if (type == "MakeSphere") {
            ball(number(o, "radius"), out);
        } else if (type == "MakeWedge") {   // (BRepPrimAPI_MakeWedge: dx by dz at y 0, its own rectangle at y dy)
            const double x = number(o, "dx"), y = number(o, "dy"), z = number(o, "dz"), x0 = number(o, "xmin"), x1 = number(o, "xmax"),
                         z0 = number(o, "zmin"), z1 = number(o, "zmax");
            if (auto c = between({{0, 0, 0}, {x, 0, 0}, {x, 0, z}, {0, 0, z}}, {{x0, y, z0}, {x1, y, z0}, {x1, y, z1}, {x0, y, z1}}))
                out.push_back(std::move(*c));
        } else if (type == "MakeTorus") {   // (about Y)
            const double R = number(o, "majorRadius"), r = number(o, "minorRadius");
            const int n = sides(R + r, 2 * kPi, q.chord);
            auto at = [&](int i) { return V3{R * std::cos(2 * kPi * i / n), 0, R * std::sin(2 * kPi * i / n)}; };
            for (int i = 0; i < n; ++i)
                rod(at(i), at(i + 1), r, true, out);
        } else if (type == "MakePolygonPrism" || type == "Extrude") {
            std::vector<V2> p;
            if (type == "Extrude")
                p = outline(o);
            else
                for (const auto& k : o.at("points"))
                    p.push_back({k.at(0).get<double>(), k.at(1).get<double>()});
            const double h = number(o, "height");
            for (const auto& c : convexOutlines(p))
                prism(c, std::min(0.0, h), std::max(0.0, h), out);
        } else if (type == "Revolve") {
            revolve(o, out);
        } else if (type == "Sweep" || type == "MakePipe") {
            sweep(o, out);
        } else if (type == "Loft") {
            loft(o, out);
        } else if (type == "Fuse") {
            for (const auto& c : o.at("shapes"))
                append(out, node(c));
        } else if (type == "Cut") {
            out = cut(o);
        } else if (type == "Common") {
            out = common(o);
        } else if (type == "Fillet" || type == "Chamfer" || type == "MakeShell" || type == "MakeOffset" || type == "ClearTags") {
            out = node(o.at("shape"));
        } else if (type == "LinearPattern" || type == "CircularPattern") {
            const Pieces one = node(o.at("shape"));
            const int count = std::max(1, o.value("count", 1));
            check(one.size() * static_cast<size_t>(count));
            for (int i = 0; i < count; ++i) {
                Place m;
                if (type == "LinearPattern")
                    m.at = vector(o.at("stepOffset")) * i;
                else
                    m = about(vector(o.at("axisDirection")), number(o, "angleDegrees") * kPi / 180 / count * i, vector(o.at("axisOrigin")));
                append(out, i ? moved(one, m) : one);
            }
        } else if (type == "Mirror") {
            const V3 n = unit(vector(o.at("planeNormal"))), at = vector(o.at("planeOrigin"));
            Place m;
            m.x = V3{1, 0, 0} - n * (2 * n.x), m.y = V3{0, 1, 0} - n * (2 * n.y), m.z = V3{0, 0, 1} - n * (2 * n.z);
            m.at = n * (2 * dot(at, n));
            out = moved(node(o.at("shape")), m);
        } else if (type == "Instance") {
            const std::string ref = o.at("ref").get<std::string>();
            auto made = instances.find(ref);
            if (made == instances.end()) {
                if (!library || !library->contains(ref) || std::find(within.begin(), within.end(), ref) != within.end())
                    throw std::runtime_error("no library entry " + ref);
                within.push_back(ref);
                Pieces of = node(library->at(ref));
                within.pop_back();
                made = instances.emplace(ref, std::move(of)).first;
            }
            out = made->second;
        } else {
            throw std::runtime_error("no pieces for a " + type);
        }
        check(out.size());
        if (o.contains("transform"))
            out = moved(std::move(out), place(o.at("transform")));
        return out;
    }
};

// ---- what is left of them -------------------------------------------------

double volume(const Convex& c) { return (c.hi.x - c.lo.x) * (c.hi.y - c.lo.y) * (c.hi.z - c.lo.z); }

// Without those inside another (as far as by outside it).
Pieces withoutInner(Pieces ps, double by) {
    std::stable_sort(ps.begin(), ps.end(), [](const Convex& a, const Convex& b) { return volume(a) > volume(b); });
    Pieces out;
    for (Convex& p : ps) {
        const bool inner = std::any_of(out.begin(), out.end(), [&](const Convex& k) {
            for (int i = 0; i < 3; ++i)
                if (p.lo[i] < k.lo[i] - by || p.hi[i] > k.hi[i] + by)
                    return false;
            return std::all_of(p.v.begin(), p.v.end(), [&](const V3& at) { return outside(k, at) <= by; });
        });
        if (!inner)
            out.push_back(std::move(p));
    }
    return out;
}

double toNearest(const Pieces& ps, const V3& p, double enough) {
    double best = 1e300;
    for (const Convex& c : ps) {
        const double box = outsideBox(c, p);
        if (box >= best)
            continue;
        best = std::min(best, std::max(box, outside(c, p)));
        if (best <= enough)
            break;
    }
    return best;
}

// Whether one stands for them all: nowhere farther than by from them on its surface (nor, for one point in a
// hundred, than twice that), and no hollow in it that something could be in.
bool standsFor(const Convex& one, const Pieces& ps, double by, double hole) {
    std::vector<std::array<V3, 3>> tris;
    double all = 0;
    std::vector<double> upTo;
    for (const Face& f : one.f)
        for (size_t i = 1; i + 1 < f.v.size(); ++i) {
            tris.push_back({one.v[f.v[0]], one.v[f.v[i]], one.v[f.v[i + 1]]});
            all += length(cross(tris.back()[1] - tris.back()[0], tris.back()[2] - tris.back()[0]));
            upTo.push_back(all);
        }
    constexpr int kSamples = 600;
    int off = 0;
    for (int i = 0; i < kSamples; ++i) {
        const size_t t = std::min<size_t>(static_cast<size_t>(std::lower_bound(upTo.begin(), upTo.end(), all * (i + 0.5) / kSamples) - upTo.begin()), tris.size() - 1);
        double u = std::fmod(0.5 + i * 0.7548776662466927, 1.0), v = std::fmod(0.5 + i * 0.5698402909980532, 1.0);
        if (u + v > 1)
            u = 1 - u, v = 1 - v;
        const double d = toNearest(ps, tris[t][0] + (tris[t][1] - tris[t][0]) * u + (tris[t][2] - tris[t][0]) * v, by);
        if (d > 2 * by || (d > by && ++off > kSamples / 100))
            return false;
    }
    constexpr int kGrid = 9;
    for (int i = 0; i < kGrid * kGrid * kGrid; ++i) {
        const V3 u{(i % kGrid + 0.5) / kGrid, (i / kGrid % kGrid + 0.5) / kGrid, (i / kGrid / kGrid + 0.5) / kGrid};
        const V3 p{one.lo.x + (one.hi.x - one.lo.x) * u.x, one.lo.y + (one.hi.y - one.lo.y) * u.y, one.lo.z + (one.hi.z - one.lo.z) * u.z};
        if (outside(one, p) < -0.5 * hole && toNearest(ps, p, 0.5 * hole) > 0.5 * hole)
            return false;
    }
    return true;
}

Convex boxAround(const V3& lo, const V3& hi) {
    const V3 a{lo.x, lo.y, lo.z}, d = hi - lo;
    Convex c = *between({a, a + V3{d.x, 0, 0}, a + V3{d.x, d.y, 0}, a + V3{0, d.y, 0}},
                        {a + V3{0, 0, d.z}, a + V3{d.x, 0, d.z}, hi, a + V3{0, d.y, d.z}});
    c.exact = Exact{Piece::Kind::Box, (lo + hi) * 0.5, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, d * 0.5};
    return c;
}

std::optional<Convex> hullAround(const Pieces& ps) {
    std::vector<V3> p;
    for (const Convex& c : ps) {
        if (c.exact && c.exact->kind == Piece::Kind::Capsule) {   // (its ends are past its polyhedron's)
            const Exact& e = *c.exact;
            for (double s : {-1.0, 1.0})
                p.push_back(e.at + e.y * (s * (e.size.x + e.size.y)));
        }
        p.insert(p.end(), c.v.begin(), c.v.end());
    }
    if (p.size() > 3000) {   // (the farthest out in 2,000 directions are its corners, near enough)
        std::vector<V3> outer;
        constexpr int kWays = 2000;
        for (int i = 0; i < kWays; ++i) {
            const double z = 1 - (2 * i + 1.0) / kWays, r = std::sqrt(1 - z * z), a = i * 2.399963229728653;
            const V3 way{r * std::cos(a), r * std::sin(a), z};
            outer.push_back(*std::max_element(p.begin(), p.end(), [&](const V3& a, const V3& b) { return dot(a, way) < dot(b, way); }));
        }
        p = std::move(outer);
    }
    return hullOf(std::move(p));
}

// No more points than most: those farthest from the ones taken before.
std::vector<V3> fewer(const std::vector<V3>& p, size_t most) {
    if (p.size() <= most)
        return p;
    std::vector<V3> out{p[0]};
    std::vector<double> d(p.size(), 1e300);
    while (out.size() < most) {
        size_t far = 0;
        for (size_t i = 0; i < p.size(); ++i) {
            d[i] = std::min(d[i], length(p[i] - out.back()));
            if (d[i] > d[far])
                far = i;
        }
        out.push_back(p[far]);
    }
    return out;
}

// A box that cuts have left: six faces, square to each other.
std::optional<Exact> asBox(const Convex& c) {
    if (c.v.size() != 8)
        return std::nullopt;
    std::vector<V3> axes;
    for (const auto& [n, d] : planes(c)) {
        bool known = false;
        for (const V3& a : axes) {
            const double k = std::abs(dot(a, n));
            if (k > 1 - 1e-7)
                known = true;
            else if (k > 1e-4)
                return std::nullopt;
        }
        if (!known)
            axes.push_back(n);
    }
    if (axes.size() != 3)
        return std::nullopt;
    Exact e;
    e.kind = Piece::Kind::Box;
    for (int k = 0; k < 3; ++k) {
        double lo = 1e300, hi = -1e300;
        for (const V3& p : c.v)
            lo = std::min(lo, dot(axes[k], p)), hi = std::max(hi, dot(axes[k], p));
        e.size[k] = (hi - lo) / 2;
        e.at = e.at + axes[k] * ((hi + lo) / 2);
    }
    for (const V3& p : c.v)   // (each corner is one of its)
        for (int k = 0; k < 3; ++k)
            if (std::abs(std::abs(dot(axes[k], p - e.at)) - e.size[k]) > 1e-2)
                return std::nullopt;
    e.x = axes[0], e.y = axes[1], e.z = axes[2];
    return e;
}

Piece given(Convex c) {
    Piece out;
    if (!c.exact)
        c.exact = asBox(c);
    if (!c.exact) {
        // A pin is its box, and a sheet is given kThinnest: hulls so slight go wrong in 32-bit floats.
        constexpr double kThinnest = 1.0, kPin = 3.0, kPinWide = 8.0;
        const Around a = sizes({&c});
        if (a.size[0] < kPin && a.size[1] < kPinWide) {
            c.exact = Exact{Piece::Kind::Box, a.middle, a.axis[0], a.axis[1], a.axis[2],
                            V3{std::max(a.size[0], kThinnest), std::max(a.size[1], kThinnest), std::max(a.size[2], kThinnest)} * 0.5};
        } else if (const double thin = thickness(c); thin < kThinnest) {
            const V3 out = a.axis[0] * ((kThinnest - thin) / 2);
            const size_t n = c.v.size();
            for (size_t i = 0; i < n; ++i)
                c.v.push_back(c.v[i] - out), c.v[i] = c.v[i] + out;
            if (auto thicker = hullOf(c.v))
                c = std::move(*thicker);
        }
    }
    if (c.exact) {
        const Exact& e = *c.exact;
        out.kind = e.kind;
        for (int i = 0; i < 3; ++i)
            out.position[i] = static_cast<float>(e.at[i]), out.size[i] = static_cast<float>(e.size[i]);
        // (x may have been mirrored: made right-handed again)
        const V3 z = dot(cross(e.x, e.y), e.z) < 0 ? -e.z : e.z;
        const double m[3][3] = {{e.x.x, e.y.x, z.x}, {e.x.y, e.y.y, z.y}, {e.x.z, e.y.z, z.z}};
        double r[4];
        const double trace = m[0][0] + m[1][1] + m[2][2];
        if (trace > 0) {
            const double s = 2 * std::sqrt(trace + 1);
            r[0] = (m[2][1] - m[1][2]) / s, r[1] = (m[0][2] - m[2][0]) / s, r[2] = (m[1][0] - m[0][1]) / s, r[3] = s / 4;
        } else {
            const int i = m[0][0] > m[1][1] && m[0][0] > m[2][2] ? 0 : m[1][1] > m[2][2] ? 1 : 2, j = (i + 1) % 3, k = (i + 2) % 3;
            const double s = 2 * std::sqrt(std::max(1e-12, 1 + m[i][i] - m[j][j] - m[k][k]));
            r[i] = s / 4, r[j] = (m[j][i] + m[i][j]) / s, r[k] = (m[k][i] + m[i][k]) / s, r[3] = (m[k][j] - m[j][k]) / s;
        }
        for (int i = 0; i < 4; ++i)
            out.rotation[i] = static_cast<float>(r[i]);
        return out;
    }
    out.size[0] = static_cast<float>(thickness(c));
    for (const V3& p : fewer(c.v, kMostHullPoints))
        for (int i = 0; i < 3; ++i)
            out.points.push_back(static_cast<float>(p[i]));
    return out;
}

} // namespace

int PiecesVersion(std::string_view graphJson) {
    const auto names = [&](std::string_view s) { return graphJson.find(s) != std::string_view::npos; };
    if (!(names("\"MakeSphere\"") || names("\"MakeTorus\"")) || !(names("\"Cut\"") || names("\"Common\"")))
        return kPiecesVersion;
    try {
        const json document = json::parse(graphJson);
        return Deriver(PieceQuality{}).cutsTurned(document) ? 2 : kPiecesVersion;
    } catch (const std::exception&) {
        return kPiecesVersion;   // (PiecesOfJson says what is wrong with it)
    }
}

PieceResult PiecesOfJson(std::string_view graphJson, const std::string& sourceName, const PieceQuality& quality) {
    PieceResult result;
    try {
        json document = json::parse(graphJson);
        if (GraphHasExpressions(std::string(graphJson))) {
            const ResolvedGraph resolved = ResolveGraph(std::string(graphJson), sourceName);
            if (!resolved.ok()) {
                result.errors = resolved.errors;
                return result;
            }
            document = json::parse(resolved.json);
        }
        Pieces ps;
        PieceQuality now = quality;
        for (int attempt = 0;; ++attempt) {
            try {
                ps = withoutInner(Deriver(now).run(document), 0.5 * now.chord);
                if (ps.size() <= quality.mostPieces)
                    break;
            } catch (const TooMany&) {
                ps.clear();
            }
            result.coarse = true;
            if (attempt == 3)
                break;
            now.chord *= 2, now.smallestHole *= 2;
        }
        if (ps.empty() || ps.size() > quality.mostPieces) {
            // (no hole cut at all, and one shape of it: right for a grating, wrong for anything with an inside)
            now.smallestHole = 1e300;
            now.mostPieces = 1u << 20;
            ps = Deriver(now).run(document);
            const auto around = ps.empty() ? std::nullopt : hullAround(ps);
            if (!around || std::min({around->hi.x - around->lo.x, around->hi.y - around->lo.y, around->hi.z - around->lo.z}) > quality.panel) {
                result.errors.push_back(std::format("{}: over {} pieces, and not flat", sourceName, quality.mostPieces));
                return result;
            }
            ps = {*around};
        }
        if (ps.empty()) {
            result.errors.push_back(std::format("{}: nothing solid", sourceName));
            return result;
        }
        if (ps.size() > 1)
            if (const auto around = hullAround(ps)) {
                const double by = ps.size() > quality.busyPieces ? quality.busyShape : quality.oneShape;
                if (const Convex box = boxAround(around->lo, around->hi); standsFor(box, ps, quality.oneShape, quality.smallestHole))
                    ps = {box};
                else if (standsFor(*around, ps, by, quality.smallestHole))
                    ps = {*around};
            }
        V3 lo = ps[0].lo, hi = ps[0].hi;
        for (const Convex& c : ps) {
            lo = min(lo, c.lo), hi = max(hi, c.hi);
            result.pieces.push_back(given(c));
        }
        for (int i = 0; i < 3; ++i)
            result.boundsMin[i] = static_cast<float>(lo[i]), result.boundsMax[i] = static_cast<float>(hi[i]);
    } catch (const std::exception& e) {
        result.pieces.clear();
        result.errors.push_back(std::format("{}: {}", sourceName, e.what()));
    }
    return result;
}

} // namespace csg
