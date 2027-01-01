// Guards Pieces.hpp: what each operation's convex pieces fill, checked at points in and out of
// the solid it makes, and that a graph too fine for pieces is a panel or an error, never a block.

#include "TestHarness.hpp"

#include <CsgGraph/Hash.hpp>
#include <CsgGraph/Pieces.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace {

using P = std::array<double, 3>;

struct Plane {
  P normal;
  double at;
};

// A hull's faces: the planes through three of its corners with all the others on one side.
std::vector<Plane> facesOf(const csg::Piece& p) {
    std::vector<Plane> faces;
    const size_t n = p.kind == csg::Piece::Kind::Hull ? p.points.size() / 3 : 0;
    auto corner = [&](size_t i) { return P{p.points[3 * i], p.points[3 * i + 1], p.points[3 * i + 2]}; };
    for (size_t i = 0; i < n; ++i)
      for (size_t j = i + 1; j < n; ++j)
        for (size_t k = j + 1; k < n; ++k) {
          const P a = corner(i), b = corner(j), c = corner(k);
          const P u{b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
          P m{u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
          const double l = std::sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
          if (l < 1e-3)
            continue;
          auto side = [&](const P& q) { return (m[0] * (q[0] - a[0]) + m[1] * (q[1] - a[1]) + m[2] * (q[2] - a[2])) / l; };
          double lo = 0, hi = 0;
          for (size_t q = 0; q < n && (lo > -5e-3 || hi < 5e-3); ++q)
            lo = std::min(lo, side(corner(q))), hi = std::max(hi, side(corner(q)));
          const P unit{m[0] / l, m[1] / l, m[2] / l};
          const double d = unit[0] * a[0] + unit[1] * a[1] + unit[2] * a[2];
          if (hi < 5e-3)
            faces.push_back({unit, d});
          else if (lo > -5e-3)
            faces.push_back({{-unit[0], -unit[1], -unit[2]}, -d});
        }
    return faces;
}

bool holds(const csg::Piece& p, const std::vector<Plane>& faces, const P& at) {
  if (p.kind == csg::Piece::Kind::Hull)
    return std::all_of(faces.begin(), faces.end(), [&](const Plane& f) { return f.normal[0] * at[0] + f.normal[1] * at[1] + f.normal[2] * at[2] < f.at + 1e-2; });
  const P d{at[0] - p.position[0], at[1] - p.position[1], at[2] - p.position[2]};
  const double x = -p.rotation[0], y = -p.rotation[1], z = -p.rotation[2], w = p.rotation[3];
  const P t{2 * (y * d[2] - z * d[1]), 2 * (z * d[0] - x * d[2]), 2 * (x * d[1] - y * d[0])};
  const P l{d[0] + w * t[0] + y * t[2] - z * t[1], d[1] + w * t[1] + z * t[0] - x * t[2], d[2] + w * t[2] + x * t[1] - y * t[0]};
  const double r = std::hypot(l[0], l[2]);
  switch (p.kind) {
    case csg::Piece::Kind::Box:
      return std::abs(l[0]) <= p.size[0] && std::abs(l[1]) <= p.size[1] && std::abs(l[2]) <= p.size[2];
    case csg::Piece::Kind::Cylinder:
      return r <= p.size[0] && std::abs(l[1]) <= p.size[1];
    case csg::Piece::Kind::Capsule:
      return std::hypot(r, std::max(0.0, std::abs(l[1]) - p.size[1])) <= p.size[0];
    default:
      return std::hypot(r, l[1]) <= p.size[0];
  }
}

csg::PieceResult make(const std::string& operation, const csg::PieceQuality& q = {}) {
  csg::PieceResult r = csg::PiecesOfJson("{\"operation\": " + operation + "}", "test", q);
  for (const auto& e : r.errors)
    std::fprintf(stderr, "  %s\n", e.c_str());
  return r;
}

// Every point in the solid by more than the pieces may be off is in one, every point out of it by more is in none.
template <typename Depth>   // how deep a point is in the solid (less than 0: out), at least near its surface
void checkFills(const csg::PieceResult& r, const P& lo, const P& hi, double off, Depth depth, const char* what) {
  CHECK(r.ok());
  constexpr int kGrid = 23;
  std::vector<std::vector<Plane>> faces;
  for (const csg::Piece& p : r.pieces)
    faces.push_back(facesOf(p));
  int wrong = 0;
  for (int i = 0; i < kGrid * kGrid * kGrid; ++i) {
    const P u{(i % kGrid + 0.5) / kGrid, (i / kGrid % kGrid + 0.5) / kGrid, (i / kGrid / kGrid + 0.5) / kGrid};
    P at;
    for (int k = 0; k < 3; ++k)
      at[k] = lo[k] - 10 + (hi[k] - lo[k] + 20) * u[k];
    const double d = depth(at);
    if (std::abs(d) < off)
      continue;
    bool in = false;
    for (size_t k = 0; k < r.pieces.size() && !in; ++k)
      in = holds(r.pieces[k], faces[k], at);
    if (in != (d > 0) && wrong++ < 3)
      std::fprintf(stderr, "  %s: (%.1f %.1f %.1f), %.1f deep, is %s\n", what, at[0], at[1], at[2], d, in ? "in" : "out");
  }
  CHECK(wrong == 0);
}

double inBox(const P& p, const P& lo, const P& hi) {
  double d = 1e9;
  for (int k = 0; k < 3; ++k)
    d = std::min({d, p[k] - lo[k], hi[k] - p[k]});
  return d;
}

void testPrimitives() {
  const auto box = make(R"({"type": "MakeBox", "dx": 100, "dy": 60, "dz": 20, "transform": {"translation": [5, 0, 0]}})");
  CHECK(box.pieces.size() == 1 && box.pieces[0].kind == csg::Piece::Kind::Box);
  CHECK(box.ok() && std::abs(box.pieces[0].position[0] - 55) < 1e-4 && std::abs(box.pieces[0].size[0] * box.pieces[0].size[1] * box.pieces[0].size[2] - 15000) < 0.1);
  const auto rod = make(R"({"type": "MakeCylinder", "radius": 20, "height": 200, "transform": {"rotation": {"axis": [0, 1, 0], "angleDegrees": 90}}})");
  CHECK(rod.pieces.size() == 1 && rod.pieces[0].kind == csg::Piece::Kind::Cylinder && rod.pieces[0].size[0] == 20 && rod.pieces[0].size[1] == 100);
  checkFills(rod, {0, -20, -20}, {200, 20, 20}, 0.1, [](const P& p) { return std::min({20 - std::hypot(p[1], p[2]), p[0], 200 - p[0]}); }, "rod");
  CHECK(make(R"({"type": "MakeSphere", "radius": 30})").pieces.at(0).kind == csg::Piece::Kind::Sphere);
  checkFills(make(R"({"type": "MakeWedge", "dx": 100, "dy": 50, "dz": 80, "xmin": 20, "xmax": 60, "zmin": 10, "zmax": 40})"), {0, 0, 0}, {100, 50, 80}, 1,
             [](const P& p) {
               const double t = p[1] / 50;
               return 0.7 * inBox(p, {20 * t, 0, 10 * t}, {100 - 40 * t, 50, 80 - 40 * t});
             }, "wedge");
  // (OpenCASCADE's here is about Y)
  checkFills(make(R"({"type": "MakeTorus", "majorRadius": 200, "minorRadius": 20})"), {-220, -20, -220}, {220, 20, 220}, 2.5,
             [](const P& p) { return 20 - std::hypot(std::hypot(p[0], p[2]) - 200, p[1]); }, "torus");
}

void testCuts() {
  // a hatch: a way through that a hand or a body fits
  const auto plate = make(R"({"type": "Cut", "objects": [{"type": "MakeBox", "dx": 400, "dy": 400, "dz": 30}],
    "tools": [{"type": "MakeCylinder", "radius": 120, "height": 50, "transform": {"translation": [200, 200, -10]}}]})");
  checkFills(plate, {0, 0, 0}, {400, 400, 30}, 2.5,
             [](const P& p) { return std::min(inBox(p, {0, 0, 0}, {400, 400, 30}), std::hypot(p[0] - 200, p[1] - 200) - 120); }, "plate");
  // one too small for either stays filled; so does each of a pattern, however far apart they are
  const auto holes = make(R"({"type": "Cut", "objects": [{"type": "MakeBox", "dx": 400, "dy": 400, "dz": 30}],
    "tools": [{"type": "LinearPattern", "count": 5, "stepOffset": [60, 0, 0],
               "shape": {"type": "MakeCylinder", "radius": 10, "height": 50, "transform": {"translation": [50, 200, -10]}}}]})");
  CHECK(holes.pieces.size() == 1 && holes.pieces[0].kind == csg::Piece::Kind::Box);
  // a box in a box is six boxes
  const auto shell = make(R"({"type": "Cut", "objects": [{"type": "MakeBox", "dx": 300, "dy": 200, "dz": 100}],
    "tools": [{"type": "MakeBox", "dx": 296, "dy": 196, "dz": 96, "transform": {"translation": [2, 2, 2]}}]})");
  CHECK(shell.pieces.size() == 6 && std::all_of(shell.pieces.begin(), shell.pieces.end(), [](const csg::Piece& p) { return p.kind == csg::Piece::Kind::Box; }));
  checkFills(shell, {0, 0, 0}, {300, 200, 100}, 0.1,
             [](const P& p) { return std::min(inBox(p, {0, 0, 0}, {300, 200, 100}), -inBox(p, {2, 2, 2}, {298, 198, 98})); }, "shell");
  // a tank, hollow
  const auto tank = make(R"({"type": "Cut", "objects": [{"type": "MakeSphere", "radius": 2300}], "tools": [{"type": "MakeSphere", "radius": 2200}]})");
  checkFills(tank, {-2300, -2300, -2300}, {2300, 2300, 2300}, 20,
             [](const P& p) { const double r = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]); return std::min(2300 - r, r - 2200); }, "tank");
  checkFills(make(R"({"type": "Common", "shapes": [{"type": "MakeBox", "dx": 100, "dy": 100, "dz": 100},
    {"type": "MakeCylinder", "radius": 80, "height": 60}]})"), {0, 0, 0}, {100, 100, 60}, 2.5,
             [](const P& p) { return std::min(inBox(p, {0, 0, 0}, {100, 100, 60}), 80 - std::hypot(p[0], p[1])); }, "common");
}

void testProfiles() {
  // an L, not convex, and hollow about the axis
  checkFills(make(R"({"type": "Extrude", "height": 50, "profile": [[0, 0], [200, 0], [200, 40], [40, 40], [40, 160], [0, 160]]})"), {0, 0, 0}, {200, 160, 50}, 0.1,
             [](const P& p) { return std::max(inBox(p, {0, 0, 0}, {200, 40, 50}), inBox(p, {0, 0, 0}, {40, 160, 50})); }, "L");
  checkFills(make(R"({"type": "Revolve", "profile": [[600, 0], [640, 0], [640, 300], [600, 300]]})"), {-640, -640, 0}, {640, 640, 300}, 3,
             [](const P& p) { const double r = std::hypot(p[0], p[1]); return std::min({r - 600, 640 - r, p[2], 300 - p[2]}); }, "ring");
  // a rail, bent; flat at its ends
  const auto rail = make(R"({"type": "Sweep", "radius": 17, "pathPoints": [[0, 0, 0], [0, 0, 300], [500, 0, 300]], "bendRadius": 100})");
  checkFills(rail, {-17, -17, 0}, {500, 17, 317}, 3,
             [](const P& p) {
               const double straight = 17 - std::hypot(p[0], p[1]), across = 17 - std::hypot(p[1], p[2] - 300);
               if (p[2] < 200)
                 return std::min(straight, p[2]);
               if (p[0] > 100)
                 return std::min(across, 500 - p[0]);
               return 17 - std::hypot(std::hypot(p[0] - 100, p[2] - 200) - 100, p[1]);
             }, "rail");
  checkFills(make(R"({"type": "Loft", "ruled": true, "shapes": [{"type": "Profile", "profile": [[0, 0], [100, 0], [100, 100], [0, 100]]},
    {"type": "Profile", "profile": [[25, 25], [75, 25], [75, 75], [25, 75]], "transform": {"translation": [0, 0, 100]}}]})"), {0, 0, 0}, {100, 100, 100}, 1,
             [](const P& p) { const double t = p[2] / 4; return 0.9 * inBox(p, {t, t, 0}, {100 - t, 100 - t, 100}); }, "loft");
}

void testFine() {
  // a grating: more bars than there may be pieces, but flat, so a panel
  const auto grating = [](const char* height) {
    return std::string(R"({"type": "Fuse", "shapes": [
      {"type": "LinearPattern", "count": 90, "stepOffset": [44, 0, 0], "shape": {"type": "MakeBox", "dx": 4, "dy": 4000, "dz": )") + height + R"(}},
      {"type": "LinearPattern", "count": 90, "stepOffset": [0, 44, 0], "shape": {"type": "MakeBox", "dx": 4000, "dy": 4, "dz": )" + height + "}}]}";
  };
  csg::PieceQuality few;
  few.mostPieces = 100, few.busyShape = 1, few.oneShape = 1;
  const auto panel = make(grating("30"), few);
  CHECK(panel.coarse && panel.pieces.size() == 1);
  // the same as deep as a room is no panel, and no block either
  const auto deep = csg::PiecesOfJson("{\"operation\": " + grating("2000") + "}", "deep", few);
  CHECK(!deep.ok() && !deep.errors.empty());
  CHECK(!csg::PiecesOfJson("{", "broken").ok());
  CHECK(!csg::PiecesOfJson(R"({"operation": {"type": "Instance", "ref": "gone"}})", "gone").ok());
  CHECK(!csg::PiecesOfJson(R"({"operation": {"type": "Instance", "ref": "a"}, "library": {"a": {"type": "Instance", "ref": "a"}}})", "itself").ok());
  // the same graph always gives the same pieces
  const std::string cup = R"({"type": "Cut", "objects": [{"type": "MakeCone", "bottomRadius": 50, "topRadius": 70, "height": 120}],
    "tools": [{"type": "MakeCone", "bottomRadius": 45, "topRadius": 66, "height": 120, "transform": {"translation": [0, 0, 6]}}]})";
  const auto a = make(cup), b = make(cup);
  CHECK(a.pieces.size() == b.pieces.size() && std::equal(a.pieces.begin(), a.pieces.end(), b.pieces.begin(), [](const csg::Piece& p, const csg::Piece& q) { return p.points == q.points; }));
}

// Shapes turned about one axis that cut each other: as true as their curves, however large.
void testTurned() {
  // a pressure dome: a 30 mm shell cut out of a ball of 12.9 m
  checkFills(make(R"({"type": "Cut", "objects": [{"type": "Common", "shapes": [
      {"type": "MakeSphere", "radius": 12888, "transform": {"translation": [0, 0, 12088]}},
      {"type": "MakeCylinder", "radius": 4470, "height": 801, "transform": {"translation": [0, 0, -801]}}]}],
    "tools": [{"type": "MakeSphere", "radius": 12858, "transform": {"translation": [0, 0, 12088]}}]})"), {-4470, -4470, -801}, {4470, 4470, 0}, 6,
             [](const P& p) {
               const double r = std::hypot(p[0], p[1]), d = std::hypot(r, p[2] - 12088);
               return std::min({12888 - d, d - 12858, 4470 - r, -p[2]});
             }, "dome");
  // a cove: a ring's quarter taken out of a wall, the ring lying about Y and turned onto Z
  checkFills(make(R"({"type": "Cut", "objects": [{"type": "Cut", "objects": [{"type": "MakeCylinder", "radius": 2850, "height": 480}],
      "tools": [{"type": "MakeCylinder", "radius": 2600, "height": 500, "transform": {"translation": [0, 0, -10]}}]}],
    "tools": [{"type": "MakeTorus", "majorRadius": 2600, "minorRadius": 200, "transform": {"rotation": {"axis": [1, 0, 0], "angleDegrees": 90}}}]})"),
             {-2850, -2850, 0}, {2850, 2850, 480}, 5,
             [](const P& p) {
               const double r = std::hypot(p[0], p[1]);
               return std::min({2850 - r, r - 2600, p[2], 480 - p[2], std::hypot(r - 2600, p[2]) - 200});
             }, "cove");
  // what a host kept of any other graph is still good
  CHECK(csg::PiecesVersion(R"({"operation": {"type": "Cut", "objects": [{"type": "MakeSphere", "radius": 50}], "tools": [{"type": "MakeCylinder", "radius": 30, "height": 200, "transform": {"translation": [0, 0, -100]}}]}})") == 2);
  CHECK(csg::PiecesVersion(R"({"operation": {"type": "Cut", "objects": [{"type": "MakeSphere", "radius": 50}], "tools": [{"type": "MakeBox", "dx": 30, "dy": 30, "dz": 200}]}})") == csg::kPiecesVersion);
  CHECK(csg::PiecesVersion(R"({"operation": {"type": "MakeSphere", "radius": 50}})") == csg::kPiecesVersion && csg::PiecesVersion("no graph") == csg::kPiecesVersion);
}

void testRulesHash() {
  std::ifstream file(PIECES_SOURCE, std::ios::binary);
  std::string rules{std::istreambuf_iterator<char>(file), {}};
  std::erase(rules, '\r');
  CHECK(!rules.empty() && csg::PiecesRulesHash() == csg::Sha256Hex(rules));
}

}  // namespace

int main() {
  testPrimitives();
  testCuts();
  testProfiles();
  testTurned();
  testFine();
  testRulesHash();
  return Finish("CsgGraphPiecesTest");
}
