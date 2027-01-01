#pragma once

// A graph as convex pieces, for a host's physics: boxes, cylinders, capsules, spheres and
// convex hulls that together fill what the graph's solid fills, near enough to touch and to
// move past. Worked out from the operations themselves: no solid is made and no mesh, so it
// takes milliseconds where an evaluation takes seconds.
//
// What is left out or rounded (PieceQuality): fillets, chamfers and offsets; holes too narrow
// for a hand; the curve between a round thing's chords. A lathe-turned wall comes out as
// rings of hulls, a hose as a run of capsules.
//
// Needs no OpenCASCADE and names no JSON type.

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace csg {

// Bumped when the pieces of every graph change: what a host has kept is then out of date.
constexpr int kPiecesVersion = 1;
// The version of this graph's: over kPiecesVersion where a change since makes others of it, so that a host works out
// only those again. 2: turned shapes that cut each other, a ball or a ring among them. Cheap for all others.
int PiecesVersion(std::string_view graphJson);
// The SHA-256 of the rules themselves, src/Pieces.cpp as it was when the library was built. It changes with every edit
// of that file, one that changes no pieces too, so nothing can be missed: pieces kept under another may be out of date.
// (Not in it: PieceQuality's defaults, which are in this header. A host that relies on them names those as well.)
std::string PiecesRulesHash();

struct Piece {
    enum class Kind : uint8_t { Box, Cylinder, Capsule, Sphere, Hull };
    Kind kind = Kind::Hull;
    // Its own frame in the graph's (a Hull's points are in the graph's frame: these are left as they are).
    float position[3] = {0.0f, 0.0f, 0.0f};
    float rotation[4] = {0.0f, 0.0f, 0.0f, 1.0f}; // x y z w
    // Box: half extents. Cylinder: radius, half its height, along its own Y. Capsule: radius, half the
    // height of its straight part, along its own Y. Sphere: radius. Hull: how thick it is, at its thinnest.
    float size[3] = {0.0f, 0.0f, 0.0f};
    std::vector<float> points; // Hull: xyz each, no more than kMostHullPoints
};

constexpr uint32_t kMostHullPoints = 200;

// Lengths in the graph's units, which are taken to be mm.
struct PieceQuality {
    double chord = 2.0;          // how far a curve may be from the flat pieces that stand for it
    double smallestHole = 40.0;  // a cut narrower than this is left filled
    double oneShape = 5.0;       // pieces are given as one box or hull if that is no farther than this from them
    double busyShape = 15.0;     // the same where there are more than busyPieces of them
    uint32_t busyPieces = 64;
    uint32_t mostPieces = 4096;  // over this, coarser; what still has more and is flat is one panel
    double panel = 80.0;         // how thick "flat" is at most (a grating)
};

struct PieceResult {
    std::vector<Piece> pieces;
    float boundsMin[3] = {0.0f, 0.0f, 0.0f}, boundsMax[3] = {0.0f, 0.0f, 0.0f}; // theirs
    bool coarse = false;               // too many at the quality asked for
    std::vector<std::string> errors;   // with no pieces: why

    bool ok() const { return !pieces.empty(); }
};

// Never throws.
PieceResult PiecesOfJson(std::string_view graphJson, const std::string& sourceName, const PieceQuality& quality = {});

} // namespace csg
