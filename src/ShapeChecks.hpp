#pragma once

// Internal header: exposes OpenCASCADE types, so it stays under src/.
//
// Whether a boolean's result is the shape its inputs make. OpenCASCADE can drop a
// piece or skip a tool and still return a valid solid, so validity says nothing
// about it; these checks compare the result with the inputs themselves.

#include <CsgGraph/Mesh.hpp>

#include <TopoDS_Shape.hxx>
#include <string>
#include <vector>

namespace csg {

enum class BooleanKind { Fuse, Cut, Common };

struct BooleanInput {
    TopoDS_Shape shape;
    std::string name;  // where it stands in the node, for the message: "shapes/1", "tools/0", "copy 3"
    bool tool = false; // a Cut's tool; the others are its objects
};

// What is wrong with the result, a line each; empty where nothing was found.
// - Lines are laid through every input. Along them each stretch between two
//   surfaces lies inside or outside the inputs, which says whether it must lie
//   inside the result.
// Nothing is checked where an input has no solid (a shell, a failed child).
std::vector<std::string> CheckBoolean(BooleanKind kind, const std::vector<BooleanInput>& inputs,
                                      const TopoDS_Shape& result);

// Whether OpenCASCADE finds a fault in the shape that shows in its mesh. A mitred
// sweep's edges have ranges it objects to, and it can't orient their faces for it,
// but their mesh is right: that alone is no fault here.
bool HasFault(const TopoDS_Shape& shape);

// Whether a solid's mesh is closed, and its faces look outwards: every triangle's edge has a neighbour that runs
// the other way. A face that is missing, doubled or turned over leaves some without.
// What is wrong, or empty. Hairline gaps (kHairline) are let be. Only for shapes that are
// all solid: a face by itself has edges of its own.
std::string CheckClosed(const Mesh& mesh);
bool IsAllSolid(const TopoDS_Shape& shape);

} // namespace csg
