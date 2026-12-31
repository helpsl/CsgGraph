#pragma once

// Internal header: exposes OpenCASCADE types, so it stays under src/ where they
// cannot escape the library. Consumers use CsgGraph/Evaluate.hpp.

#include <CsgGraph/Mesh.hpp>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <string>
#include <unordered_map>
#include <vector>

namespace csg {

// The parser's tags (ParserState) after evaluation. Entries for faces or edges
// that are no longer part of the shape are ignored.
struct TagMaps {
    const std::unordered_map<std::string, std::vector<TopoDS_Face>>& faces;
    const std::unordered_map<std::string, std::vector<TopoDS_Edge>>& edges;
};

// Tessellates a solid into an indexed triangle mesh, with each face's and edge's
// tags carried onto Mesh::faces and Mesh::edges. The deflections and the
// shortest edge (minSize; 0: OCCT's default) are the caller's quality knob. Returns an empty mesh on failure, with the reason
// appended to errors.
Mesh TessellateShape(const TopoDS_Shape& shape, const TagMaps& tags, double linearDeflection,
                     double angularDeflection, double minSize, std::vector<std::string>& errors);

// Merges the faces (and edges) that lie on one surface, as booleans leave them
// split (OCCT's ShapeUpgrade_UnifySameDomain), and moves the tags onto the
// merged faces and edges.
TopoDS_Shape UnifyFaces(const TopoDS_Shape& shape, std::unordered_map<std::string, std::vector<TopoDS_Face>>& faceTags,
                        std::unordered_map<std::string, std::vector<TopoDS_Edge>>& edgeTags);

// Axis-aligned bounds of a solid, for selection highlighting and picking.
void ShapeBounds(const TopoDS_Shape& shape, float outMin[3], float outMax[3]);

} // namespace csg
