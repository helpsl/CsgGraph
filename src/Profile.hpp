#pragma once

// Internal header: builds the 2-D outlines that Extrude, Revolve, Sweep and
// Loft shape their solids from. Exposes OpenCASCADE types, so it stays under src/.

#include <nlohmann/json.hpp>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <CsgGraph/Tube.hpp>
#include <string>

namespace csg {

// A closed planar face in the XY plane (z = 0) from a profile: rows of
// [x, y] or [x, y, r], where r rounds the corner at that vertex. With smooth,
// a periodic B-spline passes through the points instead (radii are ignored).
// curves: parts of the outline that are one smooth curve between straight edges:
// [{"from": i, "to": j, "startTangent": [x, y], "endTangent": [x, y]}, ...], a C2
// cubic through points i..j (0-based, i + 1 < j), the tangents (directions) optional.
// Returns a null face and sets error on failure.
TopoDS_Face BuildProfileFace(const nlohmann::json& rows, bool smooth, std::string& error,
                             const nlohmann::json& curves = {});

// A path through 3-D points: a polyline, or with spline a B-spline fitted to them
// (GeomAPI_PointsToBSpline: up to degree 8; on uneven or dense points it rings and a
// pipe along it can fail), or with interpolate too a cubic C2 B-spline exactly through
// them (GeomAPI_Interpolate). Returns a null wire and sets error on failure.
TopoDS_Wire BuildPathWire(const nlohmann::json& points, bool spline, std::string& error, bool interpolate = false, double bendRadius = 0.0);

// A Sweep node's curve, when it is a tube: a numeric radius along a Spline path,
// no transform. The path is built as BuildPathWire builds it for the solid.
// False (error empty) when the node is not one; false with error on failure.
bool TubeOfSweep(const nlohmann::json& node, Tube& out, std::string& error);

} // namespace csg
