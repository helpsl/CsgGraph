#pragma once

// Internal header: structural validation of a procedural-geometry graph,
// against the operations Schema.hpp describes.
//
// Both the editable document and the evaluator use this. The evaluator has to,
// because Parser reads required parameters unconditionally -- handing it
// a graph that is missing one aborts the process rather than failing gracefully.

#include <nlohmann/json.hpp>
#include <string>
#include <vector>

namespace csg {

// Empty means the graph is structurally sound and safe to evaluate.
std::vector<std::string> ValidateGraph(const nlohmann::json& document);

// The names a primitive gives its own faces and edges (empty for other types).
const std::vector<std::string>& IntrinsicFaceTags(const std::string& type);
const std::vector<std::string>& IntrinsicEdgeTags(const std::string& type);

} // namespace csg
