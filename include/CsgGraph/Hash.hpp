#pragma once

// A name for a graph by what is in it, for a host that keeps meshes: two graphs
// written differently (order, spacing, 14 or 14.0) that say the same get the same.
//   Sha256Hex(CanonicalJson(graph))

#include <string>
#include <string_view>

namespace csg {

// Sorted keys, no whitespace, numbers in their shortest round-trip form with
// integral values written as integers. Empty where the text is no JSON.
std::string CanonicalJson(std::string_view json);
std::string Sha256Hex(std::string_view bytes);

} // namespace csg
