#pragma once

// Graph file in, mesh out. Nothing here names an OpenCASCADE or nlohmann type,
// so linking CsgGraph does not spread either through the host: both live behind
// the implementation in src/.

#include <CsgGraph/Mesh.hpp>
#include <CsgGraph/Tube.hpp>

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace csg {

// Quality of the tessellation a graph is evaluated at. An offline bake wants
// Fine; an interactive preview trades accuracy for turnaround.
struct TessellationQuality {
    double linearDeflection = 0.001;
    double angularDeflection = 0.1;
    // The shortest edge the mesher makes; 0: OCCT's default (a tenth of the
    // linear deflection). Small fillets, holes and lettering otherwise get as
    // many triangles as large curves, most of them under a pixel.
    double minSize = 0.0;
    // Experimental (off by default; csg_tess_report measures them):
    // - unifyFaces: faces a boolean split that lie on one surface (a wall's
    //   coplanar pieces) are merged back before meshing, their tags kept;
    // - smallAngle: the angular deflection used on a part smaller than
    //   smallSize (its bounding box's diagonal, model units): small round
    //   features (screws, knobs) stop getting as many segments round as large
    //   curves. 0: off.
    bool unifyFaces = false;
    double smallAngle = 0.0, smallSize = 0.0;

    static TessellationQuality Fine() { return {0.001, 0.1}; }
    static TessellationQuality Preview() { return {0.05, 0.5}; }
};

// How the messages of the checks on finished shapes begin: a result that isn't what
// its inputs make, or isn't valid. The mesh is there all the same; a host that
// wants to list or refuse such parts can tell them by this.
inline constexpr std::string_view kCheckWarning = "Warning: Check: ";

// In the message of a graph that needed more memory than there was, or than it was allowed.
inline constexpr std::string_view kOutOfMemory = "out of memory";

struct EvalResult {
    Mesh mesh;
    float boundsMin[3] = {0.0f, 0.0f, 0.0f};
    float boundsMax[3] = {0.0f, 0.0f, 0.0f};
    // Every diagnostic the evaluation produced. Non-empty with a valid mesh means
    // the graph built but something in it was reported; empty mesh means it failed.
    std::vector<std::string> errors;
    double evalMs = 0.0;
    // When the graph is a round tube (its operation a Sweep of a radius along a
    // Spline path, untransformed), its curve; otherwise not valid().
    Tube tube;

    bool ok() const { return !mesh.empty(); }
    uint32_t triangleCount() const { return static_cast<uint32_t>(mesh.triangleCount()); }
};

// Evaluates a graph file (schema/csg_graph.schema.json) into a mesh. Never
// throws: parse, validation and OpenCASCADE failures all come back in errors.
EvalResult EvaluateFile(const std::filesystem::path& graphPath,
                        TessellationQuality quality = TessellationQuality::Fine());

// Same, for a graph already held in memory. sourceName prefixes diagnostics.
EvalResult EvaluateJson(std::string_view graphJson, const std::string& sourceName,
                        TessellationQuality quality = TessellationQuality::Fine());

} // namespace csg
