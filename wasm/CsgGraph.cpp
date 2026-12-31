// CsgGraph as a WebAssembly module: what CsgGraph.mjs calls. Texts go in and out as UTF-8, a result's numbers are read
// where they lie, and what describes them comes as JSON.

#include <CsgGraph/Evaluate.hpp>
#include <CsgGraph/Pieces.hpp>
#include <CsgGraph/Schema.hpp>

#include <nlohmann/json.hpp>

#include <cstdlib>
#include <cstring>
#include <utility>

#define EXPORT(name) __attribute__((export_name(#name)))

namespace {

using json = nlohmann::json;

// (freed by the caller; a message may quote a text that is not UTF-8)
char* Text(const std::string& s) {
    auto* out = static_cast<char*>(std::malloc(s.size() + 1));
    if (out)
        std::memcpy(out, s.c_str(), s.size() + 1);
    return out;
}
char* Text(const json& j) { return Text(j.dump(-1, ' ', false, json::error_handler_t::replace)); }

json Tags(const std::vector<uint32_t>& tags, const std::vector<std::string>& names) {
    json out = json::array();
    for (uint32_t t : tags)
        out.push_back(names[t]);
    return out;
}

json Describe(const csg::Property& p) {
    static constexpr const char* kinds[] = {"number", "integer", "bool", "text", "numbers", "rows", "texts", "curves",
                                            "shape", "shapes", "transform", "tagMap", "tagRules"};
    json out{{"name", p.name}, {"kind", kinds[static_cast<int>(p.kind)]}};
    if (p.required)
        out["required"] = true;
    if (!p.defaultJson.empty())
        out["default"] = json::parse(p.defaultJson);
    if (!p.choices.empty())
        out["choices"] = p.choices;
    if (!p.description.empty())
        out["description"] = p.description;
    if (p.limit != csg::Property::Limit::None)
        out[p.limit == csg::Property::Limit::Above ? "above" : "least"] = p.minimum;
    for (const auto& [name, value] : {std::pair{"minCount", p.minCount}, {"maxCount", p.maxCount}, {"minWidth", p.minWidth}, {"maxWidth", p.maxWidth}})
        if (value)
            out[name] = value;
    return out;
}

} // namespace

extern "C" {

// What a thread's variables ask to have destroyed when it ends: this one doesn't.
__attribute__((weak)) int __cxa_thread_atexit(void (*)(void*), void*, void*) { return 0; }

EXPORT(evaluate) csg::EvalResult* Evaluate(const char* graph, const char* name, double linear, double angular, double minSize, int unifyFaces) {
    csg::TessellationQuality quality{linear, angular, minSize};
    quality.unifyFaces = unifyFaces != 0;
    return new csg::EvalResult(csg::EvaluateJson(graph, name, quality));
}
EXPORT(result_free) void ResultFree(csg::EvalResult* r) { delete r; }

// Where its vertices are and how many (12 floats each: position, normal, uv, tangent), its indices, its edges' indices.
EXPORT(result_arrays) void ResultArrays(const csg::EvalResult* r, uint32_t out[6]) {
    static_assert(sizeof(csg::Vertex) == 12 * sizeof(float));
    const auto at = [](const auto& v) { return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(v.data())); };
    const csg::Mesh& m = r->mesh;
    out[0] = at(m.vertices), out[1] = static_cast<uint32_t>(m.vertices.size());
    out[2] = at(m.indices), out[3] = static_cast<uint32_t>(m.indices.size());
    out[4] = at(m.edgeIndices), out[5] = static_cast<uint32_t>(m.edgeIndices.size());
}
EXPORT(result_info) char* ResultInfo(const csg::EvalResult* r) {
    json faces = json::array(), faceTags = json::array(), edges = json::array();
    for (const csg::MeshFace& f : r->mesh.faces) {
        faces.push_back(f.firstIndex), faces.push_back(f.indexCount);
        faceTags.push_back(Tags(f.tags, r->mesh.faceTagNames));
    }
    for (const csg::MeshEdge& e : r->mesh.edges)
        edges.push_back({{"first", e.firstIndex}, {"count", e.indexCount}, {"tags", Tags(e.tags, r->mesh.edgeTagNames)}});
    return Text(json{{"faces", faces}, {"faceTags", faceTags}, {"edges", edges}, {"messages", r->errors}, {"ms", r->evalMs}});
}

EXPORT(pieces) char* Pieces(const char* graph, const char* name) {
    static constexpr const char* kinds[] = {"box", "cylinder", "capsule", "sphere", "hull"};
    const csg::PieceResult r = csg::PiecesOfJson(graph, name);
    json pieces = json::array();
    for (const csg::Piece& p : r.pieces)
        pieces.push_back({{"kind", kinds[static_cast<int>(p.kind)]}, {"position", p.position}, {"rotation", p.rotation}, {"size", p.size}, {"points", p.points}});
    return Text(json{{"pieces", pieces}, {"coarse", r.coarse}, {"messages", r.errors}});
}

EXPORT(operations) char* Operations() {
    const auto all = [](const std::vector<csg::Property>& properties) {
        json out = json::array();
        for (const csg::Property& p : properties)
            out.push_back(Describe(p));
        return out;
    };
    json out = json::array();
    for (const csg::Operation& o : csg::Operations()) {
        json choices = json::array();
        for (const csg::PropertyChoice& c : o.choices)
            choices.push_back({{"names", c.names}, {"exactlyOne", c.exactlyOne}});
        out.push_back({{"name", o.name}, {"description", o.description}, {"properties", all(o.properties)}, {"faceTags", o.faceTags},
                       {"edgeTags", o.edgeTags}, {"choices", choices}});
    }
    return Text(json{{"operations", out}, {"common", all(csg::CommonProperties())}});
}
EXPORT(schema) char* Schema() { return Text(csg::SchemaJson()); }

} // extern "C"
