#pragma once

// A CSG graph as loaded: read, checked, evaluated. Like Evaluate.hpp, nothing
// here names an OpenCASCADE or nlohmann type -- the document is held behind a
// pimpl -- so a host can work with graphs without inheriting either dependency.
//
// It is not an editor: a host that edits graphs holds them in its own tree
// (its scene, for one) and hands CsgGraph the JSON to evaluate.
// Nodes are addressed by JSON pointer ("/operation/shape/tools/1").

#include <CsgGraph/Evaluate.hpp>
#include <CsgGraph/Params.hpp>

#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace csg {

// Which slot of its parent a node occupies.
enum class NodeSlot {
    Operation, // the graph root
    Shape,     // single-child modifiers (Fillet, MakeShell, Mirror, ...)
    Shapes,    // Fuse / Common, and a Loft's Profile sections
    Objects,   // Cut
    Tools,     // Cut
    Library    // a named entry in the root library
};

struct NodeView {
    std::string pointer;
    std::string type;
    NodeSlot slot = NodeSlot::Operation;
    std::string slotName; // for Library entries, the library key
    int depth = 0;

    // Scalar and array parameters, minus the structural keys (type, shape,
    // shapes, objects, tools, transform, faceTags, edgeTags, intersection*Tags).
    Params params;

    // Local transform, present only when the node has a "transform" block.
    bool hasTransform = false;
    float translation[3] = {0.0f, 0.0f, 0.0f};
    float rotationAxis[3] = {0.0f, 0.0f, 1.0f};
    float rotationAngleDegrees = 0.0f;

    std::vector<std::pair<std::string, std::string>> faceTags;
    std::vector<std::pair<std::string, std::string>> edgeTags;
};

class Document {
public:
    ~Document();
    Document(const Document&) = delete;
    Document& operator=(const Document&) = delete;

    // Both return nullptr with a reason in outError.
    static std::unique_ptr<Document> Load(const std::filesystem::path& path, std::string& outError);
    static std::unique_ptr<Document> FromJson(std::string_view json, std::string sourceName,
                                                 std::string& outError);

    const std::filesystem::path& path() const;
    const std::string& sourceName() const;

    // Depth-first: the root operation and its children, then each library entry.
    std::vector<NodeView> flatten() const;
    std::string toJson() const;

    // Structural checks against the operations in Schema.hpp:
    // operation types, per-type required parameters, legal intrinsic tag names,
    // array minimums, Instance refs and library cycles. Empty means valid.
    std::vector<std::string> validate() const;

    // Evaluates the document without going through disk.
    EvalResult evaluate(TessellationQuality quality = TessellationQuality::Preview()) const;

private:
    Document();
    struct Impl;
    std::unique_ptr<Impl> impl;
};

} // namespace csg
