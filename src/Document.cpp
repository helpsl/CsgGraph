#include <CsgGraph/Design.hpp>
#include <CsgGraph/Document.hpp>

#include "GraphValidation.hpp"

#include <algorithm>
#include <format>
#include <fstream>
#include <nlohmann/json.hpp>
#include <set>

using json = nlohmann::json;

namespace csg {

namespace {

// Keys that describe structure rather than a value. Everything else on a node
// is a parameter.
const std::set<std::string> kStructuralKeys = {"type",      "shape",      "shapes",
                                               "objects",   "tools",      "transform",
                                               "faceTags",  "edgeTags",   "intersectionEdgeTags",
                                               "intersectionFaceTags"};

// Params has no string-array kind, so arrays of tag names travel as one
// comma-separated string.
std::string JoinStrings(const json& array) {
    std::string joined;
    for (const auto& entry : array) {
        if (!entry.is_string())
            continue;
        if (!joined.empty())
            joined += ", ";
        joined += entry.get<std::string>();
    }
    return joined;
}

bool IsFlatNumberArray(const json& value) {
    if (!value.is_array())
        return false;
    return std::all_of(value.begin(), value.end(), [](const json& v) { return v.is_number(); });
}

bool IsNumberRowArray(const json& value, size_t& outWidth) {
    if (!value.is_array() || value.empty())
        return false;
    outWidth = 0;
    for (const auto& row : value) {
        if (!IsFlatNumberArray(row) || row.empty())
            return false;
        if (outWidth == 0)
            outWidth = row.size();
        else if (row.size() != outWidth)
            return false;
    }
    return outWidth > 0;
}

bool IsStringArray(const json& value) {
    if (!value.is_array())
        return false;
    return std::all_of(value.begin(), value.end(), [](const json& v) { return v.is_string(); });
}

void ReadParams(const json& node, Params& outParams) {
    for (const auto& [key, value] : node.items()) {
        if (kStructuralKeys.contains(key))
            continue;
        if (value.is_boolean()) {
            outParams.setBool(key, value.get<bool>());
        } else if (value.is_number()) {
            outParams.setNumber(key, value.get<double>());
        } else if (value.is_string()) {
            outParams.setString(key, value.get<std::string>());
        } else if (IsFlatNumberArray(value)) {
            std::vector<double> numbers;
            for (const auto& v : value)
                numbers.push_back(v.get<double>());
            outParams.setNumberArray(key, numbers);
        } else if (size_t width = 0; IsNumberRowArray(value, width)) {
            // Rows are flattened.
            std::vector<double> numbers;
            for (const auto& row : value)
                for (const auto& v : row)
                    numbers.push_back(v.get<double>());
            outParams.setNumberArray(key, numbers);
        } else if (IsStringArray(value)) {
            outParams.setString(key, JoinStrings(value));
        } else {
            outParams.setString(key, value.dump());
        }
    }
}

void ReadTransform(const json& node, NodeView& view) {
    if (!node.contains("transform") || !node["transform"].is_object())
        return;
    const json& transform = node["transform"];
    view.hasTransform = true;
    if (transform.contains("translation") && IsFlatNumberArray(transform["translation"])) {
        const json& t = transform["translation"];
        for (size_t i = 0; i < 3 && i < t.size(); ++i)
            view.translation[i] = t[i].get<float>();
    }
    if (transform.contains("rotation") && transform["rotation"].is_object()) {
        const json& rotation = transform["rotation"];
        if (rotation.contains("axis") && IsFlatNumberArray(rotation["axis"])) {
            const json& axis = rotation["axis"];
            for (size_t i = 0; i < 3 && i < axis.size(); ++i)
                view.rotationAxis[i] = axis[i].get<float>();
        }
        if (rotation.contains("angleDegrees") && rotation["angleDegrees"].is_number())
            view.rotationAngleDegrees = rotation["angleDegrees"].get<float>();
    }
}

void ReadTags(const json& node, const char* key, std::vector<std::pair<std::string, std::string>>& out) {
    if (!node.contains(key) || !node[key].is_object())
        return;
    for (const auto& [name, value] : node[key].items())
        if (value.is_string())
            out.emplace_back(name, value.get<std::string>());
}

} // namespace

struct Document::Impl {
    json document;
    std::filesystem::path path;
    std::string sourceName;
};

Document::Document()
  : impl(std::make_unique<Impl>()) { }
Document::~Document() = default;

std::unique_ptr<Document> Document::Load(const std::filesystem::path& path, std::string& outError) {
    std::ifstream file(path);
    if (!file.is_open()) {
        outError = std::format("Failed to open {}", path.string());
        return nullptr;
    }
    std::string contents((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

    auto document = FromJson(contents, path.filename().string(), outError);
    if (document)
        document->impl->path = path;
    return document;
}

std::unique_ptr<Document> Document::FromJson(std::string_view json_text, std::string sourceName,
                                                  std::string& outError) {
    json parsed;
    try {
        parsed = json::parse(json_text);
    } catch (const std::exception& e) {
        outError = std::format("Failed to parse {}: {}", sourceName, e.what());
        return nullptr;
    }
    if (!parsed.is_object() || !parsed.contains("operation")) {
        outError = std::format("{}: graph has no 'operation'", sourceName);
        return nullptr;
    }

    std::unique_ptr<Document> document(new Document());
    document->impl->document = std::move(parsed);
    document->impl->sourceName = std::move(sourceName);
    return document;
}

const std::filesystem::path& Document::path() const { return impl->path; }
const std::string& Document::sourceName() const { return impl->sourceName; }
std::string Document::toJson() const { return impl->document.dump(2); }

std::vector<NodeView> Document::flatten() const {
    std::vector<NodeView> views;

    auto visit = [&](const json& node, const std::string& pointer, NodeSlot slot, const std::string& slotName,
                     int depth, auto& visitRef) -> void {
        if (!node.is_object())
            return;

        NodeView view;
        view.pointer = pointer;
        view.type = node.value("type", "");
        view.slot = slot;
        view.slotName = slotName;
        view.depth = depth;
        ReadParams(node, view.params);
        ReadTransform(node, view);
        ReadTags(node, "faceTags", view.faceTags);
        ReadTags(node, "edgeTags", view.edgeTags);
        views.push_back(std::move(view));

        if (node.contains("shape"))
            visitRef(node["shape"], pointer + "/shape", NodeSlot::Shape, "", depth + 1, visitRef);
        for (auto [key, arraySlot] : {std::pair{"shapes", NodeSlot::Shapes}, std::pair{"objects", NodeSlot::Objects},
                                      std::pair{"tools", NodeSlot::Tools}}) {
            if (!node.contains(key) || !node[key].is_array())
                continue;
            const json& array = node[key];
            for (size_t i = 0; i < array.size(); ++i)
                visitRef(array[i], std::format("{}/{}/{}", pointer, key, i), arraySlot, "", depth + 1, visitRef);
        }
    };

    visit(impl->document["operation"], "/operation", NodeSlot::Operation, "", 0, visit);

    if (impl->document.contains("library") && impl->document["library"].is_object()) {
        for (const auto& [name, entry] : impl->document["library"].items())
            visit(entry, "/library/" + name, NodeSlot::Library, name, 0, visit);
    }

    return views;
}

std::vector<std::string> Document::validate() const {
    // A parametric graph is checked as it resolves from its own defaults.
    const std::string text = impl->document.dump();
    if (GraphHasExpressions(text)) {
        ResolvedGraph resolved = ResolveGraph(text, impl->sourceName);
        if (!resolved.ok())
            return resolved.errors;
        return ValidateGraph(nlohmann::json::parse(resolved.json));
    }
    return ValidateGraph(impl->document);
}

EvalResult Document::evaluate(TessellationQuality quality) const {
    return EvaluateJson(toJson(), impl->sourceName, quality);
}

} // namespace csg
