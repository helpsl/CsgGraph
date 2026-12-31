#include "GraphValidation.hpp"

#include <CsgGraph/Schema.hpp>

#include <algorithm>
#include <format>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace csg {

namespace {

// A profile: rows of [x, y] or [x, y, r], all the same width, r >= 0. For a
// Revolve, x is a radius and may not be negative.
void CheckProfile(const json& rows, bool revolve, const std::string& pointer, std::vector<std::string>& errors) {
    if (!rows.is_array())
        return; // reported as "must be an array"
    size_t width = 0;
    for (size_t i = 0; i < rows.size(); ++i) {
        const json& row = rows[i];
        const bool numeric = row.is_array() && (row.size() == 2 || row.size() == 3) &&
                             std::all_of(row.begin(), row.end(), [](const json& v) { return v.is_number(); });
        if (!numeric) {
            errors.push_back(std::format("{}/{}: expected [x, y] or [x, y, radius]", pointer, i));
            continue;
        }
        if (width == 0)
            width = row.size();
        else if (row.size() != width)
            errors.push_back(std::format("{}/{}: every row must have {} values", pointer, i, width));
        if (row.size() == 3 && row[2].get<double>() < 0)
            errors.push_back(std::format("{}/{}: corner radius may not be negative", pointer, i));
        if (revolve && row[0].get<double>() < 0)
            errors.push_back(std::format("{}/{}: a Revolve profile lies at x >= 0 (x is the radius)", pointer, i));
    }
}

// Reports keys of an object that are not in `allowed`.
void CheckKeys(const json& object, const std::vector<std::string>& allowed, const std::string& pointer,
               std::vector<std::string>& errors) {
    if (!object.is_object()) {
        errors.push_back(std::format("{}: expected an object", pointer));
        return;
    }
    for (const auto& [key, value] : object.items())
        if (std::find(allowed.begin(), allowed.end(), key) == allowed.end())
            errors.push_back(std::format("{}: unknown property '{}'", pointer, key));
}

// Formulas ("=WIDTH / 2") are for whatever writes a graph: said once each, and nothing else about them.
void CheckFormulas(const json& value, const std::string& pointer, std::vector<std::string>& errors) {
    if (value.is_string()) {
        if (value.get_ref<const std::string&>().starts_with('='))
            errors.push_back(std::format("{}: '{}' is a formula: a graph holds values, so work it out first", pointer,
                                         value.get_ref<const std::string&>()));
    } else if (value.is_structured()) {
        for (const auto& [key, child] : value.items())
            CheckFormulas(child, pointer + "/" + key, errors);
    }
}
} // namespace

const std::vector<std::string>& IntrinsicFaceTags(const std::string& type) {
    static const std::vector<std::string> none;
    const Operation* operation = FindOperation(type);
    return operation ? operation->faceTags : none;
}

const std::vector<std::string>& IntrinsicEdgeTags(const std::string& type) {
    static const std::vector<std::string> none;
    const Operation* operation = FindOperation(type);
    return operation ? operation->edgeTags : none;
}

std::vector<std::string> ValidateGraph(const json& document) {
    std::vector<std::string> errors;
    static const json kNoLibrary = json::object();
    const json& library = document.is_object() && document.contains("library") ? document["library"] : kNoLibrary;

    auto validateNode = [&](const json& node, const std::string& pointer, std::vector<std::string>& stack,
                            auto& validateRef) -> void {
        if (!node.is_object()) {
            errors.push_back(std::format("{}: expected an operation object", pointer));
            return;
        }

        const std::string type = node.value("type", "");
        const Operation* operation = FindOperation(type);
        if (!operation) {
            errors.push_back(std::format("{}: unknown operation type '{}'", pointer, type));
            return;
        }

        for (const Property& p : operation->properties)
            if (p.required && !node.contains(p.name))
                errors.push_back(std::format("{}: {} requires '{}'", pointer, type, p.name));

        // A misspelt or invented key would otherwise be ignored, and the graph
        // would evaluate to something other than what its author wrote.
        for (const auto& [key, value] : node.items()) {
            const bool common = std::any_of(CommonProperties().begin(), CommonProperties().end(),
                                            [&](const Property& p) { return p.name == key; });
            if (key != "type" && !common && !operation->property(key))
                errors.push_back(std::format("{}: '{}' is not a property of {}", pointer, key, type));
        }
        if (type == "Sweep" && node.contains("profile") == node.contains("radius"))
            errors.push_back(std::format("{}: Sweep needs either 'profile' or 'radius' (a circle), not both", pointer));
        if (type == "Fillet" || type == "Chamfer") {
            const bool selects = node.contains("targetEdges") || node.value("allEdges", false) ||
                                 node.contains("edgesOfFaces") || node.contains("edgesBetween") ||
                                 node.contains("edgesParallelTo");
            if (!selects)
                errors.push_back(std::format("{}: {} needs targetEdges or an edge selector "
                                             "(allEdges, edgesOfFaces, edgesBetween, edgesParallelTo)", pointer, type));
        }
        if (node.contains("profile"))
            CheckProfile(node["profile"], type == "Revolve", pointer + "/profile", errors);
        if (node.contains("transform")) {
            CheckKeys(node["transform"], {"translation", "rotation", "scale"}, pointer + "/transform", errors);
            if (node["transform"].is_object() && node["transform"].contains("scale") &&
                !(node["transform"]["scale"].is_number() && node["transform"]["scale"].get<double>() > 0.0))
                errors.push_back(std::format("{}/transform/scale: a uniform scale, a positive number", pointer));
            if (node["transform"].is_object() && node["transform"].contains("rotation"))
                CheckKeys(node["transform"]["rotation"], {"axis", "angleDegrees"}, pointer + "/transform/rotation",
                          errors);
        }
        if (node.contains("intersectionEdgeTags") && node["intersectionEdgeTags"].is_array())
            for (size_t i = 0; i < node["intersectionEdgeTags"].size(); ++i)
                CheckKeys(node["intersectionEdgeTags"][i], {"touchingFaceTag", "assignEdgeTag"},
                          std::format("{}/intersectionEdgeTags/{}", pointer, i), errors);
        if (node.contains("intersectionFaceTags") && node["intersectionFaceTags"].is_array())
            for (size_t i = 0; i < node["intersectionFaceTags"].size(); ++i)
                CheckKeys(node["intersectionFaceTags"][i], {"sourceFaceTag", "assignFaceTag"},
                          std::format("{}/intersectionFaceTags/{}", pointer, i), errors);

        for (const Property& p : operation->properties) {
            auto value = node.find(p.name);
            if (value == node.end())
                continue;
            switch (p.kind) {
            case PropertyKind::Numbers:
            case PropertyKind::Rows:
            case PropertyKind::Texts:
            case PropertyKind::Shapes:
                if (!value->is_array())
                    errors.push_back(std::format("{}: '{}' must be an array", pointer, p.name));
                else if (value->size() < size_t(p.minCount))
                    errors.push_back(std::format("{}: '{}' needs at least {} entries, has {}", pointer, p.name, p.minCount,
                                                 value->size()));
                else if (p.maxCount > 0 && value->size() > size_t(p.maxCount))
                    errors.push_back(std::format("{}: '{}' takes at most {} entries, has {}", pointer, p.name, p.maxCount,
                                                 value->size()));
                break;
            case PropertyKind::Text:
                if (!p.choices.empty() &&
                    (!value->is_string() ||
                     std::find(p.choices.begin(), p.choices.end(), value->get<std::string>()) == p.choices.end())) {
                    std::string choices;
                    for (const std::string& c : p.choices)
                        choices += (choices.empty() ? "" : ", ") + c;
                    errors.push_back(std::format("{}: '{}' is one of: {}", pointer, p.name, choices));
                }
                break;
            case PropertyKind::Number:
            case PropertyKind::Integer:
                if (!value->is_number())
                    errors.push_back(std::format("{}: '{}' must be a number", pointer, p.name));
                break;
            case PropertyKind::Bool:
                if (!value->is_boolean())
                    errors.push_back(std::format("{}: '{}' must be true or false", pointer, p.name));
                break;
            default:
                break;
            }
        }

        // Intrinsic tag names are restricted per primitive; custom names are
        // allowed too, so only names that collide with another primitive's
        // intrinsic set are worth reporting.
        auto checkTags = [&](const char* block, const std::vector<std::string>& legal) {
            if (legal.empty() || !node.contains(block) || !node[block].is_object())
                return;
            for (const auto& [name, value] : node[block].items()) {
                if (name == "Generated")
                    continue;
                const bool isIntrinsicHere =
                    std::find(legal.begin(), legal.end(), name) != legal.end();
                if (isIntrinsicHere)
                    continue;
                bool intrinsicElsewhere = false;
                for (const Operation& other : Operations()) {
                    if (other.name == type)
                        continue;
                    const auto& tags = (std::string(block) == "faceTags") ? other.faceTags : other.edgeTags;
                    if (std::find(tags.begin(), tags.end(), name) != tags.end()) {
                        intrinsicElsewhere = true;
                        break;
                    }
                }
                if (intrinsicElsewhere)
                    errors.push_back(std::format("{}: '{}' is not a {} of {}", pointer, name, block, type));
            }
        };
        checkTags("faceTags", operation->faceTags);
        checkTags("edgeTags", operation->edgeTags);

        if (type == "Instance") {
            const std::string ref = node.value("ref", "");
            if (ref.empty()) {
                errors.push_back(std::format("{}: Instance requires a non-empty 'ref'", pointer));
            } else if (!library.contains(ref)) {
                errors.push_back(std::format("{}: library has no entry '{}'", pointer, ref));
            } else if (std::find(stack.begin(), stack.end(), ref) != stack.end()) {
                std::string chain;
                for (const auto& active : stack)
                    chain += active + " -> ";
                errors.push_back(std::format("{}: circular library reference: {}{}", pointer, chain, ref));
            } else {
                stack.push_back(ref);
                validateRef(library[ref], "/library/" + ref, stack, validateRef);
                stack.pop_back();
            }
        }

        // Profiles are sections of a Loft and nothing else; a Loft takes only profiles.
        auto placeChild = [&](const json& child, const std::string& at) {
            const bool isProfile = child.is_object() && child.value("type", "") == "Profile";
            if (type == "Loft" && !isProfile)
                errors.push_back(std::format("{}: a Loft's shapes must be Profile sections", at));
            else if (type != "Loft" && isProfile)
                errors.push_back(std::format("{}: a Profile can only be a section of a Loft", at));
            validateRef(child, at, stack, validateRef);
        };
        if (node.contains("shape"))
            placeChild(node["shape"], pointer + "/shape");
        for (const char* key : {"shapes", "objects", "tools"}) {
            if (!node.contains(key) || !node[key].is_array())
                continue;
            for (size_t i = 0; i < node[key].size(); ++i)
                placeChild(node[key][i], std::format("{}/{}/{}", pointer, key, i));
        }
    };

    if (!document.is_object() || !document.contains("operation")) {
        errors.emplace_back("graph has no 'operation'");
        return errors;
    }
    for (const auto& [key, value] : document.items())
        if (key != "library" && key != "operation" && key != "deflection")
            errors.push_back(std::format("graph: unknown top-level property '{}'", key));
    // the graph's own tessellation (a host builds it at this, not at its own)
    if (document.contains("deflection")) {
        const json& d = document["deflection"];
        bool ok = d.is_array() && (d.size() == 2 || d.size() == 3);
        if (ok)
            for (const json& v : d)
                ok = ok && v.is_number() && v.get<double>() >= 0.0;
        if (!ok || d[0].get<double>() <= 0.0 || d[1].get<double>() <= 0.0)
            errors.emplace_back("/deflection: [linear, angular, shortest edge?], positive numbers");
    }

    CheckFormulas(document, "", errors);
    if (!errors.empty())
        return errors;

    std::vector<std::string> stack;
    if (document["operation"].is_object() && document["operation"].value("type", "") == "Profile")
        errors.emplace_back("/operation: a Profile can only be a section of a Loft");
    validateNode(document["operation"], "/operation", stack, validateNode);
    return errors;
}

} // namespace csg
