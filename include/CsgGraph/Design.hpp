#pragma once

// Parametric graphs. A graph file may carry a "parameters" block (a default
// per name) and write any value as an expression string, "=CONSOLE_SCALE * 12",
// in Luau. A design module (a .luau file returning a table of definitions)
// derives values from the design's literal parameters, and gives poses for the
// scene and their inverses for dragging.
//
// Resolving replaces every expression with its value and returns a plain
// literal graph, which is what the parser, the bake and the mesh caches see:
// nothing downstream knows about expressions. Its sha256 (over a canonical
// form, see CanonicalJson) identifies the mesh it evaluates to.
//
// Like the rest of the public headers this names no Luau or nlohmann type, and
// it needs no OpenCASCADE: JSON goes in and out as text.

#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace csg {

struct ResolvedGraph {
    std::string json;                    // the literal graph (schema v1)
    std::string sha256;                  // of CanonicalJson(json)
    std::vector<std::string> designReads; // design values the expressions read (sorted)
    std::vector<std::string> errors;

    bool ok() const { return errors.empty(); }
};

// Whether a graph needs resolving at all: a "parameters" block, an Instance
// with "args", or any "=" string. A literal graph resolves to itself.
bool GraphHasExpressions(std::string_view graphJson);

// Resolves a graph on its own: names come from Instance args and the graph's
// "parameters" defaults only.
ResolvedGraph ResolveGraph(std::string_view graphJson, std::string_view sourceName,
                           std::string_view argsJson = "{}");

// Sorted keys, no whitespace, numbers in their shortest round-trip form with
// integral values written as integers (so 14 and 14.0 hash alike).
std::string CanonicalJson(std::string_view json);
std::string Sha256Hex(std::string_view bytes);

// One Luau state: not thread-safe. Use one Design per thread, or serialise calls.
class Design {
public:
    ~Design();
    Design(const Design&) = delete;
    Design& operator=(const Design&) = delete;

    // A design with no module: only literal parameters.
    static std::unique_ptr<Design> Create();

    // Loads (or reloads) the module. On failure the previous module is kept.
    // A module may require("other") another module (relative to its own
    // folder; ".luau" added when the name has none): run once per load in its
    // own environment, its value returned to every require of it. Loading
    // again reads the required modules again too.
    bool loadModule(const std::filesystem::path& path, std::string& outError);
    bool loadModuleSource(std::string_view source, std::string_view chunkName, std::string& outError);
    // The files the loaded module was read from: its own, then each it required
    // (a host watches them all).
    const std::vector<std::filesystem::path>& moduleFiles() const;

    // Merges a JSON object of literal parameters (no "=" strings; null removes
    // one). Returns the names whose value changed; nothing changes on error.
    std::vector<std::string> setParams(std::string_view patchJson, std::string& outError);
    std::string paramsJson() const;

    // The parameters plus every value the module defines, evaluated, as a JSON
    // object (definitions that return a function are left out). Errors are
    // reported per name, under "__errors".
    std::string valuesJson();
    // One value (a parameter or a definition) as JSON, or empty with outError.
    std::string value(std::string_view name, std::string& outError);

    // One expression ("NOSE_OUTER(4344)", no leading "=") against the design,
    // as JSON, or empty with outError.
    std::string evaluate(std::string_view expression, std::string& outError);

    // Names the module defines (derived values), poses and inverses.
    std::vector<std::string> definitions() const;
    std::vector<std::string> poses() const;
    // Parameters that hide a definition of the same name (the parameter wins,
    // so the definition never runs): usually a mistake.
    std::vector<std::string> shadowed() const;

    // D.poses[name](v, index) as JSON, or empty with outError.
    std::string pose(std::string_view name, int index, std::string& outError);
    // D.inverses[name](v, poseJson, index): the parameter patch that reproduces
    // the pose, as a JSON object, or empty with outError.
    std::string inverse(std::string_view name, std::string_view poseJson, int index, std::string& outError);

    // Design values that depend on any of `names` (transitively, including the
    // names themselves), as far as the values evaluated so far show.
    std::vector<std::string> dependents(const std::vector<std::string>& names) const;

    // Resolves a graph against the design. Names resolve as Instance args, then
    // `argsJson` (per-entity overrides), then design values, then the graph's
    // own "parameters" defaults.
    ResolvedGraph resolveGraph(std::string_view graphJson, std::string_view sourceName,
                               std::string_view argsJson = "{}");

    // Instruction budget for any one call into Luau (a non-converging solver
    // fails instead of hanging). Counted in interrupt checks; 0 = unlimited.
    void setBudget(long long interrupts);

private:
    Design();
    struct Impl;
    friend struct DesignResolver;
    std::unique_ptr<Impl> impl;
};

} // namespace csg
