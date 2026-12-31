// csg_check: authored content must load, flatten and validate, and a scene's
// graphs must resolve. Nothing is evaluated (no OpenCASCADE work), so it runs
// in seconds over a whole repository.
//
// Usage: csg_check [--design <module.luau>] <path>...
//   a directory    every *.geom.json below it
//   a *.geom.json  that graph
//   any other file a scene (JSON): every ProceduralGeometry
//                  filePath, relative to the scene's folder, must exist and pass
//   --design       a graph that does not pass as written (it calls the design's
//                  functions, e.g. "=HW(ID)") is resolved through this design
//                  first and checked as resolved: a scene's reference with its
//                  entity's CsgArgs, a graph on its own with its parameters'
//                  defaults. Graphs that pass as written are checked as before.
//                  In a scene, an entity's own CsgDesign (its "module", relative
//                  to the scene's folder, with its "params") is the
//                  design for its subtree instead.
// Exits 1 if anything fails, listing each problem on stderr.

#include <CsgGraph/Design.hpp>
#include <CsgGraph/Document.hpp>

#include <nlohmann/json.hpp>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

int g_failures = 0;
std::vector<std::string>* g_sink = nullptr;   // while set, problems are collected, not reported
std::unique_ptr<csg::Design> g_design;
csg::Design* g_active = nullptr;   // the design graphs resolve through (a scene subtree's own, or --design's)

void fail(const fs::path& where, const std::string& what) {
    if (g_sink) {
        g_sink->push_back(where.string() + ": " + what);
        return;
    }
    std::fprintf(stderr, "%s: %s\n", where.string().c_str(), what.c_str());
    ++g_failures;
}

// Flattens and validates one graph; the serialised form must also read back to
// itself, which catches the schema table drifting from the content.
void checkDocument(const fs::path& graph, std::unique_ptr<csg::Document> document, std::string error) {
    if (!document) {
        fail(graph, "did not load: " + error);
        return;
    }
    if (document->flatten().empty())
        fail(graph, "no nodes");
    for (const auto& problem : document->validate())
        fail(graph, problem);

    const std::string written = document->toJson();
    auto reparsed = csg::Document::FromJson(written, "roundtrip", error);
    if (!reparsed)
        fail(graph, "written form did not load: " + error);
    else if (reparsed->toJson() != written)
        fail(graph, "written form changes when read back");
}

// As written; with --design, a graph that fails as written is checked resolved
// (args: its scene entity's CsgArgs, or none for its parameters' defaults).
void checkGraph(const fs::path& graph, const std::string& args = "{}") {
    std::vector<std::string> asWritten;
    g_sink = &asWritten;
    std::string error;
    checkDocument(graph, csg::Document::Load(graph, error), error);
    g_sink = nullptr;
    if (asWritten.empty())
        return;
    if (!g_active) {
        for (const auto& p : asWritten) {
            std::fprintf(stderr, "%s\n", p.c_str());
            ++g_failures;
        }
        return;
    }
    std::ifstream in(graph);
    std::stringstream text;
    text << in.rdbuf();
    const csg::ResolvedGraph r = g_active->resolveGraph(text.str(), graph.string(), args);
    for (const auto& e : r.errors)
        fail(graph, "resolved with " + args + ": " + e);
    if (!r.ok())
        return;
    error.clear();
    checkDocument(graph, csg::Document::FromJson(r.json, graph.string(), error), error);
}

int checkDirectory(const fs::path& root) {
    int examined = 0;
    for (const auto& entry : fs::recursive_directory_iterator(root)) {
        if (entry.is_regular_file() && entry.path().string().ends_with(".geom.json")) {
            checkGraph(entry.path());
            ++examined;
        }
    }
    if (examined == 0)
        fail(root, "no *.geom.json found");
    return examined;
}

int checkScene(const fs::path& scenePath) {
    std::ifstream file(scenePath);
    nlohmann::json scene = nlohmann::json::parse(file, nullptr, false);
    if (scene.is_discarded()) {
        fail(scenePath, "not JSON");
        return 0;
    }

    int referenced = 0;
    std::map<std::string, std::unique_ptr<csg::Design>> designs;   // a scene's own designs, by module
    std::function<void(const nlohmann::json&)> walk = [&](const nlohmann::json& node) {
        if (!node.is_object())
            return;
        csg::Design* outer = g_active;
        if (auto components = node.find("components"); components != node.end() && components->is_array()) {
            for (const auto& component : *components) {
                if (!component.is_object() || component.value("type", "") != "CsgDesign" || component.value("module", "").empty())
                    continue;
                const std::string module = component.value("module", "");
                auto& d = designs[module];
                if (!d) {
                    d = csg::Design::Create();
                    std::string error;
                    if (!d->loadModule((scenePath.parent_path() / module).string(), error)) {
                        fail(scenePath, "design '" + module + "' did not load: " + error);
                        d.reset();
                        continue;
                    }
                    // its parameters, as a host gives them (a design whose definitions read them
                    // resolves nothing without)
                    if (auto params = component.find("params"); params != component.end() && params->is_object()) {
                        d->setParams(params->dump(), error);
                        if (!error.empty()) {
                            fail(scenePath, "design '" + module + "': its params: " + error);
                            d.reset();
                            continue;
                        }
                    }
                }
                g_active = d.get();
            }
            for (const auto& component : *components) {
                if (!component.is_object() || component.value("type", "") != "ProceduralGeometry")
                    continue;
                ++referenced;
                const std::string relative = component.value("filePath", "");
                const fs::path graph = scenePath.parent_path() / relative;
                std::string args = "{}";
                for (const auto& other : *components)
                    if (other.is_object() && other.value("type", "") == "CsgArgs" && other.contains("args"))
                        args = other["args"].dump();
                if (relative.empty() || !fs::exists(graph))
                    fail(scenePath, "references missing graph '" + relative + "'");
                else
                    checkGraph(graph, args);
            }
        }
        if (auto children = node.find("children"); children != node.end() && children->is_array())
            for (const auto& child : *children)
                walk(child);
        g_active = outer;
    };
    walk(scene);

    if (referenced == 0)
        fail(scenePath, "no ProceduralGeometry components");
    return referenced;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: csg_check [--design module.luau] <directory | graph.geom.json | scene.json>...\n");
        return 2;
    }

    for (int i = 1; i < argc; ++i) {
        if (std::string(argv[i]) == "--design") {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "csg_check: --design needs a module\n");
                return 2;
            }
            g_design = csg::Design::Create();
            std::string error;
            if (!g_design->loadModule(argv[++i], error)) {
                std::fprintf(stderr, "csg_check: %s\n", error.c_str());
                return 1;
            }
            g_active = g_design.get();
            continue;
        }
        const fs::path path = argv[i];
        if (fs::is_directory(path)) {
            std::printf("%s: %d graph(s)\n", path.string().c_str(), checkDirectory(path));
        } else if (!fs::exists(path)) {
            fail(path, "not found");
        } else if (path.string().ends_with(".geom.json")) {
            checkGraph(path);
        } else {
            std::printf("%s: %d graph reference(s)\n", path.string().c_str(), checkScene(path));
        }
    }

    if (g_failures != 0) {
        std::fprintf(stderr, "csg_check: %d problem(s)\n", g_failures);
        return 1;
    }
    return 0;
}
