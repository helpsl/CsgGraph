// csg_check: authored content must load, flatten and validate, and a scene's
// graphs must resolve. Nothing is evaluated (no OpenCASCADE work), so it runs
// in seconds over a whole repository.
//
// Usage: csg_check <path>...
//   a directory    every *.geom.json below it
//   a *.geom.json  that graph
//   any other file a scene (JSON): every ProceduralGeometry
//                  filePath, relative to the scene's folder, must exist and pass
// Exits 1 if anything fails, listing each problem on stderr.

#include <CsgGraph/Document.hpp>

#include <nlohmann/json.hpp>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

int g_failures = 0;
void fail(const fs::path& where, const std::string& what) {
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

void checkGraph(const fs::path& graph) {
    std::string error;
    checkDocument(graph, csg::Document::Load(graph, error), error);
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
    std::function<void(const nlohmann::json&)> walk = [&](const nlohmann::json& node) {
        if (!node.is_object())
            return;
        if (auto components = node.find("components"); components != node.end() && components->is_array()) {
            for (const auto& component : *components) {
                if (!component.is_object() || component.value("type", "") != "ProceduralGeometry")
                    continue;
                ++referenced;
                const std::string relative = component.value("filePath", "");
                const fs::path graph = scenePath.parent_path() / relative;
                if (relative.empty() || !fs::exists(graph))
                    fail(scenePath, "references missing graph '" + relative + "'");
                else
                    checkGraph(graph);
            }
        }
        if (auto children = node.find("children"); children != node.end() && children->is_array())
            for (const auto& child : *children)
                walk(child);
    };
    walk(scene);

    if (referenced == 0)
        fail(scenePath, "no ProceduralGeometry components");
    return referenced;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: csg_check <directory | graph.geom.json | scene.json>...\n");
        return 2;
    }

    for (int i = 1; i < argc; ++i) {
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
