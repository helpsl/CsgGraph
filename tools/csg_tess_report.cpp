// csg_tess_report: how many triangles a scene's graphs tessellate to, and what
// the experimental tessellation options (TessellationQuality::unifyFaces,
// smallAngle) would change.
//
//   csg_tess_report <scene.json> [--small-angle rad] [--small-size units] [--only N] [--top N] [--angle rad] [--library i]
//
// Every graph in each CsgLibrary is evaluated at its design's deflection
// (the CsgDesign component in the same order as the library), once as now, once
// with the faces unified, once with the small-part angle, once with both; each
// count is weighted by how many parts use the graph (the times its hash appears
// in the scene, beside the library's own key). Read-only.

#include <CsgGraph/Evaluate.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

void Collect(const nlohmann::json& n, std::vector<const nlohmann::json*>& designs, std::vector<const nlohmann::json*>& libraries) {
    if (n.contains("components"))
        for (const auto& c : n["components"]) {
            const std::string type = c.value("type", "");
            if (type == "CsgDesign")
                designs.push_back(&c);
            else if (type == "CsgLibrary")
                libraries.push_back(&c);
        }
    for (const char* key : {"children", "entities"})
        if (n.contains(key) && n[key].is_array())
            for (const auto& ch : n[key])
                Collect(ch, designs, libraries);
}

size_t Count(const std::string& text, const std::string& what) {
    size_t n = 0;
    for (size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + what.size()))
        ++n;
    return n;
}

struct Variant {
    const char* name;
    bool unify;
    bool small;
};

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: csg_tess_report <scene.json> [--small-angle rad] [--small-size units] [--only N] [--top N] [--angle rad] [--library i]\n");
        return 2;
    }
    double smallAngle = 0.6, smallSize = 60, angleOverride = 0;
    long onlyLibrary = -1;
    size_t only = 0, top = 12;
    for (int i = 2; i + 1 < argc; i += 2) {
        const std::string a = argv[i];
        if (a == "--small-angle")
            smallAngle = std::atof(argv[i + 1]);
        else if (a == "--small-size")
            smallSize = std::atof(argv[i + 1]);
        else if (a == "--only")
            only = std::strtoul(argv[i + 1], nullptr, 10);
        else if (a == "--angle")
            angleOverride = std::atof(argv[i + 1]);
        else if (a == "--library")
            onlyLibrary = std::atol(argv[i + 1]);
        else if (a == "--top")
            top = std::strtoul(argv[i + 1], nullptr, 10);
    }
    std::ifstream in(argv[1]);
    std::stringstream buffer;
    buffer << in.rdbuf();
    const std::string text = buffer.str();
    const nlohmann::json scene = nlohmann::json::parse(text);
    std::vector<const nlohmann::json*> designs, libraries;
    Collect(scene, designs, libraries);

    const Variant variants[] = {{"now", false, false}, {"unify", true, false}, {"small", false, true}, {"both", true, true}};
    for (size_t l = 0; l < libraries.size(); ++l) {
        if (onlyLibrary >= 0 && long(l) != onlyLibrary)
            continue;
        csg::TessellationQuality base;
        if (l < designs.size() && designs[l]->contains("deflection")) {
            const auto& d = (*designs[l])["deflection"];
            base = {d[0].get<double>(), d[1].get<double>(), d.size() > 2 ? d[2].get<double>() : 0.0};
        }
        const auto& graphs = (*libraries[l])["graphs"];
        std::printf("== library %zu (%s): %zu graphs, deflection %g / %g rad, min %g; small parts: < %g units at %g rad\n", l,
                    l < designs.size() ? designs[l]->value("module", "?").c_str() : "?", graphs.size(), base.linearDeflection,
                    base.angularDeflection, base.minSize, smallSize, smallAngle);
        double total[4] = {}, faces[4] = {}, ms[4] = {};
        size_t parts = 0, evaluated = 0, failed = 0;
        struct Row {
            std::string name;
            size_t uses;
            double size;
            double tris[4];
        };
        std::vector<Row> rows;
        for (auto it = graphs.begin(); it != graphs.end(); ++it) {
            if (only && evaluated >= only)
                break;
            const std::string json = it.value().is_string() ? it.value().get<std::string>() : it.value().dump();
            const size_t uses = std::max<size_t>(1, Count(text, it.key()) - 1);
            Row row{it.key().substr(0, 12), uses, 0, {}};
            bool ok = true;
            for (int v = 0; v < 4; ++v) {
                csg::TessellationQuality q = base;
                q.unifyFaces = variants[v].unify;
                if (variants[v].small) {
                    if (angleOverride > 0)
                        q.angularDeflection = angleOverride;   // --angle: the "small" column is the whole library at this angle
                    else
                        q.smallAngle = smallAngle, q.smallSize = smallSize;
                }
                const auto t0 = std::chrono::steady_clock::now();
                const csg::EvalResult r = csg::EvaluateJson(json, row.name, q);
                ms[v] += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() * uses;
                if (!r.ok()) {
                    ok = false;
                    break;
                }
                if (v == 0) {
                    const double dx = r.boundsMax[0] - r.boundsMin[0], dy = r.boundsMax[1] - r.boundsMin[1],
                                 dz = r.boundsMax[2] - r.boundsMin[2];
                    row.size = std::sqrt(dx * dx + dy * dy + dz * dz);
                }
                row.tris[v] = double(r.triangleCount());
                total[v] += row.tris[v] * uses;
                faces[v] += double(r.mesh.faces.size()) * uses;
            }
            ++evaluated;
            if (!ok) {
                ++failed;
                continue;
            }
            parts += uses;
            rows.push_back(row);
        }
        std::printf("%zu graphs evaluated (%zu failed), %zu parts\n", evaluated, failed, parts);
        for (int v = 0; v < 4; ++v)
            std::printf("  %-6s %10.0f tris (%5.1f %%)  %8.0f faces  build %6.1f s\n", variants[v].name, total[v],
                        100.0 * total[v] / std::max(1.0, total[0]), faces[v], ms[v] / 1000);
        std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) { return a.tris[0] * a.uses > b.tris[0] * b.uses; });
        std::printf("  heaviest (tris x uses): graph, uses, size, now / unify / small / both\n");
        for (size_t i = 0; i < std::min(top, rows.size()); ++i)
            std::printf("    %s x%-3zu %8.1f  %7.0f / %7.0f / %7.0f / %7.0f\n", rows[i].name.c_str(), rows[i].uses, rows[i].size,
                        rows[i].tris[0], rows[i].tris[1], rows[i].tris[2], rows[i].tris[3]);
        // size distribution of parts (weighted), to choose small-size
        std::vector<std::pair<double, size_t>> sizes;
        for (const Row& r : rows)
            sizes.push_back({r.size, r.uses});
        std::sort(sizes.begin(), sizes.end());
        size_t acc = 0;
        const double wanted[] = {0.1, 0.25, 0.5, 0.75, 0.9};
        size_t next = 0;
        std::printf("  part size percentiles:");
        for (const auto& [s, u] : sizes) {
            acc += u;
            while (next < 5 && acc >= wanted[next] * parts)
                std::printf(" p%.0f=%.1f", wanted[next++] * 100, s);
        }
        std::printf("\n");
    }
    return 0;
}
