#include <CsgGraph/Design.hpp>
#include <CsgGraph/SceneAdapter.hpp>

#include <format>
#include <fstream>
#include <sstream>
#include <unordered_map>

namespace csg {

namespace {

struct Baker {
    SceneAdapter& adapter;
    const BakeOptions& options;
    BakeSummary summary;
    // Keyed by normalized path: scenes routinely reference one graph from many
    // nodes, and a fine evaluation is far too slow to repeat for each.
    std::unordered_map<std::string, EvalResult> evaluated;

    std::unordered_map<std::string, std::string> texts; // graph file -> its text (with a design)

    const EvalResult& evaluate(NodeHandle node, const std::filesystem::path& graph) {
        std::filesystem::path file = (graph.is_relative() ? options.baseDirectory / graph : graph).lexically_normal();
        if (!options.design) {
            const std::string key = file.string();
            if (auto it = evaluated.find(key); it != evaluated.end())
                return it->second;
            ++summary.graphsEvaluated;
            return evaluated.emplace(key, EvaluateFile(file, options.quality)).first->second;
        }

        auto text = texts.find(file.string());
        if (text == texts.end()) {
            std::ifstream in(file, std::ios::binary);
            std::stringstream s;
            if (in)
                s << in.rdbuf();
            text = texts.emplace(file.string(), s.str()).first;
        }
        const std::string name = file.filename().string();
        if (text->second.empty()) {
            EvalResult failed;
            failed.errors.push_back(std::format("Failed to open graph file: {}", file.string()));
            return evaluated.emplace("missing:" + file.string(), std::move(failed)).first->second;
        }
        ResolvedGraph resolved = options.design->resolveGraph(text->second, name, adapter.graphArgs(node));
        if (!resolved.ok()) {
            EvalResult failed;
            failed.errors = std::move(resolved.errors);
            return evaluated.insert_or_assign("unresolved:" + file.string(), std::move(failed)).first->second;
        }
        if (auto it = evaluated.find(resolved.sha256); it != evaluated.end())
            return it->second;
        ++summary.graphsEvaluated;
        return evaluated.emplace(resolved.sha256, EvaluateJson(resolved.json, name, options.quality)).first->second;
    }

    void visit(NodeHandle node) {
        if (const std::filesystem::path graph = adapter.graphPath(node); !graph.empty()) {
            ++summary.nodesWithGraphs;
            const EvalResult& result = evaluate(node, graph);
            for (const auto& error : result.errors)
                adapter.reportError(node, error);
            if (result.ok()) {
                adapter.attachModel(node, result);
                ++summary.succeeded;
            } else {
                ++summary.failed;
            }
        }
        for (NodeHandle child : adapter.children(node))
            visit(child);
    }
};

} // namespace

BakeSummary BakeScene(SceneAdapter& adapter, const BakeOptions& options) {
    Baker baker{adapter, options, {}, {}, {}};
    baker.visit(adapter.root());
    return baker.summary;
}

} // namespace csg
