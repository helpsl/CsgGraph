#include <CsgGraph/SceneAdapter.hpp>

#include <string>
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

    const EvalResult& evaluate(const std::filesystem::path& graph) {
        const std::filesystem::path file = (graph.is_relative() ? options.baseDirectory / graph : graph).lexically_normal();
        const std::string key = file.string();
        if (auto it = evaluated.find(key); it != evaluated.end())
            return it->second;
        ++summary.graphsEvaluated;
        return evaluated.emplace(key, EvaluateFile(file, options.quality)).first->second;
    }

    void visit(NodeHandle node) {
        if (const std::filesystem::path graph = adapter.graphPath(node); !graph.empty()) {
            ++summary.nodesWithGraphs;
            const EvalResult& result = evaluate(graph);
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
    Baker baker{adapter, options, {}, {}};
    baker.visit(adapter.root());
    return baker.summary;
}

} // namespace csg
