#pragma once

// Hooks a host's node tree up to the evaluator. A host implements SceneAdapter
// over whatever tree it has -- a scene-graph, an ECS hierarchy, a JSON document
// -- and BakeScene walks it, evaluates every graph a node references and hands
// each node its model. The library never sees the host's node or model types.

#include <CsgGraph/Evaluate.hpp>

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace csg {

// Identifies a node in the host's tree: a pointer, an entity id, an index --
// whatever the host can turn back into its own node. Opaque to the library.
using NodeHandle = std::uint64_t;

class SceneAdapter {
public:
    virtual ~SceneAdapter() = default;

    virtual NodeHandle root() = 0;
    virtual std::vector<NodeHandle> children(NodeHandle node) = 0;

    // The graph file this node references, or empty if it has none. A relative
    // path resolves against BakeOptions::baseDirectory.
    virtual std::filesystem::path graphPath(NodeHandle node) = 0;

    // Called once per referencing node whose graph evaluated. Convert the mesh
    // into the host's model type and attach it here. Nodes that reference the
    // same graph are handed the same EvalResult object, alive until BakeScene
    // returns, so a host can cache its conversion by the result's address.
    virtual void attachModel(NodeHandle node, const EvalResult& result) = 0;

    // The node's overrides of its graph's parameters (a JSON object, see
    // Design.hpp), used when BakeOptions::design is set. The default has none.
    virtual std::string graphArgs(NodeHandle node) {
        (void)node;
        return "{}";
    }

    // Every diagnostic for a node's graph, including warnings on graphs that did
    // evaluate. The default drops them.
    virtual void reportError(NodeHandle node, const std::string& message) {
        (void)node;
        (void)message;
    }
};

class Design;

struct BakeOptions {
    std::filesystem::path baseDirectory;
    TessellationQuality quality = TessellationQuality::Fine();
    // When set, each graph is resolved against this design (with the node's
    // graphArgs) before it is evaluated, and nodes whose resolved graphs are
    // alike share one evaluation. Unset, a parametric graph evaluates from its
    // own defaults.
    Design* design = nullptr;
};

struct BakeSummary {
    int nodesWithGraphs = 0;
    int graphsEvaluated = 0; // distinct graphs (files, or resolved graphs with a design); nodes sharing one share its evaluation
    int succeeded = 0;       // nodes that received a model
    int failed = 0;          // nodes whose graph produced no mesh
};

// Depth-first from adapter.root(). Evaluation failures go to reportError rather
// than being thrown; exceptions from the adapter itself propagate.
BakeSummary BakeScene(SceneAdapter& adapter, const BakeOptions& options = {});

} // namespace csg
