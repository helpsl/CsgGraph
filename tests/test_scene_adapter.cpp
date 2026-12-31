// BakeScene against a minimal host tree. Doubles as the reference for what an
// integration has to implement: four short methods over the host's own nodes.

#include "TestHarness.hpp"

#include <CsgGraph/Design.hpp>
#include <CsgGraph/SceneAdapter.hpp>

#include <filesystem>
#include <fstream>
#include <map>
#include <string>
#include <vector>

namespace {

// The host's tree and model types, which the library never sees.
struct HostModel {
  size_t triangles = 0;
};

struct HostNode {
  std::string name;
  std::string graph;
  std::vector<HostNode> children;
  std::string args = "{}"; // overrides of the graph's parameters
};

class HostAdapter final : public csg::SceneAdapter {
public:
  explicit HostAdapter(HostNode& root)
    : m_root(root) { }

  csg::NodeHandle root() override { return handle(m_root); }

  std::vector<csg::NodeHandle> children(csg::NodeHandle node) override {
    std::vector<csg::NodeHandle> out;
    for (HostNode& child : get(node).children)
      out.push_back(handle(child));
    return out;
  }

  std::filesystem::path graphPath(csg::NodeHandle node) override { return get(node).graph; }
  std::string graphArgs(csg::NodeHandle node) override { return get(node).args; }

  void attachModel(csg::NodeHandle node, const csg::EvalResult& result) override {
    models.push_back({result.mesh.triangleCount()});
    attached.push_back(get(node).name);
  }

  void reportError(csg::NodeHandle node, const std::string& message) override {
    errors[get(node).name].push_back(message);
  }

  std::vector<HostModel> models;
  std::vector<std::string> attached;
  std::map<std::string, std::vector<std::string>> errors;

private:
  static csg::NodeHandle handle(HostNode& node) { return reinterpret_cast<csg::NodeHandle>(&node); }
  static HostNode& get(csg::NodeHandle node) { return *reinterpret_cast<HostNode*>(node); }

  HostNode& m_root;
};

void testBakeScene(const std::filesystem::path& tempDir) {
  const std::filesystem::path dir = tempDir / "csggraph_bake_scene";
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "box.geom.json") << R"({"operation": {"type": "MakeBox", "dx": 1, "dy": 2, "dz": 3}})";
  std::ofstream(dir / "invalid.geom.json") << R"({"operation": {"type": "MakeBox", "dx": 1}})";

  HostNode root{"root", "", {}};
  root.children.push_back({"a", "box.geom.json", {}});
  root.children.push_back({"group", "", {}});
  root.children[1].children.push_back({"b", "box.geom.json", {}}); // shares a's graph
  root.children[1].children.push_back({"invalid", "invalid.geom.json", {}});
  root.children.push_back({"missing", "missing.geom.json", {}});

  HostAdapter adapter(root);
  csg::BakeOptions options;
  options.baseDirectory = dir;
  options.quality = csg::TessellationQuality::Preview();
  const csg::BakeSummary summary = csg::BakeScene(adapter, options);

  CHECK(summary.nodesWithGraphs == 4);
  CHECK(summary.graphsEvaluated == 3); // box once, despite two references
  CHECK(summary.succeeded == 2);
  CHECK(summary.failed == 2);

  // Depth-first, in child order.
  CHECK((adapter.attached == std::vector<std::string>{"a", "b"}));
  CHECK(adapter.models.size() == 2);
  for (const HostModel& model : adapter.models)
    CHECK(model.triangles == 12);

  CHECK(adapter.errors.size() == 2);
  CHECK(adapter.errors.contains("invalid") && !adapter.errors["invalid"].empty());
  CHECK(adapter.errors.contains("missing") && !adapter.errors["missing"].empty());

  std::filesystem::remove_all(dir, ec);
}

} // namespace

// With a design, graphs resolve against it and the node's args: nodes whose
// resolved graphs are alike share one evaluation, whatever file they name.
void testBakeWithDesign(const std::filesystem::path& tempDir) {
  const std::filesystem::path dir = tempDir / "csggraph_bake_design";
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  std::filesystem::create_directories(dir);
  std::ofstream(dir / "slab.geom.json")
      << R"({"parameters": {"W": 1}, "operation": {"type": "MakeBox", "dx": "=W", "dy": "=DEPTH", "dz": 1}})";
  std::ofstream(dir / "slab_copy.geom.json")
      << R"({"parameters": {"W": 1}, "operation": {"type": "MakeBox", "dx": "=W", "dy": "=DEPTH", "dz": 1}})";

  HostNode root{"root", "", {}};
  root.children.push_back({"a", "slab.geom.json", {}});
  root.children.push_back({"b", "slab.geom.json", {}, R"({"W": 4})"});
  root.children.push_back({"c", "slab_copy.geom.json", {}}); // the same graph as a's once resolved
  root.children.push_back({"d", "slab.geom.json", {}, R"({"W": "=1"})"}); // args are literal values

  auto design = csg::Design::Create();
  std::string error;
  CHECK(design->loadModuleSource("local D = {} function D.DEPTH(v) return v.HALF * 2 end return D", "d.luau", error));
  design->setParams(R"({"HALF": 1.5})", error);

  HostAdapter adapter(root);
  csg::BakeOptions options;
  options.baseDirectory = dir;
  options.quality = csg::TessellationQuality::Preview();
  options.design = design.get();
  const csg::BakeSummary summary = csg::BakeScene(adapter, options);
  CHECK(summary.nodesWithGraphs == 4);
  CHECK(summary.graphsEvaluated == 2); // a and c share, b differs; d does not resolve, so is not evaluated
  CHECK(summary.succeeded == 3);
  CHECK(summary.failed == 1);
  CHECK(adapter.errors.count("d") == 1);
  CHECK(adapter.attached == std::vector<std::string>({"a", "b", "c"}));
  std::filesystem::remove_all(dir, ec);
}

int main() {
  testBakeScene(std::filesystem::temp_directory_path());
  testBakeWithDesign(std::filesystem::temp_directory_path());
  return Finish("CsgGraphSceneAdapterTest");
}
