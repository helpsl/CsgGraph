// Guards the parametric layer (Design.hpp): expressions resolve to literal
// graphs, Instance args expand into their own library entries, the design
// memoises and invalidates by dependency, and the py library keeps Python's
// semantics where the layout port relies on them.

#include "TestHarness.hpp"

#include <CsgGraph/Design.hpp>
#include <CsgGraph/Evaluate.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <cmath>
#include <string>
#include <vector>

using json = nlohmann::json;

namespace {

bool Contains(const std::vector<std::string>& v, const std::string& s) {
  return std::find(v.begin(), v.end(), s) != v.end();
}

// Evaluates one expression in a graph with no design and returns the result.
json Eval(const std::string& expression) {
  const json graph = {{"parameters", json::object()},
                      {"operation", {{"type", "MakeSphere"}, {"radius", "=" + expression}}}};
  const csg::ResolvedGraph r = csg::ResolveGraph(graph.dump(), "eval");
  for (const auto& e : r.errors)
    std::fprintf(stderr, "  %s\n", e.c_str());
  return r.ok() ? json::parse(r.json)["operation"]["radius"] : json();
}

void testSha256() {
  CHECK(csg::Sha256Hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  CHECK(csg::Sha256Hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(csg::CanonicalJson(R"({"b": 14.0, "a": [1, 2.5]})") == R"({"a":[1,2.5],"b":14})");
}

void testPyLibrary() {
  CHECK(Eval("py.round(0.5)") == 0);
  CHECK(Eval("py.round(1.5)") == 2);
  CHECK(Eval("py.round(2.5)") == 2);
  CHECK(Eval("py.round(2.675, 2)") == 2.67); // 2.675 is 2.67499999... in binary
  CHECK(Eval("py.round(0.125, 2)") == 0.12); // an exact tie: to even
  CHECK(Eval("py.round(0.375, 2)") == 0.38);
  // Python 3.12's sum() is compensated: ten 0.1s make exactly 1.
  CHECK(Eval("py.sum({0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1})") == 1);
  CHECK(Eval("py.mod(-1, 360)") == 359);
  CHECK(Eval("py.mod(5.5, -2)") == -0.5);
  CHECK(Eval("py.floordiv(-7, 2)") == -4);
  CHECK(Eval("py.hypot(3, 4)") == 5);
  CHECK(Eval("py.dist({1, 1, 1}, {1, 4, 5})") == 5);
  CHECK(Eval("py.degrees(math.pi)") == 180);
}

void testExpressions() {
  const char* graph = R"({
    "parameters": {"W": 10, "P": [1, 2, 3]},
    "operation": {"type": "MakeBox", "dx": "=W * 2", "dy": "=W / 4", "dz": 3,
                  "transform": {"translation": ["=P[1]", 0, "=P[3] + W"]}}
  })";
  const csg::ResolvedGraph r = csg::ResolveGraph(graph, "box");
  CHECK(r.ok());
  const json out = json::parse(r.json);
  CHECK(!out.contains("parameters"));
  CHECK(out["operation"]["dx"].is_number_integer() && out["operation"]["dx"] == 20);
  CHECK(out["operation"]["dy"] == 2.5);
  CHECK(out["operation"]["transform"]["translation"] == json({1, 0, 13}));

  // Entity args override the defaults; a whole array may be one expression.
  const csg::ResolvedGraph a = csg::ResolveGraph(
      R"({"parameters": {"W": 1}, "operation": {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1,
          "transform": {"translation": "={W, W, 0}"}}})",
      "box", R"({"W": 7})");
  CHECK(a.ok() && json::parse(a.json)["operation"]["transform"]["translation"] == json({7, 7, 0}));

  // Errors name the file, the pointer and the expression.
  const csg::ResolvedGraph bad = csg::ResolveGraph(R"({"operation": {"type": "MakeSphere", "radius": "=NOPE"}})", "bad");
  CHECK(!bad.ok() && bad.errors[0].find("bad/operation/radius") != std::string::npos);
  CHECK(bad.errors[0].find("NOPE") != std::string::npos);

  // A parametric graph evaluates on its own.
  const csg::EvalResult mesh = csg::EvaluateJson(graph, "box.geom.json", csg::TessellationQuality::Preview());
  CHECK(mesh.ok());
  CHECK(std::fabs((mesh.boundsMax[0] - mesh.boundsMin[0]) - 20.0f) < 1e-3f);
}

void testInstanceArgs() {
  const char* graph = R"({
    "library": {"pin": {"type": "MakeCylinder", "radius": "=R", "height": "=H"},
                "plain": {"type": "MakeSphere", "radius": 1}},
    "parameters": {"H": 5},
    "operation": {"type": "Fuse", "shapes": [
      {"type": "Instance", "ref": "pin", "args": {"R": 2}},
      {"type": "Instance", "ref": "pin", "args": {"R": "=H - 2"}},
      {"type": "Instance", "ref": "pin", "args": {"R": 2}, "transform": {"translation": [10, 0, 0]}},
      {"type": "Instance", "ref": "plain"}
    ]}
  })";
  const csg::ResolvedGraph r = csg::ResolveGraph(graph, "pins");
  CHECK(r.ok());
  const json out = json::parse(r.json);
  const json& shapes = out["operation"]["shapes"];
  CHECK(shapes[0]["ref"] == shapes[2]["ref"]);
  CHECK(shapes[0]["ref"] != shapes[1]["ref"]);
  CHECK(!shapes[0].contains("args"));
  CHECK(shapes[3]["ref"] == "plain");
  CHECK(out["library"].size() == 3); // two pins and the plain sphere; no args-free pin
  CHECK(out["library"][shapes[1]["ref"].get<std::string>()]["radius"] == 3);
  CHECK(out["library"][shapes[0]["ref"].get<std::string>()]["height"] == 5);
  CHECK(csg::EvaluateJson(graph, "pins.geom.json", csg::TessellationQuality::Preview()).ok());
}

void testDesign() {
  auto d = csg::Design::Create();
  std::string error;
  CHECK(d->loadModuleSource(R"(
    local D = {}
    function D.A(v) return v.X * 2 end
    function D.B(v) return v.A + 1 end
    function D.C(v) return v.Y end
    function D.Point(v) return {v.X, v.B, 0} end
    D.Constant = 42
    function D.Curve(v) local k = v.X; return function(h) return k * h end end
    function D.AtTen(v) return v.Curve(10) end
    D.poses = {}
    function D.poses.Thing(v, i) return {translation = {v.B, 0, i}} end
    D.inverses = {}
    function D.inverses.Thing(v, pose, i) return {X = (pose.translation[1] - 1) / 2} end
    return D
  )", "test.luau", error));
  CHECK(error.empty());
  CHECK(d->setParams(R"({"X": 1, "Y": 5})", error).size() == 2);
  CHECK(d->value("B", error) == "3");
  CHECK(d->value("Point", error) == "[1,3,0]");
  CHECK(d->value("Constant", error) == "42");
  CHECK(d->value("C", error) == "5");

  const auto deps = d->dependents({"X"});
  CHECK(Contains(deps, "A") && Contains(deps, "B") && Contains(deps, "Point") && !Contains(deps, "C"));

  CHECK(d->setParams(R"({"X": 1})", error).empty()); // unchanged
  const auto changed = d->setParams(R"({"X": 2})", error);
  CHECK(changed.size() == 1 && changed[0] == "X");
  CHECK(d->value("B", error) == "5");

  CHECK(json::parse(d->pose("Thing", 3, error)) == json::parse(R"({"translation": [5, 0, 3]})"));
  CHECK(Contains(d->dependents({"X"}), "@pose:Thing"));
  const std::string patch = d->inverse("Thing", R"({"translation": [9, 0, 0]})", 0, error);
  CHECK(json::parse(patch) == json::parse(R"({"X": 4})"));

  // Graph names: entity args, then the design, then the graph's defaults.
  const char* graph = R"({"parameters": {"B": 100, "Z": 7},
    "operation": {"type": "MakeBox", "dx": "=B", "dy": "=Z", "dz": "=Y"}})";
  csg::ResolvedGraph r = d->resolveGraph(graph, "g");
  CHECK(r.ok());
  CHECK(json::parse(r.json)["operation"]["dx"] == 5);
  CHECK(json::parse(r.json)["operation"]["dy"] == 7);
  CHECK(r.designReads == std::vector<std::string>({"B", "Y"}));
  r = d->resolveGraph(graph, "g", R"({"Y": 9})");
  CHECK(json::parse(r.json)["operation"]["dz"] == 9);

  const json values = json::parse(d->valuesJson());
  CHECK(values["A"] == 4);
  CHECK(values["AtTen"] == 20 && !values.contains("Curve") && !values.contains("__errors"));

  CHECK(d->shadowed().empty());
  d->setParams(R"({"A": 1})", error);
  CHECK(d->shadowed() == std::vector<std::string>({"A"}));
  CHECK(d->value("B", error) == "2");
  d->setParams(R"({"A": null})", error);
  CHECK(d->value("B", error) == "5");

  // A failed reload keeps the previous module.
  CHECK(!d->loadModuleSource("return 1 +", "broken.luau", error));
  CHECK(d->value("B", error) == "5");
}

// require: a module loads another beside it, once per load; a reload reads it again
void testDesignRequire() {
  const auto dir = std::filesystem::temp_directory_path() / "csg_design_require";
  std::filesystem::create_directories(dir / "lib");
  auto write = [&](const std::filesystem::path& p, const std::string& text) { std::ofstream(p) << text; };
  write(dir / "lib" / "hw.luau", "local n = require('../count') n.k += 1 return { SIZE = 10 + n.k }");
  write(dir / "count.luau", "return { k = 0 }");
  write(dir / "main.luau", "local hw = require('lib/hw') local again = require('lib/hw.luau') local D = {} "
                           "function D.S(v) return hw.SIZE * (again == hw and 1 or 100) end return D");
  auto d = csg::Design::Create();
  std::string error;
  CHECK(d->loadModule(dir / "main.luau", error));
  CHECK(d->value("S", error) == "11");
  CHECK(d->moduleFiles().size() == 3);
  write(dir / "lib" / "hw.luau", "return { SIZE = 20 }");
  CHECK(d->loadModule(dir / "main.luau", error));
  CHECK(d->value("S", error) == "20");
  write(dir / "lib" / "hw.luau", "return require('../main')");
  write(dir / "main.luau", "local hw = require('lib/hw') return {}");
  CHECK(!d->loadModule(dir / "main.luau", error) && error.find("cycle") != std::string::npos);
  error.clear();
  CHECK(!d->loadModuleSource("require('nowhere/at_all')", "x.luau", error) && error.find("cannot open") != std::string::npos);
  std::filesystem::remove_all(dir);
}

void testDesignFailures() {
  auto d = csg::Design::Create();
  std::string error;
  d->setBudget(100000);
  CHECK(d->loadModuleSource(R"(
    local D = {}
    function D.Loop(v) local i = 0; while true do i += 1 end end
    function D.P(v) return v.Q end
    function D.Q(v) return v.P end
    function D.Write(v) v.X = 1; return 0 end
    function D.Global(v) math.sin = nil; return 0 end
    function D.Mutate(v) local t = v.T; t[1] = 5; return 0 end
    function D.T(v) return {1, 2} end
    return D
  )", "fail.luau", error));
  error.clear();
  CHECK(d->value("Loop", error).empty() && error.find("budget") != std::string::npos);
  error.clear();
  CHECK(d->value("P", error).empty() && error.find("depends on itself") != std::string::npos);
  CHECK(d->value("Write", error).empty());
  CHECK(d->value("Global", error).empty());
  CHECK(d->value("Mutate", error).empty()); // values are frozen
  error.clear();
  CHECK(d->setParams(R"({"X": {"a": 1}})", error).size() == 1 && error.empty());
  CHECK(d->setParams(R"({"X": "=1"})", error).empty() && !error.empty());

  // A library entry instancing itself with new args every level.
  const csg::ResolvedGraph r = csg::ResolveGraph(R"({
    "library": {"step": {"type": "Instance", "ref": "step", "args": {"N": "=N + 1"}}},
    "parameters": {"N": 0},
    "operation": {"type": "Instance", "ref": "step"}})", "recursive");
  CHECK(!r.ok() && r.errors[0].find("64 deep") != std::string::npos);
}

} // namespace

int main() {
  testSha256();
  testPyLibrary();
  testExpressions();
  testInstanceArgs();
  testDesign();
  testDesignFailures();
  testDesignRequire();
  return Finish("CsgGraphDesignTest");
}
