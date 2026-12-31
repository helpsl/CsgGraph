// CheckBoolean against results that are right, which it must say nothing about, and
// wrong ones as OpenCASCADE has returned them (valid solids, a piece or a cut short).
// The wrong ones are put together here: a boolean that fails differs from one
// version and machine to the next.

#include "ShapeChecks.hpp"
#include "TestHarness.hpp"

#include <CsgGraph/Evaluate.hpp>

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Ax2.hxx>

#include <string>
#include <vector>

namespace {

using csg::BooleanInput;
using csg::BooleanKind;

TopoDS_Shape Box(double x, double y, double z, double dx, double dy, double dz) {
  return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape();
}
TopoDS_Shape Cylinder(double x, double y, double z, double r, double h) {
  return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), gp::DZ()), r, h).Shape();
}
TopoDS_Shape Together(const std::vector<TopoDS_Shape>& shapes) {
  TopoDS_Compound all;
  BRep_Builder builder;
  builder.MakeCompound(all);
  for (const TopoDS_Shape& s : shapes)
    builder.Add(all, s);
  return all;
}

void Print(const char* what, const std::vector<std::string>& messages) {
  for (const std::string& m : messages)
    std::fprintf(stderr, "  %s: %s\n", what, m.c_str());
}
void Quiet(const char* what, const std::vector<std::string>& messages) {
  if (!messages.empty())
    Print(what, messages);
  CHECK(messages.empty());
}
void Says(const char* what, const std::vector<std::string>& messages, const std::string& needle) {
  bool found = false;
  for (const std::string& m : messages)
    found |= m.find(needle) != std::string::npos;
  if (!found)
    Print(what, messages);
  CHECK(found);
}

void testRightResults() {
  const TopoDS_Shape a = Box(0, 0, 0, 20, 20, 20), b = Box(10, 10, 10, 20, 20, 20), hole = Cylinder(5, 5, -5, 2, 40);
  Quiet("fuse", CheckBoolean(BooleanKind::Fuse, {{a, "a"}, {b, "b"}}, BRepAlgoAPI_Fuse(a, b).Shape()));
  Quiet("cut", CheckBoolean(BooleanKind::Cut, {{a, "a"}, {hole, "hole", true}}, BRepAlgoAPI_Cut(a, hole).Shape()));
  Quiet("common", CheckBoolean(BooleanKind::Common, {{a, "a"}, {b, "b"}}, BRepAlgoAPI_Common(a, b).Shape()));
  // faces in one plane, and shapes that only touch
  const TopoDS_Shape beside = Box(20, 0, 0, 10, 20, 20);
  Quiet("beside", CheckBoolean(BooleanKind::Fuse, {{a, "a"}, {beside, "beside"}}, BRepAlgoAPI_Fuse(a, beside).Shape()));
  Quiet("touching", CheckBoolean(BooleanKind::Cut, {{a, "a"}, {beside, "beside", true}}, BRepAlgoAPI_Cut(a, beside).Shape()));
  // nothing left, and apart on purpose
  Quiet("all cut", CheckBoolean(BooleanKind::Cut, {{hole, "hole"}, {Box(-9, -9, -9, 60, 60, 60), "box", true}}, Together({})));
  const TopoDS_Shape far = Box(50, 0, 0, 5, 5, 5);
  Quiet("apart", CheckBoolean(BooleanKind::Fuse, {{a, "a"}, {far, "far"}}, Together({a, far})));
  // a solid turned inside out is still the space it encloses
  Quiet("reversed input", CheckBoolean(BooleanKind::Fuse, {{a, "a"}, {b.Reversed(), "b"}}, BRepAlgoAPI_Fuse(a, b).Shape()));
}

void testLostPiece() {
  // A tube with a ball of its own radius at each end, the tube gone.
  const TopoDS_Shape tube = Cylinder(0, 0, 0, 5, 60);
  const TopoDS_Shape low = BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 0), 5).Shape(), high = BRepPrimAPI_MakeSphere(gp_Pnt(0, 0, 60), 5).Shape();
  Says("tube", CheckBoolean(BooleanKind::Fuse, {{tube, "shapes/0"}, {low, "shapes/1"}, {high, "shapes/2"}}, Together({low, high})),
       "part of shapes/0 is missing");
  // One of many small shapes.
  std::vector<BooleanInput> inputs{{Box(0, 0, 0, 500, 500, 10), "shapes/0"}};
  std::vector<TopoDS_Shape> kept{inputs[0].shape};
  for (int i = 1; i <= 20; ++i) {
    inputs.push_back({Box(20 * i, 20, 10, 2, 2, 2), "shapes/" + std::to_string(i)});
    if (i != 13)
      kept.push_back(inputs.back().shape);
  }
  Says("stud", CheckBoolean(BooleanKind::Fuse, inputs, Together(kept)), "part of shapes/13 is missing");
}

void testSkippedTool() {
  const TopoDS_Shape plate = Box(0, 0, 0, 200, 100, 5);
  const TopoDS_Shape one = Cylinder(20, 50, -5, 2, 15), two = Cylinder(150, 50, -5, 2, 15);
  Says("hole", CheckBoolean(BooleanKind::Cut, {{plate, "objects/0"}, {one, "tools/0", true}, {two, "tools/1", true}}, BRepAlgoAPI_Cut(plate, one).Shape()),
       "tools/1 did not cut all it reaches");
  // Cut away where there was no tool.
  Says("too much", CheckBoolean(BooleanKind::Cut, {{plate, "objects/0"}, {one, "tools/0", true}}, Box(0, 0, 0, 100, 100, 5)),
       "part of objects/0 is missing");
}

void testWrongCommon() {
  const TopoDS_Shape a = Box(0, 0, 0, 20, 20, 20), b = Box(10, 10, 10, 20, 20, 20);
  Says("whole", CheckBoolean(BooleanKind::Common, {{a, "shapes/0"}, {b, "shapes/1"}}, a), "outside shapes/1");
  Says("nothing", CheckBoolean(BooleanKind::Common, {{a, "shapes/0"}, {b, "shapes/1"}}, Together({})), "missing");
}

// Messages end in the node they are about; a library graph is named by itself.
void testMessagesNameTheNode() {
  const csg::EvalResult r = csg::EvaluateJson(R"({
    "library": {"knob": {"type": "Fillet", "radius": 1, "targetEdges": ["nope"],
                         "shape": {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10}}},
    "operation": {"type": "Fuse", "shapes": [
      {"type": "MakeBox", "dx": 30, "dy": 30, "dz": 5},
      {"type": "Instance", "ref": "knob"},
      {"type": "ClearTags", "mode": "remove", "targetFaceTags": ["gone"],
       "shape": {"type": "MakeBox", "dx": 5, "dy": 5, "dz": 20}}]}})", "named.geom.json", csg::TessellationQuality::Preview());
  CHECK(r.ok());
  Says("library", r.errors, "matches no edge (at /library/knob)");
  Says("child", r.errors, "matches no face (at /operation/shapes/2)");
  CHECK(r.errors.size() == 2);
}

// A solid's mesh with a triangle gone, turned over or doubled, and whole ones.
void testClosedMesh() {
  const auto mesh = [](const char* graph) {
    const csg::EvalResult r = csg::EvaluateJson(graph, "closed", csg::TessellationQuality::Preview());
    Quiet("closed", r.errors);
    return r.mesh;
  };
  const csg::Mesh whole = mesh(R"({"operation": {"type": "Cut",
    "objects": [{"type": "MakeBox", "dx": 30, "dy": 30, "dz": 5, "transform": {"translation": [4000.0025, -7000.0075, 0.0025]}}],
    "tools": [{"type": "MakeCylinder", "radius": 5, "height": 9, "transform": {"translation": [4015, -6985, -1]}}]}})");
  CHECK(csg::CheckClosed(whole).empty());
  csg::Mesh gone = whole, turned = whole, doubled = whole;
  gone.indices.resize(gone.indices.size() - 3);
  std::swap(turned.indices[0], turned.indices[1]);
  for (int k = 0; k < 3; ++k)
    doubled.indices.push_back(whole.indices[k]);
  for (const csg::Mesh& wrong : {gone, turned, doubled})
    Says("open", {csg::CheckClosed(wrong)}, "not closed");
  csg::Mesh inward = whole;
  for (size_t t = 0; t + 2 < inward.indices.size(); t += 3)
    std::swap(inward.indices[t], inward.indices[t + 1]);
  Says("inward", {csg::CheckClosed(inward)}, "inside out");
  // (its smoothed mitres miss each other by 0.012, a gap nobody sees)
  mesh(R"({"operation": {"type": "Sweep", "corners": "Right", "smooth": true,
    "pathPoints": [[0, 0, 0], [100, 0, 0], [140, 10, 0], [170, 30, 5]], "profile": [[5, 0], [0, 5], [-5, 0], [0, -5]]}})");
}

// Two rounded boxes, one on the other: OpenCASCADE warns that it can't orient a face, and all is well.
void testTouchingRounds() {
  const csg::EvalResult r = csg::EvaluateJson(R"({"operation": {"type": "Fuse", "shapes": [
    {"type": "Fillet", "allEdges": true, "radius": 2, "shape": {"type": "MakeBox", "dx": 40, "dy": 70, "dz": 13,
      "transform": {"translation": [-20, -35, 0]}}},
    {"type": "Fillet", "allEdges": true, "radius": 1, "shape": {"type": "MakeBox", "dx": 46, "dy": 76, "dz": 3,
      "transform": {"translation": [-23, -38, 13]}}}]}})", "rounds", csg::TessellationQuality::Preview());
  CHECK(r.ok());
  Quiet("rounds", r.errors);
}

} // namespace

int main() {
  testRightResults();
  testLostPiece();
  testSkippedTool();
  testWrongCommon();
  testMessagesNameTheNode();
  testClosedMesh();
  testTouchingRounds();
  return Finish("CsgGraphShapeChecksTest");
}
