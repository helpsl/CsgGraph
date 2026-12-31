// Guards the evaluation contract: it never throws, failures come back as errors,
// the quality knob changes the tessellation, and the mesh honours what
// Mesh.hpp promises hosts about indices, normals and winding.

#include <array>
#include "TestHarness.hpp"

#include <CsgGraph/Evaluate.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <string>
#include <vector>

namespace {

constexpr float kBoundsEps = 1e-3f;

void testMissingFile() {
  csg::EvalResult result = csg::EvaluateFile("does/not/exist.geom.json");
  CHECK(!result.ok());
  CHECK(!result.errors.empty());
}

void testMalformedJson() {
  csg::EvalResult result = csg::EvaluateJson("{ this is not json", "malformed.geom.json");
  CHECK(!result.ok());
  CHECK(!result.errors.empty());
}

void testMissingOperation() {
  csg::EvalResult result = csg::EvaluateJson(R"({"library": {}})", "no_operation.geom.json");
  CHECK(!result.ok());
  CHECK(!result.errors.empty());
}

// A graph that is valid JSON but asks for something impossible must report the
// failure rather than escaping as an OpenCASCADE exception.
void testInvalidOperation() {
  csg::EvalResult result = csg::EvaluateJson(R"({"operation": {"type": "NotAnOperation"}})", "bad_op.geom.json");
  CHECK(!result.ok());
  CHECK(!result.errors.empty());
}

void testInlineBox() {
  const char* graph = R"({
    "operation": { "type": "MakeBox", "dx": 10.0, "dy": 20.0, "dz": 30.0 }
  })";

  csg::EvalResult result = csg::EvaluateJson(graph, "box.geom.json");
  CHECK(result.ok());
  CHECK(result.errors.empty());
  CHECK(result.evalMs >= 0.0);
  // Six flat faces, two triangles each, at any deflection.
  CHECK(result.triangleCount() == 12);

  // MakeBox grows along the positive axes from the origin. Bounds are compared
  // loosely: OpenCASCADE pads a bounding box by the shape's tolerance.
  CHECK(std::fabs(result.boundsMin[0]) < kBoundsEps);
  CHECK(std::fabs(result.boundsMax[0] - 10.0f) < kBoundsEps);
  CHECK(std::fabs(result.boundsMax[1] - 20.0f) < kBoundsEps);
  CHECK(std::fabs(result.boundsMax[2] - 30.0f) < kBoundsEps);
}

// What a host converting the mesh relies on: a whole number of triangles,
// in-range indices, unit normals and tangents, and counter-clockwise winding
// seen from outside -- checked as each triangle's face normal agreeing with its
// vertex normals. A cut adds reversed faces, the case most likely to get wrong.
void testMeshContract() {
  const char* graph = R"({
    "operation": {
      "type": "Cut",
      "objects": [ { "type": "MakeBox", "dx": 10.0, "dy": 10.0, "dz": 10.0 } ],
      "tools": [ { "type": "MakeSphere", "radius": 4.0, "transform": { "translation": [5.0, 5.0, 10.0] } } ]
    }
  })";

  csg::EvalResult result = csg::EvaluateJson(graph, "cut.geom.json", csg::TessellationQuality::Preview());
  CHECK(result.ok());
  if (!result.ok())
    return;

  const csg::Mesh& mesh = result.mesh;
  CHECK(mesh.indices.size() % 3 == 0);

  int badIndex = 0, badNormal = 0, badTangent = 0, badWinding = 0;
  for (uint32_t index : mesh.indices)
    if (index >= mesh.vertices.size())
      ++badIndex;
  for (const csg::Vertex& v : mesh.vertices) {
    const float n = std::sqrt(v.normal[0] * v.normal[0] + v.normal[1] * v.normal[1] + v.normal[2] * v.normal[2]);
    const float t = std::sqrt(v.tangent[0] * v.tangent[0] + v.tangent[1] * v.tangent[1] + v.tangent[2] * v.tangent[2]);
    if (std::fabs(n - 1.0f) > 1e-3f)
      ++badNormal;
    if (std::fabs(t - 1.0f) > 1e-3f || std::fabs(std::fabs(v.tangent[3]) - 1.0f) > 1e-6f)
      ++badTangent;
  }
  CHECK(badIndex == 0);
  if (badIndex != 0)
    return;

  for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
    const csg::Vertex& a = mesh.vertices[mesh.indices[i]];
    const csg::Vertex& b = mesh.vertices[mesh.indices[i + 1]];
    const csg::Vertex& c = mesh.vertices[mesh.indices[i + 2]];
    const float u[3] = {b.position[0] - a.position[0], b.position[1] - a.position[1], b.position[2] - a.position[2]};
    const float w[3] = {c.position[0] - a.position[0], c.position[1] - a.position[1], c.position[2] - a.position[2]};
    const float face[3] = {u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]};
    float shading[3] = {0, 0, 0};
    for (const csg::Vertex* v : {&a, &b, &c})
      for (int k = 0; k < 3; ++k)
        shading[k] += v->normal[k];
    if (face[0] * shading[0] + face[1] * shading[1] + face[2] * shading[2] < 0.0f)
      ++badWinding;
  }

  CHECK(badNormal == 0);
  CHECK(badTangent == 0);
  CHECK(badWinding == 0);
  if (badNormal || badTangent || badWinding)
    std::fprintf(stderr, "  %d bad normals, %d bad tangents, %d reversed triangles of %zu\n", badNormal, badTangent,
                 badWinding, mesh.triangleCount());
}

// A curved solid tessellates to fewer triangles at preview quality; a box would
// not, since its flat faces need the same triangles at any deflection.
void testQualityAffectsTessellation() {
  const char* graph = R"({
    "operation": { "type": "MakeSphere", "radius": 5.0 }
  })";

  csg::EvalResult fine = csg::EvaluateJson(graph, "sphere.geom.json", csg::TessellationQuality::Fine());
  csg::EvalResult preview = csg::EvaluateJson(graph, "sphere.geom.json", csg::TessellationQuality::Preview());
  CHECK(fine.ok());
  CHECK(preview.ok());
  CHECK(preview.triangleCount() < fine.triangleCount());
}

// --- Tags carried onto the mesh ---------------------------------------------

std::vector<const csg::MeshFace*> FacesTagged(const csg::Mesh& mesh, const std::string& tag) {
  std::vector<const csg::MeshFace*> found;
  for (const csg::MeshFace& f : mesh.faces)
    for (uint32_t id : f.tags)
      if (mesh.faceTagNames[id] == tag)
        found.push_back(&f);
  return found;
}

std::vector<const csg::MeshEdge*> EdgesTagged(const csg::Mesh& mesh, const std::string& tag) {
  std::vector<const csg::MeshEdge*> found;
  for (const csg::MeshEdge& e : mesh.edges)
    for (uint32_t id : e.tags)
      if (mesh.edgeTagNames[id] == tag)
        found.push_back(&e);
  return found;
}

// True if every vertex the face's triangles use has coordinate axis == value.
bool FaceOnPlane(const csg::Mesh& mesh, const csg::MeshFace& face, int axis, float value) {
  for (uint32_t i = face.firstIndex; i < face.firstIndex + face.indexCount; ++i)
    if (std::fabs(mesh.vertices[mesh.indices[i]].position[axis] - value) > 1e-4f)
      return false;
  return true;
}

// Faces partition the index buffer in order, each using only its own vertices.
void testFacesCoverTheMesh() {
  csg::EvalResult result =
      csg::EvaluateJson(R"({"operation": {"type": "MakeBox", "dx": 10, "dy": 20, "dz": 30}})", "box.geom.json");
  CHECK(result.ok());
  const csg::Mesh& mesh = result.mesh;
  CHECK(mesh.faces.size() == 6);
  CHECK(mesh.faceTagNames.empty() && mesh.edgeTagNames.empty());
  uint32_t next = 0;
  for (const csg::MeshFace& f : mesh.faces) {
    CHECK(f.firstIndex == next);
    CHECK(f.indexCount == 6);
    CHECK(f.tags.empty());
    for (uint32_t i = f.firstIndex; i < f.firstIndex + f.indexCount; ++i)
      CHECK(mesh.indices[i] >= f.firstVertex && mesh.indices[i] < f.firstVertex + f.vertexCount);
    next = f.firstIndex + f.indexCount;
  }
  CHECK(next == mesh.indices.size());
}

void testFaceTagsReachTheMesh() {
  csg::EvalResult result = csg::EvaluateJson(
      R"({"operation": {"type": "MakeBox", "dx": 10, "dy": 20, "dz": 30, "faceTags": {"Top": "top"}}})",
      "box.geom.json");
  CHECK(result.ok());
  CHECK(result.mesh.faceTagNames == std::vector<std::string>{"top"});
  auto top = FacesTagged(result.mesh, "top");
  CHECK(top.size() == 1);
  if (top.size() == 1) {
    CHECK(top[0]->indexCount == 6);
    CHECK(FaceOnPlane(result.mesh, *top[0], 2, 30.0f));
  }
}

// Every real edge of a box is present, as a polyline over valid vertices, and an
// edge tag lands on the edge between the two faces it names.
void testEdgeTagsReachTheMesh() {
  csg::EvalResult result = csg::EvaluateJson(
      R"({"operation": {"type": "MakeBox", "dx": 10, "dy": 20, "dz": 30, "edgeTags": {"Top_Front": "lip"}}})",
      "box.geom.json");
  CHECK(result.ok());
  const csg::Mesh& mesh = result.mesh;
  CHECK(mesh.edges.size() == 12);
  CHECK(mesh.edgeTagNames == std::vector<std::string>{"lip"});
  for (const csg::MeshEdge& e : mesh.edges) {
    CHECK(e.indexCount >= 2);
    for (uint32_t i = e.firstIndex; i < e.firstIndex + e.indexCount; ++i)
      CHECK(mesh.edgeIndices[i] < mesh.vertices.size());
  }
  auto lip = EdgesTagged(mesh, "lip");
  CHECK(lip.size() == 1);
  if (lip.size() == 1) {
    const csg::Vertex& a = mesh.vertices[mesh.edgeIndices[lip[0]->firstIndex]];
    const csg::Vertex& b = mesh.vertices[mesh.edgeIndices[lip[0]->firstIndex + lip[0]->indexCount - 1]];
    CHECK(std::fabs(a.position[2] - 30.0f) < 1e-4f && std::fabs(b.position[2] - 30.0f) < 1e-4f);
    const float dx = b.position[0] - a.position[0], dy = b.position[1] - a.position[1];
    const float length = std::sqrt(dx * dx + dy * dy);
    CHECK(std::fabs(length - 10.0f) < 1e-3f || std::fabs(length - 20.0f) < 1e-3f);
  }
}

// Edges created by a boolean and tagged through intersectionEdgeTags: the rim a
// cylinder leaves in the top face, at the cylinder's radius from its axis.
void testIntersectionEdgeTags() {
  const char* graph = R"({
    "operation": {
      "type": "Cut",
      "objects": [ { "type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "faceTags": {"Top": "top"} } ],
      "tools": [ { "type": "MakeCylinder", "radius": 2, "height": 20,
                   "transform": { "translation": [5, 5, -5] } } ],
      "intersectionEdgeTags": [ { "touchingFaceTag": "top", "assignEdgeTag": "rim" } ]
    }
  })";
  csg::EvalResult result = csg::EvaluateJson(graph, "drilled.geom.json", csg::TessellationQuality::Preview());
  CHECK(result.ok());
  auto rim = EdgesTagged(result.mesh, "rim");
  CHECK(!rim.empty());
  for (const csg::MeshEdge* e : rim)
    for (uint32_t i = e->firstIndex; i < e->firstIndex + e->indexCount; ++i) {
      const float* p = result.mesh.vertices[result.mesh.edgeIndices[i]].position;
      CHECK(std::fabs(p[2] - 10.0f) < 1e-3f);
      CHECK(std::fabs(std::hypot(p[0] - 5.0f, p[1] - 5.0f) - 2.0f) < 1e-2f);
    }
}

// Faces a fillet creates are reachable through its Generated tag.
void testGeneratedFaceTags() {
  const char* graph = R"({
    "operation": {
      "type": "Fillet", "radius": 1, "targetEdges": ["lip"], "faceTags": {"Generated": "round"},
      "shape": { "type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "edgeTags": {"Top_Front": "lip"} }
    }
  })";
  csg::EvalResult result = csg::EvaluateJson(graph, "fillet.geom.json", csg::TessellationQuality::Preview());
  CHECK(result.ok());
  CHECK(result.errors.empty());
  CHECK(result.mesh.faces.size() == 7);
  CHECK(FacesTagged(result.mesh, "round").size() == 1);
}

void testTransformKeepsTags() {
  csg::EvalResult result = csg::EvaluateJson(R"({"operation": {"type": "MakeBox", "dx": 10, "dy": 20, "dz": 30,
      "faceTags": {"Top": "top"}, "transform": {"translation": [0, 0, 100]}}})", "moved.geom.json");
  CHECK(result.ok());
  auto top = FacesTagged(result.mesh, "top");
  CHECK(top.size() == 1);
  if (top.size() == 1)
    CHECK(FaceOnPlane(result.mesh, *top[0], 2, 130.0f));
}

// A uniform scale applies first (x -> T R (s x)), on an Instance of a library
// shape as the assembly checks place parts, and keeps its tags.
void testScaledInstanceKeepsTags() {
  csg::EvalResult result = csg::EvaluateJson(R"({"library": {"part": {"type": "MakeBox", "dx": 10, "dy": 20, "dz": 30,
      "faceTags": {"Top": "top"}}},
      "operation": {"type": "Instance", "ref": "part", "transform": {"translation": [0, 0, 100],
      "rotation": {"axis": [0, 0, 1], "angleDegrees": 90}, "scale": 0.5}}})", "scaled.geom.json");
  CHECK(result.ok());
  auto top = FacesTagged(result.mesh, "top");
  CHECK(top.size() == 1);
  if (top.size() == 1)
    CHECK(FaceOnPlane(result.mesh, *top[0], 2, 115.0f));
  float lo[3] = {1e9f, 1e9f, 1e9f}, hi[3] = {-1e9f, -1e9f, -1e9f};
  for (const auto& v : result.mesh.vertices)
    for (int k = 0; k < 3; ++k) {
      lo[k] = std::min(lo[k], v.position[k]);
      hi[k] = std::max(hi[k], v.position[k]);
    }
  // the 5 x 10 x 15 box turned a quarter about Z: x from -10 to 0, y from 0 to 5
  CHECK(std::fabs(lo[0] + 10) < 1e-3f && std::fabs(hi[0]) < 1e-3f);
  CHECK(std::fabs(lo[1]) < 1e-3f && std::fabs(hi[1] - 5) < 1e-3f);
  CHECK(std::fabs(lo[2] - 100) < 1e-3f);

  csg::EvalResult bad = csg::EvaluateJson(R"({"operation": {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1,
      "transform": {"scale": -1}}})", "badscale.geom.json");
  CHECK(!bad.ok() || !bad.errors.empty());
}

void testClearTagsRemovesFromTheMesh() {
  csg::EvalResult result = csg::EvaluateJson(R"({"operation": {"type": "ClearTags", "mode": "remove",
      "targetFaceTags": ["top"],
      "shape": {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1, "faceTags": {"Top": "top", "Bottom": "bottom"}}}})",
      "cleared.geom.json");
  CHECK(result.ok());
  CHECK(result.mesh.faceTagNames == std::vector<std::string>{"bottom"});
}

// A renamed tag keeps its old name too: the face lists both, in name order.
void testAliasedFaceListsEveryTag() {
  csg::EvalResult result = csg::EvaluateJson(R"({"operation": {"type": "LinearPattern", "count": 1,
      "stepOffset": [0, 0, 0], "faceTags": {"zeta": "alpha"},
      "shape": {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1, "faceTags": {"Top": "zeta"}}}})",
      "aliased.geom.json");
  CHECK(result.ok());
  CHECK((result.mesh.faceTagNames == std::vector<std::string>{"alpha", "zeta"}));
  auto top = FacesTagged(result.mesh, "alpha");
  CHECK(top.size() == 1);
  if (top.size() == 1)
    CHECK((top[0]->tags == std::vector<uint32_t>{0, 1}));
}

// A sphere's seam and poles are not edges of the solid.
void testSphereHasNoEdges() {
  csg::EvalResult result = csg::EvaluateJson(R"({"operation": {"type": "MakeSphere", "radius": 5}})",
                                             "sphere.geom.json", csg::TessellationQuality::Preview());
  CHECK(result.ok());
  CHECK(result.mesh.faces.size() == 1);
  CHECK(result.mesh.edges.empty());
}

// --- Strictness: unknown properties and unmatched tags ---------------------

bool HasMessage(const csg::EvalResult& result, const std::string& needle) {
  for (const std::string& e : result.errors)
    if (e.find(needle) != std::string::npos)
      return true;
  return false;
}

// A typo or invented key must not evaluate to something else: radius2 used to be
// ignored, turning an intended taper into a straight cylinder.
void testUnknownPropertiesAreRejected() {
  csg::EvalResult taper = csg::EvaluateJson(
      R"({"operation": {"type": "MakeCylinder", "radius": 3, "radius2": 2, "height": 15}})", "taper.geom.json");
  CHECK(!taper.ok());
  CHECK(HasMessage(taper, "'radius2' is not a property of MakeCylinder"));

  csg::EvalResult transform = csg::EvaluateJson(
      R"({"operation": {"type": "MakeSphere", "radius": 1, "transform": {"position": [1, 0, 0]}}})", "t.geom.json");
  CHECK(!transform.ok());
  CHECK(HasMessage(transform, "unknown property 'position'"));

  csg::EvalResult topLevel = csg::EvaluateJson(
      R"({"units": "m", "operation": {"type": "MakeSphere", "radius": 1}})", "top.geom.json");
  CHECK(!topLevel.ok());
  CHECK(HasMessage(topLevel, "unknown top-level property 'units'"));

  // Optional properties are still accepted.
  csg::EvalResult pipe = csg::EvaluateJson(R"({"operation": {"type": "MakePipe", "radius": 1, "pathType": "Linear",
      "pathPoints": [[0, 0, 0], [0, 0, 10]]}})", "pipe.geom.json", csg::TessellationQuality::Preview());
  CHECK(pipe.ok());
  CHECK(pipe.errors.empty());
}

// Mapping a tag onto itself used to append to the list being iterated.
void testSelfMappedTagIsHarmless() {
  csg::EvalResult result = csg::EvaluateJson(R"({"operation": {"type": "LinearPattern", "count": 1,
      "stepOffset": [0, 0, 0], "faceTags": {"cap": "cap"},
      "shape": {"type": "MakeCylinder", "radius": 1, "height": 2, "faceTags": {"TopCap": "TopCap", "BottomCap": "cap"}}}})",
      "self.geom.json", csg::TessellationQuality::Preview());
  CHECK(result.ok());
  CHECK(result.errors.empty());
  CHECK((result.mesh.faceTagNames == std::vector<std::string>{"TopCap", "cap"}));
  CHECK(FacesTagged(result.mesh, "cap").size() == 1);
}

void testUnmatchedTargetsWarn() {
  csg::EvalResult fillet = csg::EvaluateJson(R"({"operation": {"type": "Fillet", "radius": 1, "targetEdges": ["nope"],
      "shape": {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10}}})", "fillet.geom.json");
  CHECK(fillet.ok());
  CHECK(HasMessage(fillet, "Warning: Fillet targetEdges 'nope' matches no edge"));

  csg::EvalResult shell = csg::EvaluateJson(R"({"operation": {"type": "MakeShell", "thickness": 1,
      "facesToRemove": ["lid"], "shape": {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10}}})", "shell.geom.json");
  CHECK(HasMessage(shell, "Warning: MakeShell facesToRemove 'lid' matches no face"));

  csg::EvalResult clear = csg::EvaluateJson(R"({"operation": {"type": "ClearTags", "mode": "remove",
      "targetEdgeTags": ["gone"], "shape": {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1}}})", "clear.geom.json");
  CHECK(clear.ok());
  CHECK(HasMessage(clear, "Warning: ClearTags targetEdgeTags 'gone' matches no edge"));

  csg::EvalResult rename = csg::EvaluateJson(
      R"({"operation": {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1, "faceTags": {"Top": "top", "lid": "cover"}}})",
      "rename.geom.json");
  CHECK(rename.ok());
  CHECK(HasMessage(rename, "Warning: MakeBox faceTags 'lid' matches no face"));
  CHECK(rename.errors.size() == 1); // the intrinsic Top is not reported

  csg::EvalResult cut = csg::EvaluateJson(R"({"operation": {"type": "Cut",
      "objects": [{"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10}],
      "tools": [{"type": "MakeSphere", "radius": 3}],
      "intersectionEdgeTags": [{"touchingFaceTag": "top", "assignEdgeTag": "rim"}]}})", "cut.geom.json",
      csg::TessellationQuality::Preview());
  CHECK(cut.ok());
  CHECK(HasMessage(cut, "Warning: Cut intersectionEdgeTags touchingFaceTag 'top' matches no face"));
}

csg::EvalResult Eval(const std::string& operation);

// Booleans return a compound; MakeShell used to report success on one without
// hollowing anything. Grown outward it now hollows (its walls add faces), and a
// shell that cannot be made is an error rather than the solid passed through.
// (Probing the cavity with a Common is not used here: booleans against offset
// surfaces are not reproducible run to run in OpenCASCADE.)
void testShellOfBooleanResult() {
  const char* fused = R"({"type": "Fuse", "shapes": [
      {"type": "MakeBox", "dx": 100, "dy": 100, "dz": 100, "faceTags": {"Top": "lid"}},
      {"type": "MakeBox", "dx": 50, "dy": 100, "dz": 150}]})";
  auto shell = [&](double thickness) {
    return csg::EvaluateJson(std::format(R"({{"operation": {{"type": "MakeShell", "thickness": {},
        "facesToRemove": ["lid"], "shape": {}}}}})", thickness, fused), "shell.geom.json",
        csg::TessellationQuality{1.0, 0.5});
  };
  csg::EvalResult solid = csg::EvaluateJson(std::format(R"({{"operation": {}}})", fused), "fused.geom.json");
  csg::EvalResult plain = Eval(R"({"type": "MakeShell", "thickness": 10, "facesToRemove": ["lid"],
      "shape": {"type": "MakeBox", "dx": 100, "dy": 100, "dz": 100, "faceTags": {"Top": "lid"}}})");
  CHECK(plain.ok() && plain.errors.empty());
  csg::EvalResult outward = shell(10);
  CHECK(outward.ok());
  // OpenCASCADE gets this one wrong, differently from run to run (its open face ends at an
  // inner corner): faces point the wrong way, which is reported.
  CHECK(!outward.errors.empty());
  for (const std::string& e : outward.errors)
    CHECK(e.starts_with(csg::kCheckWarning));
  CHECK(outward.mesh.faces.size() > solid.mesh.faces.size());
  CHECK(std::fabs(outward.boundsMax[0] - 110.0f) < 1e-2f); // walls grew outward

  csg::EvalResult inward = shell(-10);
  CHECK(HasMessage(inward, "MakeShell did not hollow the solid") || HasMessage(inward, "MakeThickSolid API failed"));
}

// --- Profiles, Extrude, Revolve, Sweep, Loft --------------------------------

csg::EvalResult Eval(const std::string& operation) {
  return csg::EvaluateJson(std::format(R"({{"operation": {}}})", operation), "op.geom.json",
                           csg::TessellationQuality{0.2, 0.3});
}

bool Near(float a, float b, float tolerance = 1e-2f) { return std::fabs(a - b) <= tolerance; }

// Bounds of the mesh itself (EvalResult's bounds are OpenCASCADE's, which pad
// curved surfaces).
struct MeshBounds {
  float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
  explicit MeshBounds(const csg::Mesh& mesh) {
    for (const csg::Vertex& v : mesh.vertices)
      for (int k = 0; k < 3; ++k) {
        lo[k] = std::min(lo[k], v.position[k]);
        hi[k] = std::max(hi[k], v.position[k]);
      }
  }
};

// Corner radii round a profile's corners: same bounds as the plain outline,
// but each rounded corner adds a curved side face.
void testRoundedExtrude() {
  csg::EvalResult r = Eval(R"({"type": "Extrude", "height": 20,
      "profile": [[0, 0, 5], [100, 0, 5], [100, 50, 5], [0, 50, 5]],
      "faceTags": {"Top": "top", "Side": "side"}, "edgeTags": {"Top_Edge": "rim"}})");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  CHECK(Near(r.boundsMax[0] - r.boundsMin[0], 100) && Near(r.boundsMax[2] - r.boundsMin[2], 20));
  CHECK(r.mesh.faces.size() == 10); // top, bottom, 4 flat sides, 4 rounded corners
  CHECK(FacesTagged(r.mesh, "side").size() == 8);
  CHECK(FacesTagged(r.mesh, "top").size() == 1);
  CHECK(EdgesTagged(r.mesh, "rim").size() == 8);
}

void testProfileErrors() {
  csg::EvalResult tooBig = Eval(R"({"type": "Extrude", "height": 5, "profile": [[0, 0, 30], [10, 0, 0], [10, 10, 0], [0, 10, 0]]})");
  CHECK(!tooBig.ok());
  CHECK(HasMessage(tooBig, "does not fit"));

  csg::EvalResult mixed = Eval(R"({"type": "Extrude", "height": 5, "profile": [[0, 0], [10, 0, 1], [10, 10]]})");
  CHECK(HasMessage(mixed, "every row must have 2 values"));

  csg::EvalResult inside = Eval(R"({"type": "Revolve", "profile": [[-5, 0], [5, 0], [5, 5]]})");
  CHECK(HasMessage(inside, "x >= 0"));

  csg::EvalResult smooth = Eval(R"({"type": "Extrude", "height": 10, "smooth": true,
      "profile": [[0, 0], [60, -10], [100, 20], [50, 60], [-10, 30]]})");
  CHECK(smooth.ok());
  CHECK(smooth.mesh.faces.size() == 3); // one smooth side, top, bottom
}

// A pointed cone (one radius zero) has no cap at that end.
void testPointedCone() {
  csg::EvalResult r = Eval(R"({"type": "MakeCone", "bottomRadius": 5, "topRadius": 0, "height": 10,
      "faceTags": {"Lateral": "side", "BottomCap": "base"}})");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  CHECK(FacesTagged(r.mesh, "base").size() == 1);
}

void testRevolve() {
  csg::EvalResult full = Eval(R"({"type": "Revolve", "faceTags": {"Surface": "body"},
      "profile": [[0, 0, 0], [40, 0, 4], [40, 120, 8], [0, 120, 0]]})");
  CHECK(full.ok());
  CHECK(full.errors.empty());
  const MeshBounds fb(full.mesh);
  CHECK(Near(fb.hi[0], 40, 0.1f) && Near(fb.lo[1], -40, 0.1f) && Near(fb.hi[2], 120));
  CHECK(!FacesTagged(full.mesh, "body").empty());

  csg::EvalResult half = Eval(R"({"type": "Revolve", "angleDegrees": 180, "faceTags": {"Start": "s", "End": "e"},
      "profile": [[10, 0], [40, 0], [40, 10], [10, 10]]})");
  CHECK(half.ok());
  CHECK(FacesTagged(half.mesh, "s").size() == 1 && FacesTagged(half.mesh, "e").size() == 1);
  CHECK(Near(MeshBounds(half.mesh).lo[1], 0, 0.1f)); // half a turn, from +X to -X through +Y
}

// A polyline path with mitred corners: one valid solid, all faces outward
// (without `corners` OCCT's joints leave faces inconsistently oriented).
void testSweepCorners() {
  csg::EvalResult r = Eval(R"({"type": "Sweep", "corners": "Right", "smooth": true,
      "pathPoints": [[0, 0, 0], [100, 0, 0], [140, 10, 0], [170, 30, 5], [190, 60, 5], [190, 160, 5]],
      "profile": [[5, 0], [0, 5], [-5, 0], [0, -5]]})");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  double volume = 0;   // the mesh's signed volume: positive when every face points out
  for (size_t i = 0; i + 2 < r.mesh.indices.size(); i += 3) {
    const float* a = r.mesh.vertices[r.mesh.indices[i]].position;
    const float* b = r.mesh.vertices[r.mesh.indices[i + 1]].position;
    const float* c = r.mesh.vertices[r.mesh.indices[i + 2]].position;
    volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6;
  }
  CHECK(volume > 0.8 * 3.14159 * 25 * 300);   // the tube's length is about 300
}

// An exact circle (radius) instead of a profile: the same mitred tube, in a
// fraction of the triangles a smooth profile through points takes.
void testSweepRadius() {
  const std::string path = R"("pathPoints": [[0, 0, 0], [100, 0, 0], [140, 10, 0], [170, 30, 5], [190, 60, 5], [190, 160, 5]])";
  csg::EvalResult r = Eval(R"({"type": "Sweep", "corners": "Right", "radius": 5, )" + path + "}");
  csg::EvalResult smooth = Eval(R"({"type": "Sweep", "corners": "Right", "smooth": true, )" + path +
                                R"(, "profile": [[5, 0], [3.54, 3.54], [0, 5], [-3.54, 3.54], [-5, 0], [-3.54, -3.54], [0, -5], [3.54, -3.54]]})");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  double volume = 0;
  for (size_t i = 0; i + 2 < r.mesh.indices.size(); i += 3) {
    const float* a = r.mesh.vertices[r.mesh.indices[i]].position;
    const float* b = r.mesh.vertices[r.mesh.indices[i + 1]].position;
    const float* c = r.mesh.vertices[r.mesh.indices[i + 2]].position;
    volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6;
  }
  CHECK(volume > 0.8 * 3.14159 * 25 * 300);
  CHECK(r.mesh.indices.size() < smooth.mesh.indices.size());
  // A profile or a radius, exactly one.
  CHECK(!Eval(R"({"type": "Sweep", "radius": 5, "profile": [[5, 0], [0, 5], [-5, 0]], )" + path + "}").errors.empty());
  CHECK(!Eval(R"({"type": "Sweep", )" + path + "}").errors.empty());
}

// A tank: a straight wall, a true 2:1 dome (one curve between straight edges), not a stack of cones.
void testProfileCurves() {
  std::string rows = "[0, 0], [100, 0]";
  for (int k = 0; k <= 12; ++k) {
    const double a = k * 1.5707963267948966 / 12;
    rows += ", [" + std::to_string(100 * std::cos(a)) + ", " + std::to_string(200 + 50 * std::sin(a)) + "]";
  }
  const std::string curve = R"(, "curves": [{"from": 2, "to": 14, "startTangent": [0, 1], "endTangent": [-1, 0]}])";
  csg::EvalResult r = Eval(R"({"type": "Revolve", "profile": [)" + rows + "]" + curve + "}");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  CHECK(r.mesh.faces.size() == 3); // the base, the wall, the dome
  // its normals are the ellipsoid's everywhere (a polygon's are its cones')
  float worst = 0;
  for (const auto& v : r.mesh.vertices)
    if (v.position[2] > 200.5f) {
      const double rho = std::hypot(v.position[0], v.position[1]), h = v.position[2] - 200;
      const double nr = rho / 10000, nz = h / 2500, l = std::hypot(nr, nz);
      const double dot = (nr * std::hypot(v.normal[0], v.normal[1]) + nz * v.normal[2]) / l;
      worst = std::max(worst, static_cast<float>(1 - dot));
    }
  CHECK(worst < 1e-4f);
  // a curve off the outline's end, and one with a corner radius on it, are refused
  CHECK(!Eval(R"({"type": "Revolve", "profile": [[0, 0], [5, 0], [5, 5], [0, 5]], "curves": [{"from": 2, "to": 4}]})").errors.empty());
  CHECK(!Eval(R"({"type": "Revolve", "profile": [[0, 0, 0], [5, 0, 0], [6, 2, 1], [5, 5, 0], [0, 5, 0]], "curves": [{"from": 1, "to": 3}]})").errors.empty());
}

// A bent pipe: straight runs and true arcs, one valid solid; a shallow bend and a square one.
void testSweepBends() {
  csg::EvalResult r = Eval(R"({"type": "Sweep", "radius": 10, "bendRadius": 40,
      "pathPoints": [[0, 0, 0], [500, 0, 0], [1000, 30, 0], [1000, 530, 0], [1000, 530, 300]], "faceTags": {"Lateral": "tube"}})");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  CHECK(FacesTagged(r.mesh, "tube").size() == 7);   // 4 runs, 3 bends
  double volume = 0;
  for (size_t i = 0; i + 2 < r.mesh.indices.size(); i += 3) {
    const float* a = r.mesh.vertices[r.mesh.indices[i]].position;
    const float* b = r.mesh.vertices[r.mesh.indices[i + 1]].position;
    const float* c = r.mesh.vertices[r.mesh.indices[i + 2]].position;
    volume += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6;
  }
  const double length = 500 + 500.9 + 500 + 300 - 2 * 40 * (2 - 1.5708);   // (the bends cut their corners; one is a little past square)
  CHECK(Near(static_cast<float>(volume / (3.14159 * 100 * length)), 1.0f, 0.03f));
  // a bend longer than its leg is refused
  CHECK(!Eval(R"({"type": "Sweep", "radius": 5, "bendRadius": 80, "pathPoints": [[0, 0, 0], [50, 0, 0], [50, 50, 0]]})").errors.empty());
}

// A polyline sweep's faces measure v along the whole path: each segment's
// face starts where the one before it ended, not at 0.
void testSweepUvRunsOn() {
  csg::EvalResult r = Eval(R"({"type": "Sweep", "corners": "Right", "radius": 5,
      "pathPoints": [[0, 0, 0], [100, 0, 0], [200, 30, 0], [260, 30, 40]], "faceTags": {"Lateral": "tube"}})");
  CHECK(r.ok());
  std::vector<std::pair<float, float>> spans;   // each face's v range
  for (const csg::MeshFace* f : FacesTagged(r.mesh, "tube")) {
    float v0 = 1e9f, v1 = -1e9f;
    for (uint32_t i = f->firstIndex; i < f->firstIndex + f->indexCount; ++i) {
      v0 = std::min(v0, r.mesh.vertices[r.mesh.indices[i]].uv[1]);
      v1 = std::max(v1, r.mesh.vertices[r.mesh.indices[i]].uv[1]);
    }
    spans.push_back({v0, v1});
  }
  std::sort(spans.begin(), spans.end());
  const double length = 100 + std::hypot(100, 30) + std::hypot(60, 40);
  CHECK(spans.size() == 3);
  if (spans.size() == 3) {
    CHECK(Near(spans[0].first, 0, 6) && Near(spans[1].first, 100, 6) && Near(spans[2].first, 100 + std::hypot(100, 30), 6));
    CHECK(Near(spans[2].second, length, 6));
  }
}

void testSweep() {
  csg::EvalResult r = Eval(R"({"type": "Sweep", "pathType": "Spline",
      "pathPoints": [[0, 0, 0], [100, 50, 0], [200, 0, 80]],
      "profile": [[-10, -5, 2], [10, -5, 2], [10, 5, 2], [-10, 5, 2]],
      "faceTags": {"StartCap": "start", "EndCap": "end"}})");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  auto start = FacesTagged(r.mesh, "start");
  auto end = FacesTagged(r.mesh, "end");
  CHECK(start.size() == 1 && end.size() == 1);
  if (start.size() == 1 && end.size() == 1) {
    // Each cap lies round its end of the path.
    const float* a = r.mesh.vertices[r.mesh.indices[start[0]->firstIndex]].position;
    const float* b = r.mesh.vertices[r.mesh.indices[end[0]->firstIndex]].position;
    CHECK(std::hypot(a[0], a[1], a[2]) < 15);
    CHECK(std::hypot(b[0] - 200, b[1], b[2] - 80) < 15);
  }
}

// A round Sweep along a spline also comes back as its curve: the solid's lateral
// surface lies at the radius from it (within the tessellation's deflection), the
// segments join, the lengths climb, the start frame is square to the path.
void testTube() {
  csg::EvalResult r = Eval(R"({"type": "Sweep", "pathType": "Spline", "radius": 4,
      "pathPoints": [[0, 0, 0], [60, 10, 5], [120, 60, 0], [150, 140, 40], [140, 220, 90], [100, 260, 120]]})");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  const csg::Tube& t = r.tube;
  CHECK(t.valid() && t.radius == 4.0f && t.degree >= 3);
  if (!t.valid())
    return;
  const uint32_t n = t.segmentCount(), k = t.degree + 1;
  CHECK(t.lengths.size() == n + 1);
  for (uint32_t i = 0; i < n; ++i)
    CHECK(t.lengths[i + 1] > t.lengths[i]);
  for (uint32_t i = 0; i + 1 < n; ++i)
    CHECK(std::hypot(t.poles[3 * (i * k + k - 1)] - t.poles[3 * (i + 1) * k], t.poles[3 * (i * k + k - 1) + 1] - t.poles[3 * (i + 1) * k + 1],
                     t.poles[3 * (i * k + k - 1) + 2] - t.poles[3 * (i + 1) * k + 2]) < 1e-3);
  CHECK(std::hypot(t.poles[0], t.poles[1], t.poles[2]) < 1e-2);
  // dense samples of the curve (de Casteljau per segment)
  std::vector<std::array<double, 3>> c;
  for (uint32_t i = 0; i < n; ++i)
    for (int j = 0; j <= 400; ++j) {
      const double u = j / 400.0;
      std::vector<std::array<double, 3>> q(k);
      for (uint32_t m = 0; m < k; ++m)
        q[m] = {t.poles[3 * (i * k + m)], t.poles[3 * (i * k + m) + 1], t.poles[3 * (i * k + m) + 2]};
      for (uint32_t d = k - 1; d > 0; --d)
        for (uint32_t m = 0; m < d; ++m)
          for (int a = 0; a < 3; ++a)
            q[m][a] = q[m][a] * (1 - u) + q[m + 1][a] * u;
      c.push_back(q[0]);
    }
  double worst = 0.0;
  for (const csg::MeshFace& f : r.mesh.faces) {
    if (f.indexCount < 100)
      continue; // the caps
    for (uint32_t v = f.firstVertex; v < f.firstVertex + f.vertexCount; ++v) {
      const float* p = r.mesh.vertices[v].position;
      double best = 1e30;
      for (const auto& q : c)
        best = std::min(best, std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]));
      worst = std::max(worst, std::fabs(best - 4.0));
    }
  }
  CHECK(worst < 0.05);
  // the start frame: unit, square to the first tangent
  const double tx = t.poles[3] - t.poles[0], ty = t.poles[4] - t.poles[1], tz = t.poles[5] - t.poles[2];
  CHECK(std::fabs(std::hypot(t.startX[0], t.startX[1], t.startX[2]) - 1.0) < 1e-5);
  CHECK(std::fabs(t.startX[0] * tx + t.startX[1] * ty + t.startX[2] * tz) / std::hypot(tx, ty, tz) < 1e-5);
  // anything else is not a tube
  CHECK(!Eval(R"({"type": "Sweep", "radius": 4, "pathPoints": [[0, 0, 0], [50, 0, 0], [50, 50, 0]]})").tube.valid());
}

void testLoft() {
  csg::EvalResult r = Eval(R"({"type": "Loft", "faceTags": {"Bottom": "base", "Top": "tip"}, "shapes": [
      {"type": "Profile", "profile": [[-50, -50], [50, -50], [50, 50], [-50, 50]]},
      {"type": "Profile", "smooth": true, "profile": [[30, 0], [0, 30], [-30, 0], [0, -30]],
       "transform": {"translation": [0, 0, 100]}}]})");
  CHECK(r.ok());
  CHECK(r.errors.empty());
  CHECK(Near(r.boundsMax[2], 100) && Near(r.boundsMax[0], 50));
  CHECK(FacesTagged(r.mesh, "base").size() == 1 && FacesTagged(r.mesh, "tip").size() == 1);

  csg::EvalResult loose = Eval(R"({"type": "Profile", "profile": [[0, 0], [1, 0], [0, 1]]})");
  CHECK(HasMessage(loose, "a Profile can only be a section of a Loft"));
  csg::EvalResult wrong = Eval(R"({"type": "Loft", "shapes": [{"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1},
      {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1}]})");
  CHECK(HasMessage(wrong, "a Loft's shapes must be Profile sections"));
}

// --- Edge selectors and pattern tags -----------------------------------------

void testEdgeSelectors() {
  const char* box = R"({"type": "MakeBox", "dx": 40, "dy": 30, "dz": 20, "faceTags": {"Top": "top", "Front": "front"}})";
  csg::EvalResult all = Eval(std::format(R"({{"type": "Fillet", "radius": 3, "allEdges": true, "shape": {}}})", box));
  CHECK(all.ok() && all.errors.empty());
  CHECK(all.mesh.faces.size() == 26); // 6 faces, 12 edge rounds, 8 corner blends

  csg::EvalResult ofTop = Eval(std::format(R"({{"type": "Fillet", "radius": 3, "edgesOfFaces": ["top"],
      "faceTags": {{"Generated": "round"}}, "shape": {}}})", box));
  CHECK(ofTop.ok() && ofTop.errors.empty());
  CHECK(FacesTagged(ofTop.mesh, "round").size() == 4);

  csg::EvalResult between = Eval(std::format(R"({{"type": "Chamfer", "distance": 2, "edgesBetween": ["top", "front"],
      "faceTags": {{"Generated": "bevel"}}, "shape": {}}})", box));
  CHECK(between.ok() && between.errors.empty());
  CHECK(FacesTagged(between.mesh, "bevel").size() == 1);

  csg::EvalResult vertical = Eval(std::format(R"({{"type": "Fillet", "radius": 3, "edgesParallelTo": [0, 0, 1],
      "faceTags": {{"Generated": "round"}}, "shape": {}}})", box));
  CHECK(vertical.ok() && vertical.errors.empty());
  CHECK(FacesTagged(vertical.mesh, "round").size() == 4);

  csg::EvalResult none = Eval(std::format(R"({{"type": "Fillet", "radius": 3, "shape": {}}})", box));
  CHECK(HasMessage(none, "needs targetEdges or an edge selector"));

  // Booleans leave unnamed edges; selectors reach them anyway.
  csg::EvalResult drilled = Eval(R"({"type": "Fillet", "radius": 1, "edgesOfFaces": ["bore"], "shape":
      {"type": "Cut", "objects": [{"type": "MakeBox", "dx": 20, "dy": 20, "dz": 10}],
       "tools": [{"type": "MakeCylinder", "radius": 4, "height": 20, "transform": {"translation": [10, 10, -5]},
                  "faceTags": {"Lateral": "bore"}}]}})");
  CHECK(drilled.ok() && drilled.errors.empty());
}

void testPatternCopiesKeepTags() {
  csg::EvalResult r = Eval(R"({"type": "LinearPattern", "count": 6, "stepOffset": [20, 0, 0],
      "shape": {"type": "MakeCylinder", "radius": 5, "height": 10, "faceTags": {"TopCap": "tip"}, "edgeTags": {"TopCap_Edge": "rim"}}})");
  CHECK(r.ok());
  CHECK(FacesTagged(r.mesh, "tip").size() == 6);
  CHECK(EdgesTagged(r.mesh, "rim").size() == 6);

  csg::EvalResult ring = Eval(R"({"type": "CircularPattern", "count": 8, "axisOrigin": [0, 0, 0], "axisDirection": [0, 0, 1],
      "angleDegrees": 360, "shape": {"type": "MakeBox", "dx": 5, "dy": 5, "dz": 5, "transform": {"translation": [50, 0, 0]},
      "faceTags": {"Top": "top"}}})");
  CHECK(ring.ok());
  CHECK(FacesTagged(ring.mesh, "top").size() == 8);
}

// A fillet on one fused child leaves the tags of its siblings alone (the
// fillet reports faces outside its own input as deleted).
void testFilletKeepsSiblingTags() {
  csg::EvalResult r = Eval(R"({"type": "Fuse", "shapes": [
      {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "faceTags": {"Top": "plain"}},
      {"type": "Fillet", "radius": 1, "allEdges": true,
       "shape": {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "transform": {"translation": [5, 5, 5]},
                 "faceTags": {"Top": "rounded"}}}]})");
  CHECK(r.ok() && r.errors.empty());
  CHECK(FacesTagged(r.mesh, "plain").size() == 1);
  CHECK(FacesTagged(r.mesh, "rounded").size() == 1);
}

// ClearTags scopes tags to its own shape: siblings evaluated before it keep theirs.
void testClearTagsIsScoped() {
  csg::EvalResult kept = Eval(R"({"type": "Fuse", "shapes": [
      {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "faceTags": {"Top": "sibling"}},
      {"type": "ClearTags", "mode": "keep", "targetFaceTags": ["wanted"],
       "shape": {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "transform": {"translation": [20, 0, 0]},
                 "faceTags": {"Top": "wanted", "Bottom": "temporary"}}}]})");
  CHECK(kept.ok());
  CHECK((kept.mesh.faceTagNames == std::vector<std::string>{"sibling", "wanted"}));

  csg::EvalResult removed = Eval(R"({"type": "Fuse", "shapes": [
      {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "faceTags": {"Top": "shared"}},
      {"type": "ClearTags", "mode": "remove", "targetFaceTags": ["shared"],
       "shape": {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "transform": {"translation": [20, 0, 0]},
                 "faceTags": {"Top": "shared"}}}]})");
  CHECK(removed.ok());
  CHECK(FacesTagged(removed.mesh, "shared").size() == 1);
}

// A Fuse makes one continuous solid: a shape that doesn't reach the rest is
// reported, while a fuse of touching shapes is not.
void testFuseReportsFloatingShapes() {
  csg::EvalResult apart = Eval(R"({"type": "Fuse", "shapes": [
      {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10},
      {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "transform": {"translation": [0, 0, 11]}}]})");
  CHECK(apart.ok());
  CHECK(apart.errors.size() == 1 && apart.errors[0].starts_with("Warning: Fuse left 2 separate solids"));

  csg::EvalResult touching = Eval(R"({"type": "Fuse", "shapes": [
      {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10},
      {"type": "MakeBox", "dx": 10, "dy": 10, "dz": 10, "transform": {"translation": [0, 0, 10]}}]})");
  CHECK(touching.ok() && touching.errors.empty());
}

} // namespace

int main() {
  testMissingFile();
  testMalformedJson();
  testMissingOperation();
  testInvalidOperation();
  testInlineBox();
  testMeshContract();
  testQualityAffectsTessellation();
  testFacesCoverTheMesh();
  testFaceTagsReachTheMesh();
  testEdgeTagsReachTheMesh();
  testIntersectionEdgeTags();
  testGeneratedFaceTags();
  testTransformKeepsTags();
  testScaledInstanceKeepsTags();
  testClearTagsRemovesFromTheMesh();
  testAliasedFaceListsEveryTag();
  testSphereHasNoEdges();
  testUnknownPropertiesAreRejected();
  testSelfMappedTagIsHarmless();
  testUnmatchedTargetsWarn();
  testShellOfBooleanResult();
  testRoundedExtrude();
  testProfileErrors();
  testPointedCone();
  testRevolve();
  testSweep();
  testTube();
  testSweepCorners();
  testSweepRadius();
  testSweepBends();
  testProfileCurves();
  testSweepUvRunsOn();
  testLoft();
  testEdgeSelectors();
  testPatternCopiesKeepTags();
  testFilletKeepsSiblingTags();
  testClearTagsIsScoped();
  testFuseReportsFloatingShapes();
  return Finish("CsgGraphEvaluateTest");
}
