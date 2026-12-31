// Exercises the graph document headlessly: loading, the flattened view,
// validation, evaluation and the JSON round trip.

#include "TestHarness.hpp"

#include <CsgGraph/Document.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

using namespace csg;

namespace {

constexpr const char* kPlate = R"({
  "library": {
    "bolt_hole": {
      "type": "MakeCylinder",
      "radius": 5.0,
      "height": 50.0,
      "faceTags": { "Lateral": "bolt_hole_side" }
    }
  },
  "operation": {
    "type": "Cut",
    "objects": [
      { "type": "MakeBox", "dx": 100.0, "dy": 100.0, "dz": 20.0, "faceTags": { "Top": "plate_top" } }
    ],
    "tools": [
      { "type": "Instance", "ref": "bolt_hole", "transform": { "translation": [10.0, 10.0, 0.0] } }
    ]
  }
})";

std::unique_ptr<Document> loadPlate() {
  std::string error;
  auto document = Document::FromJson(kPlate, "plate.geom.json", error);
  if (!document)
    std::fprintf(stderr, "failed to load fixture: %s\n", error.c_str());
  return document;
}

const NodeView* findByPointer(const std::vector<NodeView>& views, const std::string& pointer) {
  for (const auto& view : views)
    if (view.pointer == pointer)
      return &view;
  return nullptr;
}

void testFlatten() {
  auto document = loadPlate();
  CHECK(document != nullptr);
  if (!document)
    return;

  auto views = document->flatten();
  // Root Cut, its object box, its Instance tool, and the library entry.
  CHECK(views.size() == 4);

  const NodeView* root = findByPointer(views, "/operation");
  CHECK(root != nullptr);
  if (root) {
    CHECK(root->type == "Cut");
    CHECK(root->depth == 0);
    CHECK(root->slot == NodeSlot::Operation);
  }

  const NodeView* box = findByPointer(views, "/operation/objects/0");
  CHECK(box != nullptr);
  if (box) {
    CHECK(box->type == "MakeBox");
    CHECK(box->slot == NodeSlot::Objects);
    CHECK(box->depth == 1);
    const auto* dx = box->params.find("dx");
    CHECK(dx != nullptr);
    if (dx) {
      CHECK(dx->kind == Params::Kind::Number);
      CHECK(std::fabs(dx->number - 100.0f) < 1e-6);
    }
    // Structural keys never appear as parameters.
    CHECK(box->params.find("type") == nullptr);
    CHECK(box->params.find("faceTags") == nullptr);
    CHECK(box->faceTags.size() == 1);
    if (box->faceTags.size() == 1) {
      CHECK(box->faceTags[0].first == "Top");
      CHECK(box->faceTags[0].second == "plate_top");
    }
  }

  const NodeView* instance = findByPointer(views, "/operation/tools/0");
  CHECK(instance != nullptr);
  if (instance) {
    CHECK(instance->type == "Instance");
    CHECK(instance->hasTransform);
    CHECK(std::fabs(instance->translation[0] - 10.0f) < 1e-6);
  }

  const NodeView* libraryEntry = findByPointer(views, "/library/bolt_hole");
  CHECK(libraryEntry != nullptr);
  if (libraryEntry) {
    CHECK(libraryEntry->slot == NodeSlot::Library);
    CHECK(libraryEntry->slotName == "bolt_hole");
  }
}

// Every pointer flatten() produces is a JSON pointer into the document.
void testPointersAreRoutable() {
  auto document = loadPlate();
  if (!document)
    return;
  for (const auto& view : document->flatten()) {
    CHECK(view.pointer.starts_with('/'));
    CHECK(!view.pointer.empty());
  }
}

void testEvaluate() {
  auto document = loadPlate();
  if (!document)
    return;
  const EvalResult result = document->evaluate();
  CHECK(result.ok());
  CHECK(result.errors.empty());
}

void testValidation() {
  std::string error;

  // Unknown operation type.
  auto unknown = Document::FromJson(R"({"operation": {"type": "Nope"}})", "unknown", error);
  CHECK(unknown && !unknown->validate().empty());

  // Missing a required parameter.
  auto missing = Document::FromJson(R"({"operation": {"type": "MakeBox", "dx": 1.0}})", "missing", error);
  CHECK(missing && missing->validate().size() >= 2); // dy and dz

  // Array shorter than the schema minimum.
  auto shortPath = Document::FromJson(
      R"({"operation": {"type": "MakePipe", "radius": 1.0, "pathPoints": [[0,0,0]]}})", "short", error);
  CHECK(shortPath && !shortPath->validate().empty());

  // An intrinsic tag that belongs to a different primitive.
  auto wrongTag = Document::FromJson(
      R"({"operation": {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1, "faceTags": {"TopCap": "x"}}})", "tag", error);
  CHECK(wrongTag && !wrongTag->validate().empty());

  // A custom tag name is allowed.
  auto customTag = Document::FromJson(
      R"({"operation": {"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1, "faceTags": {"my_face": "x"}}})", "tag2", error);
  CHECK(customTag && customTag->validate().empty());

  // Instance pointing at a missing library entry.
  auto badRef = Document::FromJson(R"({"operation": {"type": "Instance", "ref": "nothing"}})", "ref", error);
  CHECK(badRef && !badRef->validate().empty());

  // Circular library reference must be reported, not recursed into forever.
  auto cyclic = Document::FromJson(R"({
      "library": {
        "a": { "type": "Instance", "ref": "b" },
        "b": { "type": "Instance", "ref": "a" }
      },
      "operation": { "type": "Instance", "ref": "a" }
    })", "cycle", error);
  CHECK(cyclic != nullptr);
  if (cyclic)
    CHECK(!cyclic->validate().empty());
}

// A profile reads as a row array (x, y, radius per corner), flattened.
void testProfileFlattens() {
  std::string error;
  auto document = Document::FromJson(R"({"operation": {"type": "Extrude", "height": 5,
      "profile": [[0, 0, 1], [20, 0, 1], [20, 10, 1], [0, 10, 1]]}})", "profile.geom.json", error);
  CHECK(document != nullptr);
  if (!document)
    return;
  const Params params = document->flatten()[0].params;
  const Params::Param* profile = params.find("profile");
  CHECK(profile && profile->kind == Params::Kind::NumberArray && profile->numbers.size() == 12);
  CHECK(document->validate().empty());
}

// toJson gives back the graph as loaded.
void testJsonRoundTrip() {
  auto document = loadPlate();
  if (!document)
    return;
  std::string error;
  auto reparsed = Document::FromJson(document->toJson(), "roundtrip", error);
  CHECK(reparsed != nullptr);
  if (reparsed)
    CHECK(reparsed->toJson() == document->toJson());
}

void testLoad(const std::filesystem::path& tempDir) {
  const std::filesystem::path path = tempDir / "csggraph_document_load.geom.json";
  {
    std::ofstream file(path);
    file << kPlate;
  }
  std::string error;
  auto document = Document::Load(path, error);
  CHECK(document != nullptr);
  if (document) {
    CHECK(document->path() == path);
    CHECK(document->sourceName() == "csggraph_document_load.geom.json");
    CHECK(document->validate().empty());
  }
  std::filesystem::remove(path);
  CHECK(Document::Load(path, error) == nullptr);
  CHECK(!error.empty());
}

} // namespace

int main() {
  testFlatten();
  testPointersAreRoutable();
  testValidation();
  testEvaluate();
  testProfileFlattens();
  testJsonRoundTrip();
  testLoad(std::filesystem::temp_directory_path());
  return Finish("CsgGraphDocumentTest");
}
