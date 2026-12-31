// The graph format's one description (Schema.hpp): the schema file is what it
// writes, and a graph is held to it.

#include "TestHarness.hpp"

#include <CsgGraph/Document.hpp>
#include <CsgGraph/Hash.hpp>
#include <CsgGraph/Schema.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <fstream>
#include <iterator>
#include <set>
#include <string>
#include <vector>

using namespace csg;

namespace {

std::vector<std::string> Errors(const std::string& operation) {
    std::string error;
    auto document = Document::FromJson("{\"operation\": " + operation + "}", "test.geom.json", error);
    if (!document) return {error};
    return document->validate();
}

bool Has(const std::vector<std::string>& errors, const char* text) {
    return std::any_of(errors.begin(), errors.end(), [&](const std::string& e) { return e.find(text) != std::string::npos; });
}

void testFile() {
    std::ifstream in(SCHEMA_FILE, std::ios::binary);
    const std::string file((std::istreambuf_iterator<char>(in)), {});
    CHECK(file == SchemaJson()); // csg_schema schema/csg_graph.schema.json
}

void testTable() {
    std::set<std::string> names;
    for (const Operation& o : Operations()) {
        CHECK(names.insert(o.name).second);
        CHECK(FindOperation(o.name) == &o);
        std::set<std::string> properties;
        for (const Property& p : CommonProperties()) properties.insert(p.name);
        for (const Property& p : o.properties) {
            CHECK(properties.insert(p.name).second);
            CHECK(!(p.required && !p.defaultJson.empty()));
            CHECK(p.defaultJson.empty() || nlohmann::json::accept(p.defaultJson));
        }
        for (const PropertyChoice& c : o.choices)
            for (const std::string& name : c.names) CHECK(o.property(name) != nullptr);
    }
    CHECK(names.size() == 25);
    CHECK(FindOperation("MakeBocks") == nullptr);
}

void testValidation() {
    CHECK(Errors(R"({"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1})").empty());
    CHECK(Has(Errors(R"({"type": "MakeBox", "dx": 1, "dy": 1})"), "MakeBox requires 'dz'"));
    CHECK(Has(Errors(R"({"type": "MakeSphere", "radius": 1, "radius2": 1})"), "'radius2' is not a property of MakeSphere"));
    // (the evaluator reads none of these for a MakePipe)
    CHECK(Has(Errors(R"({"type": "MakePipe", "pathPoints": [[0,0,0],[0,0,9]], "radius": 1, "bendRadius": 2})"),
              "'bendRadius' is not a property of MakePipe"));
    // one section makes no loft
    CHECK(Has(Errors(R"({"type": "Loft", "shapes": [{"type": "Profile", "profile": [[0,0],[1,0],[0,1]]}]})"),
              "'shapes' needs at least 2 entries, has 1"));
    CHECK(Has(Errors(R"({"type": "MakePipe", "pathPoints": [[0,0,0],[0,0,9]], "radius": 1, "pathType": "Splin"})"),
              "'pathType' is one of: Linear, Polyline, Spline"));
    CHECK(Has(Errors(R"({"type": "Mirror", "planeOrigin": [0,0,0,0], "planeNormal": [1,0,0],
                         "shape": {"type": "MakeSphere", "radius": 1}})"), "'planeOrigin' takes at most 3 entries, has 4"));
    CHECK(Has(Errors(R"({"type": "MakeSphere", "radius": "1"})"), "'radius' must be a number"));
    // formulas are for whatever writes the graph
    const auto formula = Errors(R"({"type": "MakeBox", "dx": 1, "dy": 1, "dz": 1, "transform": {"translation": [0, "=A * 2", 0]}})");
    CHECK(formula.size() == 1 && Has(formula, "/operation/transform/translation/1: '=A * 2' is a formula"));
}

void testHash() {
    CHECK(csg::Sha256Hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    CHECK(csg::Sha256Hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    CHECK(csg::CanonicalJson(R"({"b": 14.0, "a": [1, 2.5]})") == R"({"a":[1,2.5],"b":14})");
}

} // namespace

int main() {
    testFile();
    testTable();
    testValidation();
    testHash();
    return Finish("CsgGraphSchemaTest");
}
