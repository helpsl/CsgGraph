// Evaluation in another process: the same results, and what stops it stops only that process.

#include "TestHarness.hpp"

#include <CsgGraph/EvaluatorProcess.hpp>

#include <chrono>
#include <cstring>
#include <fstream>
#include <iterator>
#include <thread>

using namespace csg;

namespace {

const char* const kBox = R"({"operation": {"type": "MakeBox", "dx": 1, "dy": 2, "dz": 3}})";
// A ball in so many triangles that it takes gigabytes and minutes.
const char* const kHeavy = R"({"operation": {"type": "MakeSphere", "radius": 1000}})";
const TessellationQuality kFinest{0.00001, 0.0005};

bool Says(const EvalResult& r, const char* what) {
    for (const std::string& e : r.errors)
        if (e.find(what) != std::string::npos)
            return true;
    for (const std::string& e : r.errors)
        std::fprintf(stderr, "  said: %s\n", e.c_str());
    return false;
}
template <class T> bool SameBytes(const std::vector<T>& a, const std::vector<T>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(T)) == 0;
}
template <class T> bool SameTags(const std::vector<T>& a, const std::vector<T>& b) {
    bool same = a.size() == b.size();
    for (size_t i = 0; same && i < a.size(); ++i)
        same = a[i].firstIndex == b[i].firstIndex && a[i].indexCount == b[i].indexCount && a[i].tags == b[i].tags;
    return same;
}
void checkSame(const EvalResult& a, const EvalResult& b) {
    CHECK(a.ok() && b.ok());
    CHECK(SameBytes(a.mesh.vertices, b.mesh.vertices) && SameBytes(a.mesh.indices, b.mesh.indices));
    CHECK(SameBytes(a.mesh.edgeIndices, b.mesh.edgeIndices));
    CHECK(SameTags(a.mesh.faces, b.mesh.faces) && SameTags(a.mesh.edges, b.mesh.edges));
    for (size_t i = 0; i < a.mesh.faces.size() && i < b.mesh.faces.size(); ++i)
        CHECK(a.mesh.faces[i].firstVertex == b.mesh.faces[i].firstVertex && a.mesh.faces[i].vertexCount == b.mesh.faces[i].vertexCount);
    CHECK(a.mesh.faceTagNames == b.mesh.faceTagNames && a.mesh.edgeTagNames == b.mesh.edgeTagNames);
    CHECK(a.errors == b.errors);
    CHECK(std::memcmp(a.boundsMin, b.boundsMin, sizeof a.boundsMin) == 0 && std::memcmp(a.boundsMax, b.boundsMax, sizeof a.boundsMax) == 0);
    CHECK(a.tube.radius == b.tube.radius && a.tube.degree == b.tube.degree && a.tube.poles == b.tube.poles && a.tube.lengths == b.tube.lengths);
}

void testSame() {
    std::ifstream file(EXAMPLE);
    const std::string bracket{std::istreambuf_iterator<char>(file), {}};
    const char* const tube = R"({"operation": {"type": "Sweep", "pathType": "Spline", "radius": 2, "pathPoints": [[0,0,0],[0,20,10],[30,30,0]]}})";
    EvaluatorProcess evaluator(EVALUATOR);
    for (const std::string& graph : {bracket, std::string(tube), std::string(kBox)})
        checkSame(evaluator.evaluate(graph, "part", TessellationQuality::Preview()), EvaluateJson(graph, "part", TessellationQuality::Preview()));
    CHECK(evaluator.evaluate(tube, "part").tube.valid());
    // what is wrong with a graph is said as ever
    for (const char* wrong : {"{", R"({"operation": {"type": "MakeBox", "dx": 1}})"})
        CHECK(evaluator.evaluate(wrong, "part").errors == EvaluateJson(wrong, "part").errors);
}

void testLimits() {
    EvaluatorProcess evaluator(EVALUATOR);
    evaluator.limits = {0.5, 0};
    const EvalResult slow = evaluator.evaluate(kHeavy, "ball", kFinest);
    CHECK(!slow.ok() && Says(slow, "ball: stopped after 0.5 s"));
    CHECK(slow.evalMs < 5000);
    evaluator.limits = {60, uint64_t(256) << 20};
    const EvalResult large = evaluator.evaluate(kHeavy, "ball", kFinest);
    CHECK(!large.ok() && Says(large, "out of memory") && Says(large, "0.25 GB"));
    CHECK(evaluator.evaluate(kBox, "box").ok()); // the next is none the worse
}

void testCancel() {
    EvaluatorProcess evaluator(EVALUATOR, {60, 0});
    std::thread other([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        evaluator.cancel();
    });
    const EvalResult r = evaluator.evaluate(kHeavy, "ball", kFinest);
    other.join();
    CHECK(!r.ok() && Says(r, "cancelled"));
    CHECK(evaluator.evaluate(kBox, "box").ok());
}

void testCrash() {
    EvaluatorProcess crashing(CRASHING_EVALUATOR);
    for (int i = 0; i < 2; ++i) {
        const EvalResult r = crashing.evaluate(kBox, "box");
        CHECK(!r.ok() && Says(r, "box: the evaluator crashed: Segmentation fault"));
    }
    EvaluatorProcess missing("/no/such/evaluator");
    CHECK(Says(missing.evaluate(kBox, "box"), "did not start: No such file"));
}

} // namespace

int main() {
    testSame();
    testLimits();
    testCancel();
    testCrash();
    return Finish("CsgGraphEvaluatorProcessTest");
}
