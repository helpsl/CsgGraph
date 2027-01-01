#include <CsgGraph/EvaluatorProcess.hpp>
#include <CsgGraph/Hash.hpp>
#include <CsgGraph/Pieces.hpp>

#include <cstdio>
#include <fstream>
#include <iterator>
#include <string>

// Triangles in the graph's mesh, or 0 where anything was wrong with it, made here or by csg_evaluator.
extern "C" unsigned probe(const char* file, const char* evaluator)
{
    std::ifstream in(file);
    const std::string graph{std::istreambuf_iterator<char>(in), {}};
    const csg::EvalResult result = csg::EvaluateJson(graph, file);
    csg::EvaluatorProcess process(evaluator);
    const csg::EvalResult separate = process.evaluate(graph, file);
    for (const auto& error : separate.errors)
        std::fprintf(stderr, "csg_evaluator: %s\n", error.c_str());
    for (const auto& error : result.errors)
        std::fprintf(stderr, "%s\n", error.c_str());
    // (to compare machines by)
    std::string bytes;
    for (const csg::Vertex& v : result.mesh.vertices)
        bytes.append(reinterpret_cast<const char*>(v.position), sizeof v.position);
    std::printf("%u triangles, positions %.16s, pieces' rules %.16s\n", result.triangleCount(),
                csg::Sha256Hex(bytes).c_str(), csg::PiecesRulesHash().c_str());
    return result.ok() && result.errors.empty() && separate.ok() && separate.triangleCount() == result.triangleCount()
               ? result.triangleCount() : 0;
}
