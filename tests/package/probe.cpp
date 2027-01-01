#include <CsgGraph/Document.hpp>
#include <CsgGraph/EvaluatorProcess.hpp>
#include <CsgGraph/Hash.hpp>
#include <CsgGraph/Pieces.hpp>

#include <cstdio>
#include <format>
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
    // std::format here too, of another C++ library than the zip's: each must keep to its own
    std::string error;
    const auto document = csg::Document::Load(file, error);
    const std::string said = std::format("{} triangles in {} nodes, {:.1f} high, positions {:.16}, pieces' rules {:.16}",
                                         result.triangleCount(), document ? document->flatten().size() : 0,
                                         result.boundsMax[2] - result.boundsMin[2], csg::Sha256Hex(bytes), csg::PiecesRulesHash());
    std::printf("%s\n", said.c_str());
    if (!document || csg::EvaluateJson("{}", "empty").errors.empty())
        return 0;
    return result.ok() && result.errors.empty() && separate.ok() && separate.triangleCount() == result.triangleCount()
               ? result.triangleCount() : 0;
}
