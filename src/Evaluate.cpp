#include <CsgGraph/Design.hpp>
#include <CsgGraph/Evaluate.hpp>

#include "GraphValidation.hpp"
#include "Parser.hpp"
#include "Profile.hpp"
#include "ShapeChecks.hpp"
#include "Tessellate.hpp"

#include <Standard_Failure.hxx>
#include <chrono>
#include <cmath>
#include <format>
#include <fstream>

namespace csg {

namespace {

// Runs a parsed graph document through the evaluator and tessellator. Every
// OpenCASCADE failure mode is caught here: a graph being edited live must be able
// to be wrong without taking the process down.
EvalResult EvaluateDocument(const nlohmann::json& literal, const std::string& sourceName,
                            TessellationQuality quality) {
    EvalResult result;
    const auto start = std::chrono::steady_clock::now();

    // A parametric graph evaluates on its own, from its "parameters" defaults
    // (a host with a design resolves it against that first).
    nlohmann::json resolvedDocument;
    const std::string text = literal.dump();
    if (GraphHasExpressions(text)) {
        ResolvedGraph resolved = ResolveGraph(text, sourceName);
        if (!resolved.ok()) {
            result.errors = std::move(resolved.errors);
            return result;
        }
        resolvedDocument = nlohmann::json::parse(resolved.json);
    }
    const nlohmann::json& document = resolvedDocument.is_null() ? literal : resolvedDocument;

    // Structural validation first, and not merely as a courtesy: Parser reads a
    // node's required parameters unconditionally, so evaluating a graph that is
    // missing one aborts the process instead of failing.
    if (std::vector<std::string> problems = ValidateGraph(document); !problems.empty()) {
        for (auto& problem : problems)
            result.errors.push_back(std::format("{}: {}", sourceName, problem));
        return result;
    }

    ParserState state; // (out here: what it had found is reported too when an exception ends the evaluation)
    const auto failed = [&](const std::string& what) {
        LocateErrors(state);
        result.errors.insert(result.errors.end(), state.errors.begin(), state.errors.end());
        result.errors.push_back(state.path.empty() ? what : std::format("{} (at {})", what, state.path));
    };
    try {
        if (document.contains("library"))
            state.library = document["library"];

        Parser parser;
        TopoDS_Shape shape = parser.EvaluateNode(document["operation"], state, "/operation");
        result.errors = std::move(state.errors);
        state.errors.clear();
        state.located = 0;

        if (shape.IsNull()) {
            result.errors.push_back(std::format("{}: evaluation yielded a null shape", sourceName));
        } else {
            ShapeBounds(shape, result.boundsMin, result.boundsMax);
            if (quality.unifyFaces)
                shape = UnifyFaces(shape, state.faceTagMap, state.edgeTagMap);
            double angle = quality.angularDeflection;
            if (quality.smallAngle > 0 && quality.smallSize > 0) {
                const double dx = result.boundsMax[0] - result.boundsMin[0], dy = result.boundsMax[1] - result.boundsMin[1],
                             dz = result.boundsMax[2] - result.boundsMin[2];
                if (std::sqrt(dx * dx + dy * dy + dz * dz) < quality.smallSize)
                    angle = std::max(angle, quality.smallAngle);
            }
            result.mesh = TessellateShape(shape, TagMaps{state.faceTagMap, state.edgeTagMap},
                                          quality.linearDeflection, angle, quality.minSize, result.errors);
            if (IsAllSolid(shape))
                if (const std::string problem = CheckClosed(result.mesh); !problem.empty())
                    result.errors.push_back("Warning: Check: " + problem);
            std::string tubeError;
            if (!TubeOfSweep(document["operation"], result.tube, tubeError) && !tubeError.empty())
                result.errors.push_back(std::format("{}: {}", sourceName, tubeError));
        }
    } catch (const Standard_Failure& e) {
        failed(std::format("{}: OpenCASCADE error: {}", sourceName, e.GetMessageString()));
    } catch (const std::exception& e) {
        failed(std::format("{}: {}", sourceName, e.what()));
    } catch (...) {
        failed(std::format("{}: unknown error during evaluation", sourceName));
    }

    result.evalMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return result;
}

bool ReadDocument(const std::filesystem::path& graphPath, nlohmann::json& outDocument, std::string& outError) {
    std::ifstream file(graphPath);
    if (!file.is_open()) {
        outError = std::format("Failed to open graph file: {}", graphPath.string());
        return false;
    }
    try {
        file >> outDocument;
    } catch (const std::exception& e) {
        outError = std::format("Failed to parse {}: {}", graphPath.string(), e.what());
        return false;
    }
    return true;
}

} // namespace

EvalResult EvaluateFile(const std::filesystem::path& graphPath, TessellationQuality quality) {
    nlohmann::json document;
    std::string error;
    if (!ReadDocument(graphPath, document, error)) {
        EvalResult result;
        result.errors.push_back(std::move(error));
        return result;
    }
    return EvaluateDocument(document, graphPath.filename().string(), quality);
}

EvalResult EvaluateJson(std::string_view graphJson, const std::string& sourceName, TessellationQuality quality) {
    nlohmann::json document;
    try {
        document = nlohmann::json::parse(graphJson);
    } catch (const std::exception& e) {
        EvalResult result;
        result.errors.push_back(std::format("Failed to parse {}: {}", sourceName, e.what()));
        return result;
    }
    return EvaluateDocument(document, sourceName, quality);
}

} // namespace csg
