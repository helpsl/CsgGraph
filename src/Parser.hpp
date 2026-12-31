#pragma once

// Internal header: it exposes OpenCASCADE types and therefore lives under src/,
// where they cannot escape the library. Consumers use CsgGraph/Evaluate.hpp.

#include <nlohmann/json.hpp>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Edge.hxx>
#include <BRepBuilderAPI_MakeShape.hxx>
#include <string>
#include <unordered_map>
#include <vector>

namespace csg {

struct ParserState {
    std::unordered_map<std::string, std::vector<TopoDS_Face>> faceTagMap;
    std::unordered_map<std::string, std::vector<TopoDS_Edge>> edgeTagMap;
    nlohmann::json library;
    std::vector<std::string> instantiationStack;
    // Diagnostics are collected rather than printed: an editing UI has to be able
    // to show why a graph failed, and stderr is not reachable from there.
    std::vector<std::string> errors;
    // The node being evaluated, as a JSON pointer ("/operation/tools/1"; a library
    // graph's from "/library/<name>"). Kept where an exception was thrown.
    std::string path;
    size_t located = 0; // errors before this one already name their node
};

// Names the node being evaluated at the end of each message it has added.
void LocateErrors(ParserState& state);

class Parser {
public:
    Parser();
    // at: where the node stands, below the one being evaluated ("/shapes/0").
    TopoDS_Shape EvaluateNode(const nlohmann::json& node, ParserState& state, const std::string& at);

private:
    TopoDS_Shape BuildNode(const nlohmann::json& node, ParserState& state);
    double GetParam(const nlohmann::json& val);
    // Maps every tagged face and edge through api. With input given, only tags
    // on input's sub-shapes are mapped; others belong to shapes the operation
    // never saw and are kept as they are.
    void UpdateTags(BRepBuilderAPI_MakeShape& api, ParserState& state, const TopoDS_Shape& input = {});
    std::vector<TopoDS_Edge> GetCommonEdges(const TopoDS_Face& f1, const TopoDS_Face& f2);
};

} // namespace csg
