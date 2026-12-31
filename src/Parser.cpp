#include "Parser.hpp"
#include "GraphValidation.hpp"
#include "Profile.hpp"
#include "ShapeChecks.hpp"
#include <CsgGraph/Evaluate.hpp>
#include <BRepAdaptor_Curve.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <gp_Ax3.hxx>
#include <format>
#include <algorithm>
#include <numbers>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Curve.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <gp_Circ.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <gp_Ax1.hxx>
#include <gp_Pnt.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <Standard_Failure.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>

namespace csg {

Parser::Parser() {
}

namespace {

double Volume(const TopoDS_Shape& shape) {
    GProp_GProps props;
    BRepGProp::VolumeProperties(shape, props);
    return std::abs(props.Mass());
}

// Booleans on nearly touching or tangent solids (a sphere grazing a rounded
// box) can return an invalid solid that silently poisons every later
// operation. An invalid result is rebuilt once with a small fuzzy value, which
// merges such near-coincidences; if that still fails, the result is reported.
constexpr double kBooleanFuzzy = 1e-3; // model units (mm)

void BuildValidBoolean(BRepAlgoAPI_BooleanOperation& op, ParserState& state, const std::string& type) {
    // Leave the arguments untouched (by default OCCT may raise their
    // tolerances), so a retry starts from the same input and shapes shared
    // through library instances are never altered.
    op.SetNonDestructive(Standard_True);
    op.Build();
    if (!op.IsDone() || BRepCheck_Analyzer(op.Shape()).IsValid())
        return;
    op.SetFuzzyValue(kBooleanFuzzy);
    op.Build();
    if (op.IsDone() && !BRepCheck_Analyzer(op.Shape()).IsValid())
        state.errors.push_back("Warning: " + type + " produced an invalid solid");
}

// The result is used either way: a wrong part is seen, a missing one is not.
void ReportBoolean(ParserState& state, const std::string& type, BooleanKind kind, const std::vector<BooleanInput>& inputs,
                   const TopoDS_Shape& result) {
    for (const std::string& problem : CheckBoolean(kind, inputs, result))
        state.errors.push_back(std::format("{}{} came out wrong: {}", kCheckWarning, type, problem));
}

// The other operations' results, which nothing rebuilds: only reported.
void ReportInvalid(ParserState& state, const std::string& type, const TopoDS_Shape& result) {
    if (HasFault(result))
        state.errors.push_back(std::format("{}{} produced an invalid solid", kCheckWarning, type));
}

// A pattern's inputs: the shape itself and its copies.
std::vector<BooleanInput> PatternInputs(const TopoDS_Shape& shape, const TopTools_ListOfShape& copies) {
    std::vector<BooleanInput> inputs{{shape, "the shape"}};
    for (const TopoDS_Shape& copy : copies)
        inputs.push_back({copy, std::format("copy {}", inputs.size())});
    return inputs;
}

// A name as a step of a JSON pointer.
std::string PointerStep(const std::string& name) {
    std::string step = "/";
    for (const char c : name)
        step += c == '~' ? "~0" : c == '/' ? "~1" : std::string(1, c);
    return step;
}

template <typename Shape>
bool HasTag(const std::unordered_map<std::string, std::vector<Shape>>& tagMap, const std::string& tag) {
    auto it = tagMap.find(tag);
    return it != tagMap.end() && !it->second.empty();
}

// A target that names nothing used to be skipped silently, leaving the author to
// wonder why a fillet or shell did not happen.
void WarnUnmatched(ParserState& state, const std::string& type, const char* field, const std::string& tag,
                   const char* kind) {
    state.errors.push_back(std::format("Warning: {} {} '{}' matches no {}", type, field, tag, kind));
}

// The edges a Fillet or Chamfer acts on: its targetEdges tags plus any
// selectors (allEdges, edgesOfFaces, edgesBetween, edgesParallelTo), without
// duplicates. Seams of closed surfaces and degenerate edges are never chosen.
std::vector<TopoDS_Edge> SelectEdges(const nlohmann::json& node, const TopoDS_Shape& shape, ParserState& state,
                                     const std::string& type) {
    TopTools_IndexedDataMapOfShapeListOfShape facesOfEdge;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, facesOfEdge);
    TopTools_IndexedMapOfShape chosen;
    auto usable = [&](const TopoDS_Edge& e) {
        const int i = facesOfEdge.FindIndex(e);
        if (i == 0 || BRep_Tool::Degenerated(e))
            return false;
        for (const TopoDS_Shape& f : facesOfEdge(i))
            if (BRep_Tool::IsClosed(e, TopoDS::Face(f)))
                return false;
        return true;
    };
    auto choose = [&](const TopoDS_Edge& e) {
        if (usable(e)) {
            chosen.Add(e);
            return true;
        }
        return false;
    };
    auto faceSet = [&](const std::string& tag) {
        TopTools_IndexedMapOfShape faces;
        if (auto it = state.faceTagMap.find(tag); it != state.faceTagMap.end())
            for (const TopoDS_Face& f : it->second)
                faces.Add(f);
        return faces;
    };

    for (const auto& tg : node.value("targetEdges", nlohmann::json::array())) {
        const std::string t = tg.get<std::string>();
        bool any = false;
        if (auto it = state.edgeTagMap.find(t); it != state.edgeTagMap.end())
            for (const TopoDS_Edge& e : it->second)
                any |= choose(e);
        if (!any)
            WarnUnmatched(state, type, "targetEdges", t, "edge");
    }
    if (node.value("allEdges", false)) {
        bool any = false;
        for (int i = 1; i <= facesOfEdge.Extent(); ++i)
            any |= choose(TopoDS::Edge(facesOfEdge.FindKey(i)));
        if (!any)
            state.errors.push_back(std::format("Warning: {} allEdges found no edges", type));
    }
    for (const auto& tg : node.value("edgesOfFaces", nlohmann::json::array())) {
        const std::string t = tg.get<std::string>();
        bool any = false;
        const TopTools_IndexedMapOfShape faces = faceSet(t);
        for (int i = 1; i <= faces.Extent(); ++i)
            for (TopExp_Explorer ex(faces(i), TopAbs_EDGE); ex.More(); ex.Next())
                any |= choose(TopoDS::Edge(ex.Current()));
        if (!any)
            WarnUnmatched(state, type, "edgesOfFaces", t, "edge");
    }
    if (node.contains("edgesBetween")) {
        const auto& pair = node["edgesBetween"];
        const std::string a = pair[0].get<std::string>(), b = pair[1].get<std::string>();
        const TopTools_IndexedMapOfShape facesA = faceSet(a), facesB = faceSet(b);
        bool any = false;
        for (int i = 1; i <= facesOfEdge.Extent(); ++i) {
            bool inA = false, inB = false;
            for (const TopoDS_Shape& f : facesOfEdge(i)) {
                inA |= facesA.Contains(f);
                inB |= facesB.Contains(f);
            }
            if (inA && inB)
                any |= choose(TopoDS::Edge(facesOfEdge.FindKey(i)));
        }
        if (!any)
            WarnUnmatched(state, type, "edgesBetween", a + "/" + b, "edge");
    }
    if (node.contains("edgesParallelTo")) {
        const auto& d = node["edgesParallelTo"];
        const gp_Dir dir(d[0].get<double>(), d[1].get<double>(), d[2].get<double>());
        const double tolerance = node.value("parallelToleranceDegrees", 5.0) * std::numbers::pi / 180.0;
        bool any = false;
        for (int i = 1; i <= facesOfEdge.Extent(); ++i) {
            const TopoDS_Edge e = TopoDS::Edge(facesOfEdge.FindKey(i));
            BRepAdaptor_Curve curve(e);
            if (curve.GetType() != GeomAbs_Line)
                continue;
            const double angle = curve.Line().Direction().Angle(dir);
            if (angle <= tolerance || std::numbers::pi - angle <= tolerance)
                any |= choose(e);
        }
        if (!any)
            state.errors.push_back(std::format("Warning: {} edgesParallelTo matches no straight edge", type));
    }

    std::vector<TopoDS_Edge> edges;
    for (int i = 1; i <= chosen.Extent(); ++i)
        edges.push_back(TopoDS::Edge(chosen(i)));
    return edges;
}

// Pattern copies carry the original's tags: every tagged face or edge of the
// child that the copy contains is tagged the same in the copy.
void CopyTags(BRepBuilderAPI_Transform& copy, const TopoDS_Shape& child, ParserState& state,
              std::unordered_map<std::string, std::vector<TopoDS_Face>>& faces,
              std::unordered_map<std::string, std::vector<TopoDS_Edge>>& edges) {
    TopTools_IndexedMapOfShape childFaces, childEdges;
    TopExp::MapShapes(child, TopAbs_FACE, childFaces);
    TopExp::MapShapes(child, TopAbs_EDGE, childEdges);
    for (const auto& [tag, list] : state.faceTagMap)
        for (const TopoDS_Face& f : list)
            if (childFaces.Contains(f))
                faces[tag].push_back(TopoDS::Face(copy.ModifiedShape(f)));
    for (const auto& [tag, list] : state.edgeTagMap)
        for (const TopoDS_Edge& e : list)
            if (childEdges.Contains(e))
                edges[tag].push_back(TopoDS::Edge(copy.ModifiedShape(e)));
}

void MergeTags(ParserState& state, std::unordered_map<std::string, std::vector<TopoDS_Face>>& faces,
               std::unordered_map<std::string, std::vector<TopoDS_Edge>>& edges) {
    for (auto& [tag, list] : faces)
        state.faceTagMap[tag].insert(state.faceTagMap[tag].end(), list.begin(), list.end());
    for (auto& [tag, list] : edges)
        state.edgeTagMap[tag].insert(state.edgeTagMap[tag].end(), list.begin(), list.end());
}

// Applies a node's faceTags / edgeTags to the faces and edges its operation
// names itself (Top, Side, StartCap, ...).
void TagIntrinsic(const nlohmann::json& node, ParserState& state,
                  const std::unordered_map<std::string, std::vector<TopoDS_Face>>& faces,
                  const std::unordered_map<std::string, std::vector<TopoDS_Edge>>& edges) {
    if (node.contains("faceTags"))
        for (auto& [key, value] : node["faceTags"].items())
            if (auto it = faces.find(key); it != faces.end())
                for (const TopoDS_Face& f : it->second)
                    state.faceTagMap[value.get<std::string>()].push_back(f);
    if (node.contains("edgeTags"))
        for (auto& [key, value] : node["edgeTags"].items())
            if (auto it = edges.find(key); it != edges.end())
                for (const TopoDS_Edge& e : it->second)
                    state.edgeTagMap[value.get<std::string>()].push_back(e);
}

std::vector<TopoDS_Edge> EdgesOf(const TopoDS_Shape& face) {
    std::vector<TopoDS_Edge> edges;
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next())
        edges.push_back(TopoDS::Edge(ex.Current()));
    return edges;
}

// Faces of a swept/extruded/lofted solid other than its two ends.
std::vector<TopoDS_Face> SideFaces(const TopoDS_Shape& solid, const TopoDS_Shape& first, const TopoDS_Shape& last) {
    std::vector<TopoDS_Face> sides;
    for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next())
        if (!(!first.IsNull() && ex.Current().IsSame(first)) && !(!last.IsNull() && ex.Current().IsSame(last)))
            sides.push_back(TopoDS::Face(ex.Current()));
    return sides;
}

} // namespace

double Parser::GetParam(const nlohmann::json& val) {
    if (val.is_number()) {
        return val.get<double>();
    }
    return 0.0;
}

void Parser::UpdateTags(BRepBuilderAPI_MakeShape& api, ParserState& state, const TopoDS_Shape& input) {
    // Some algorithms (fillets among them) report shapes outside their input as deleted.
    TopTools_IndexedMapOfShape inputFaces, inputEdges;
    if (!input.IsNull()) {
        TopExp::MapShapes(input, TopAbs_FACE, inputFaces);
        TopExp::MapShapes(input, TopAbs_EDGE, inputEdges);
    }
    std::unordered_map<std::string, std::vector<TopoDS_Face>> newF;
    for (auto& [name, faces] : state.faceTagMap) {
        for (auto& f : faces) {
            if (!input.IsNull() && !f.IsNull() && !inputFaces.Contains(f)) {
                newF[name].push_back(f);
                continue;
            }
            try {
                if (f.IsNull() || api.IsDeleted(f)) continue;
                auto modified = api.Modified(f);
                if (!modified.IsEmpty()) {
                    for (auto it = modified.cbegin(); it != modified.cend(); ++it) {
                        if (it->ShapeType() == TopAbs_FACE) newF[name].push_back(TopoDS::Face(*it));
                    }
                } else {
                    auto generated = api.Generated(f);
                    if (!generated.IsEmpty()) {
                        for (auto it = generated.cbegin(); it != generated.cend(); ++it) {
                            if (it->ShapeType() == TopAbs_FACE) newF[name].push_back(TopoDS::Face(*it));
                        }
                    } else {
                        newF[name].push_back(f);
                    }
                }
            } catch (const Standard_Failure&) {
                // Shape makes no part of the arguments, so it is unchanged
                newF[name].push_back(f);
            }
        }
    }
    state.faceTagMap = newF;

    std::unordered_map<std::string, std::vector<TopoDS_Edge>> newE;
    for (auto& [name, edges] : state.edgeTagMap) {
        for (auto& e : edges) {
            if (!input.IsNull() && !e.IsNull() && !inputEdges.Contains(e)) {
                newE[name].push_back(e);
                continue;
            }
            try {
                if (e.IsNull() || api.IsDeleted(e)) continue;
                auto modified = api.Modified(e);
                if (!modified.IsEmpty()) {
                    for (auto it = modified.cbegin(); it != modified.cend(); ++it) {
                        if (it->ShapeType() == TopAbs_EDGE) newE[name].push_back(TopoDS::Edge(*it));
                    }
                } else {
                    auto generated = api.Generated(e);
                    if (!generated.IsEmpty()) {
                        for (auto it = generated.cbegin(); it != generated.cend(); ++it) {
                            if (it->ShapeType() == TopAbs_EDGE) newE[name].push_back(TopoDS::Edge(*it));
                        }
                    } else {
                        newE[name].push_back(e);
                    }
                }
            } catch (const Standard_Failure&) {
                // Shape makes no part of the arguments, so it is unchanged
                newE[name].push_back(e);
            }
        }
    }
    state.edgeTagMap = newE;
}

std::vector<TopoDS_Edge> Parser::GetCommonEdges(const TopoDS_Face& f1, const TopoDS_Face& f2) {
    std::vector<TopoDS_Edge> common;
    if (f1.IsNull() || f2.IsNull()) return common;
    TopExp_Explorer exp1(f1, TopAbs_EDGE);
    while (exp1.More()) {
        TopoDS_Edge e1 = TopoDS::Edge(exp1.Current());
        TopExp_Explorer exp2(f2, TopAbs_EDGE);
        while (exp2.More()) {
            TopoDS_Edge e2 = TopoDS::Edge(exp2.Current());
            if (e1.IsSame(e2)) {
                common.push_back(e1);
                break;
            }
            exp2.Next();
        }
        exp1.Next();
    }
    return common;
}

void LocateErrors(ParserState& state) {
    for (; state.located < state.errors.size(); ++state.located) {
        std::string& message = state.errors[state.located];
        // (Hosts match this one whole: parts made of separate solids on purpose.)
        if (!state.path.empty() && message.find(" separate solids; ") == std::string::npos)
            message += std::format(" (at {})", state.path);
    }
}

TopoDS_Shape Parser::EvaluateNode(const nlohmann::json& node, ParserState& state, const std::string& at) {
    LocateErrors(state); // what the parent has said so far
    const std::string parent = state.path;
    // A library graph is named by itself, wherever it is used.
    state.path = at.starts_with("/library/") ? at : parent + at;
    TopoDS_Shape shape = BuildNode(node, state);
    LocateErrors(state);
    state.path = parent; // (not restored by an exception: it says where)
    return shape;
}

TopoDS_Shape Parser::BuildNode(const nlohmann::json& node, ParserState& state) {
    std::string type = node.value("type", "Unknown");
    TopoDS_Shape resultShape;
    
    auto applyBooleanTags = [&](BRepAlgoAPI_BooleanOperation& cutter) {
        if (!cutter.IsDone()) return;
        if (node.contains("intersectionEdgeTags")) {
            for (const auto& tagDef : node["intersectionEdgeTags"]) {
                std::string tFace = tagDef.value("touchingFaceTag", "");
                std::string tEdge = tagDef.value("assignEdgeTag", "");
                if (!HasTag(state.faceTagMap, tFace))
                    WarnUnmatched(state, type, "intersectionEdgeTags touchingFaceTag", tFace, "face");
                if (state.faceTagMap.count(tFace)) {
                    for (auto& touching : state.faceTagMap[tFace]) {
                        TopTools_MapOfShape modifiedFacesEdges;
                        auto modified = cutter.Modified(touching);
                        for (auto it = modified.cbegin(); it != modified.cend(); ++it) {
                            TopExp_Explorer expF(*it, TopAbs_EDGE);
                            while(expF.More()) {
                                modifiedFacesEdges.Add(expF.Current());
                                expF.Next();
                            }
                        }
                        auto sectionEdges = cutter.SectionEdges();
                        for (auto it = sectionEdges.cbegin(); it != sectionEdges.cend(); ++it) {
                            if (modifiedFacesEdges.Contains(*it)) {
                                state.edgeTagMap[tEdge].push_back(TopoDS::Edge(*it));
                            }
                        }
                    }
                }
            }
        }
        UpdateTags(cutter, state);
        if (node.contains("intersectionFaceTags")) {
            for (const auto& tagDef : node["intersectionFaceTags"]) {
                std::string src = tagDef.value("sourceFaceTag", "");
                std::string assign = tagDef.value("assignFaceTag", "");
                if (!HasTag(state.faceTagMap, src)) {
                    WarnUnmatched(state, type, "intersectionFaceTags sourceFaceTag", src, "face");
                } else if (src != assign) {
                    const std::vector<TopoDS_Face> faces = state.faceTagMap[src];
                    auto& target = state.faceTagMap[assign];
                    target.insert(target.end(), faces.begin(), faces.end());
                }
            }
        }
    };
    
    if (type == "MakeBox") {
        double dx = GetParam(node["dx"]);
        double dy = GetParam(node["dy"]);
        double dz = GetParam(node["dz"]);
        BRepPrimAPI_MakeBox boxMaker(dx, dy, dz);
        boxMaker.Build();
        if (!boxMaker.IsDone()) {
            state.errors.push_back(std::format("Error: MakeBox API failed. dx={} dy={} dz={}", dx, dy, dz));
        } else {
            resultShape = boxMaker.Shape();
        }
        if (!resultShape.IsNull()) {
            std::unordered_map<std::string, TopoDS_Face> localFaces;
            localFaces["Top"] = TopoDS::Face(boxMaker.TopFace());
            localFaces["Bottom"] = TopoDS::Face(boxMaker.BottomFace());
            localFaces["Back"] = TopoDS::Face(boxMaker.BackFace());
            localFaces["Front"] = TopoDS::Face(boxMaker.FrontFace());
            localFaces["Left"] = TopoDS::Face(boxMaker.LeftFace());
            localFaces["Right"] = TopoDS::Face(boxMaker.RightFace());

            if (node.contains("faceTags")) {
                for (auto& [tagKey, tagVal] : node["faceTags"].items()) {
                    if (localFaces.count(tagKey)) state.faceTagMap[tagVal.get<std::string>()].push_back(localFaces[tagKey]);
                }
            }
            if (node.contains("edgeTags")) {
                for (auto& [tagKey, tagVal] : node["edgeTags"].items()) {
                    auto delim = tagKey.find('_');
                    if (delim != std::string::npos) {
                        std::string fA = tagKey.substr(0, delim);
                        std::string fB = tagKey.substr(delim+1);
                        if (localFaces.count(fA) && localFaces.count(fB)) {
                            auto edges = GetCommonEdges(localFaces[fA], localFaces[fB]);
                            for (auto& e : edges) state.edgeTagMap[tagVal.get<std::string>()].push_back(e);
                        }
                    }
                }
            }
        }
    } else if (type == "MakeCylinder") {
        double r = GetParam(node["radius"]);
        double h = GetParam(node["height"]);
        BRepPrimAPI_MakeCylinder cylMaker(r, h);
        cylMaker.Build();
        if (!cylMaker.IsDone()) {
            state.errors.push_back(std::format("Error: MakeCylinder API failed. r={} h={}", r, h));
        } else {
            resultShape = cylMaker.Shape();
        }
        if (!resultShape.IsNull()) {
            std::unordered_map<std::string, TopoDS_Face> localFaces;
            localFaces["Lateral"] = TopoDS::Face(cylMaker.Cylinder().LateralFace());
            localFaces["TopCap"] = TopoDS::Face(cylMaker.Cylinder().TopFace());
            localFaces["BottomCap"] = TopoDS::Face(cylMaker.Cylinder().BottomFace());

            if (node.contains("faceTags")) {
                for (auto& [tagKey, tagVal] : node["faceTags"].items()) {
                    if (localFaces.count(tagKey)) state.faceTagMap[tagVal.get<std::string>()].push_back(localFaces[tagKey]);
                }
            }
            if (node.contains("edgeTags")) {
                for (auto& [tagKey, tagVal] : node["edgeTags"].items()) {
                    if (tagKey == "TopCap_Edge" && localFaces.count("TopCap")) {
                        auto edges = GetCommonEdges(localFaces["TopCap"], localFaces["Lateral"]);
                        for (auto& e : edges) state.edgeTagMap[tagVal.get<std::string>()].push_back(e);
                    } else if (tagKey == "BottomCap_Edge" && localFaces.count("BottomCap")) {
                        auto edges = GetCommonEdges(localFaces["BottomCap"], localFaces["Lateral"]);
                        for (auto& e : edges) state.edgeTagMap[tagVal.get<std::string>()].push_back(e);
                    }
                }
            }
        }
    } else if (type == "MakeSphere") {
        double r = GetParam(node["radius"]);
        BRepPrimAPI_MakeSphere sphMaker(r);
        sphMaker.Build();
        if (!sphMaker.IsDone()) {
            state.errors.emplace_back("Error: MakeSphere API failed");
        } else {
            resultShape = sphMaker.Shape();
        }
        if (!resultShape.IsNull()) {
            std::unordered_map<std::string, TopoDS_Face> localFaces;
            TopExp_Explorer expF(resultShape, TopAbs_FACE);
            if (expF.More()) localFaces["Surface"] = TopoDS::Face(expF.Current());

            if (node.contains("faceTags")) {
                for (auto& [tagKey, tagVal] : node["faceTags"].items()) {
                    if (localFaces.count(tagKey)) state.faceTagMap[tagVal.get<std::string>()].push_back(localFaces[tagKey]);
                }
            }
        }
    } else if (type == "MakeCone") {
        double r1 = GetParam(node["bottomRadius"]);
        double r2 = GetParam(node["topRadius"]);
        double h = GetParam(node["height"]);
        BRepPrimAPI_MakeCone coneMaker(r1, r2, h);
        coneMaker.Build();
        if (!coneMaker.IsDone()) {
            state.errors.emplace_back("Error: MakeCone API failed");
        } else {
            resultShape = coneMaker.Shape();
        }
        if (!resultShape.IsNull()) {
            std::unordered_map<std::string, TopoDS_Face> localFaces;
            localFaces["Lateral"] = TopoDS::Face(coneMaker.Cone().LateralFace());
            // A pointed end has no cap; asking OpenCASCADE for it throws.
            if (r2 > 0.0)
                localFaces["TopCap"] = TopoDS::Face(coneMaker.Cone().TopFace());
            if (r1 > 0.0)
                localFaces["BottomCap"] = TopoDS::Face(coneMaker.Cone().BottomFace());

            if (node.contains("faceTags")) {
                for (auto& [tagKey, tagVal] : node["faceTags"].items()) {
                    if (localFaces.count(tagKey)) state.faceTagMap[tagVal.get<std::string>()].push_back(localFaces[tagKey]);
                }
            }
            if (node.contains("edgeTags")) {
                for (auto& [tagKey, tagVal] : node["edgeTags"].items()) {
                    if (tagKey == "TopCap_Edge" && localFaces.count("TopCap")) {
                        auto edges = GetCommonEdges(localFaces["TopCap"], localFaces["Lateral"]);
                        for (auto& e : edges) state.edgeTagMap[tagVal.get<std::string>()].push_back(e);
                    } else if (tagKey == "BottomCap_Edge" && localFaces.count("BottomCap")) {
                        auto edges = GetCommonEdges(localFaces["BottomCap"], localFaces["Lateral"]);
                        for (auto& e : edges) state.edgeTagMap[tagVal.get<std::string>()].push_back(e);
                    }
                }
            }
        }
    } else if (type == "MakeWedge") {
        double dx = GetParam(node["dx"]);
        double dy = GetParam(node["dy"]);
        double dz = GetParam(node["dz"]);
        double xmin = GetParam(node["xmin"]);
        double xmax = GetParam(node["xmax"]);
        double zmin = GetParam(node["zmin"]);
        double zmax = GetParam(node["zmax"]);
        BRepPrimAPI_MakeWedge wedgeMaker(dx, dy, dz, xmin, zmin, xmax, zmax);
        wedgeMaker.Build();
        if (!wedgeMaker.IsDone()) {
            state.errors.emplace_back("Error: MakeWedge API failed");
        } else {
            resultShape = wedgeMaker.Shape();
        }
    } else if (type == "MakeTorus") {
        double r1 = GetParam(node["majorRadius"]);
        double r2 = GetParam(node["minorRadius"]);
        BRepPrimAPI_MakeTorus torusMaker(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), r1, r2);
        torusMaker.Build();
        if (!torusMaker.IsDone()) {
            state.errors.emplace_back("Error: MakeTorus API failed");
        } else {
            resultShape = torusMaker.Shape();
        }
        if (!resultShape.IsNull()) {
            std::unordered_map<std::string, TopoDS_Face> localFaces;
            TopExp_Explorer expF(resultShape, TopAbs_FACE);
            if (expF.More()) localFaces["Surface"] = TopoDS::Face(expF.Current());

            if (node.contains("faceTags")) {
                for (auto& [tagKey, tagVal] : node["faceTags"].items()) {
                    if (localFaces.count(tagKey)) state.faceTagMap[tagVal.get<std::string>()].push_back(localFaces[tagKey]);
                }
            }
        }
    } else if (type == "MakePolygonPrism") {
        double height = GetParam(node["height"]);
        auto points = node["points"];
        BRepBuilderAPI_MakePolygon polyMaker;
        if (points.is_array() && points.size() >= 3) {
            for (auto& pt : points) {
                if (pt.is_array() && pt.size() >= 2) {
                    polyMaker.Add(gp_Pnt(GetParam(pt[0]), GetParam(pt[1]), 0.0));
                }
            }
            polyMaker.Close();
            if (polyMaker.IsDone()) {
                BRepBuilderAPI_MakeFace faceMaker(polyMaker.Wire());
                if (faceMaker.IsDone()) {
                    BRepPrimAPI_MakePrism prismMaker(faceMaker.Face(), gp_Vec(0, 0, height));
                    prismMaker.Build();
                    if (prismMaker.IsDone()) resultShape = prismMaker.Shape();
                }
            }
        }
        if (resultShape.IsNull()) state.errors.emplace_back("Error: MakePolygonPrism API failed");
    } else if (type == "MakePipe") {
        auto pathPoints = node["pathPoints"];
        double radius = GetParam(node["radius"]);
        std::string pathType = node.value("pathType", "Linear");
        
        if (pathPoints.is_array() && pathPoints.size() >= 2) {
            std::vector<gp_Pnt> points;
            for (auto& pt : pathPoints) {
                if (pt.is_array() && pt.size() >= 3) {
                    points.push_back(gp_Pnt(GetParam(pt[0]), GetParam(pt[1]), GetParam(pt[2])));
                }
            }
            
            if (points.size() >= 2) {
                TopoDS_Wire spine;
                bool spineOk = false;
                
                if (pathType == "Spline" && points.size() >= 2) {
                    TColgp_Array1OfPnt pntArray(1, (Standard_Integer)points.size());
                    for (size_t i = 0; i < points.size(); ++i) {
                        pntArray.SetValue((Standard_Integer)(i + 1), points[i]);
                    }
                    GeomAPI_PointsToBSpline splineMaker(pntArray);
                    if (splineMaker.IsDone()) {
                        BRepBuilderAPI_MakeEdge edgeMaker(splineMaker.Curve());
                        if (edgeMaker.IsDone()) {
                            BRepBuilderAPI_MakeWire wireMaker(edgeMaker.Edge());
                            if (wireMaker.IsDone()) {
                                spine = wireMaker.Wire();
                                spineOk = true;
                            }
                        }
                    }
                } else {
                    BRepBuilderAPI_MakePolygon pathMaker;
                    for (auto& p : points) pathMaker.Add(p);
                    pathMaker.Build();
                    if (pathMaker.IsDone()) {
                        spine = pathMaker.Wire();
                        spineOk = true;
                    }
                }
                
                gp_Vec dirVec(points[0], points[1]);
                if (spineOk && dirVec.Magnitude() > 1e-6) {
                    gp_Dir dir(dirVec);
                    gp_Circ circle(gp_Ax2(points[0], dir), radius);
                    BRepBuilderAPI_MakeEdge edgeMaker(circle);
                    BRepBuilderAPI_MakeWire wireMaker(edgeMaker.Edge());
                    BRepBuilderAPI_MakeFace faceMaker(wireMaker.Wire());
                    
                    BRepOffsetAPI_MakePipe pipeMaker(spine, faceMaker.Face());
                    pipeMaker.Build();
                    if (!pipeMaker.IsDone()) {
                        state.errors.emplace_back("Error: MakePipe API failed");
                    } else {
                        resultShape = pipeMaker.Shape();
                        std::unordered_map<std::string, std::vector<TopoDS_Face>> localFaces;
                        TopoDS_Shape startCap = pipeMaker.FirstShape();
                        TopoDS_Shape endCap = pipeMaker.LastShape();
                        
                        if (!startCap.IsNull() && startCap.ShapeType() == TopAbs_FACE) {
                            localFaces["StartCap"].push_back(TopoDS::Face(startCap));
                        }
                        if (!endCap.IsNull() && endCap.ShapeType() == TopAbs_FACE) {
                            localFaces["EndCap"].push_back(TopoDS::Face(endCap));
                        }
                        
                        TopExp_Explorer expF(resultShape, TopAbs_FACE);
                        while (expF.More()) {
                            TopoDS_Face f = TopoDS::Face(expF.Current());
                            bool isCap = false;
                            if (!startCap.IsNull() && f.IsSame(startCap)) isCap = true;
                            if (!endCap.IsNull() && f.IsSame(endCap)) isCap = true;
                            if (!isCap) localFaces["Lateral"].push_back(f);
                            expF.Next();
                        }
                        
                        if (node.contains("faceTags")) {
                            for (auto& [tagKey, tagVal] : node["faceTags"].items()) {
                                if (localFaces.count(tagKey)) {
                                    for (auto& f : localFaces[tagKey]) state.faceTagMap[tagVal.get<std::string>()].push_back(f);
                                }
                            }
                        }
                        if (node.contains("edgeTags")) {
                            for (auto& [tagKey, tagVal] : node["edgeTags"].items()) {
                                if (tagKey == "StartCap_Edge" && localFaces.count("StartCap") && localFaces.count("Lateral")) {
                                    for (auto& latFace : localFaces["Lateral"]) {
                                        auto edges = GetCommonEdges(localFaces["StartCap"][0], latFace);
                                        for (auto& e : edges) state.edgeTagMap[tagVal.get<std::string>()].push_back(e);
                                    }
                                } else if (tagKey == "EndCap_Edge" && localFaces.count("EndCap") && localFaces.count("Lateral")) {
                                    for (auto& latFace : localFaces["Lateral"]) {
                                        auto edges = GetCommonEdges(localFaces["EndCap"][0], latFace);
                                        for (auto& e : edges) state.edgeTagMap[tagVal.get<std::string>()].push_back(e);
                                    }
                                }
                            }
                        }
                    }
                } else {
                    state.errors.emplace_back("Error: MakePipe path generation failed or vector magnitude too low");
                }
            }
        }
    } else if (type == "Fuse") {
        auto shapes = node["shapes"];
        if (shapes.size() > 0) {
            // Every child is fused in a single boolean pass. Fusing them one at a
            // time re-processed the accumulated result each step, which is
            // quadratic in the boolean cost and dominated evaluation for graphs
            // that union many interfering solids.
            resultShape = EvaluateNode(shapes[0], state, "/shapes/0");
            if (shapes.size() > 1) {
                std::vector<BooleanInput> inputs{{resultShape, "shapes/0"}};
                TopTools_ListOfShape arguments, tools;
                arguments.Append(resultShape);
                for (size_t i = 1; i < shapes.size(); ++i) {
                    inputs.push_back({EvaluateNode(shapes[i], state, std::format("/shapes/{}", i)), std::format("shapes/{}", i)});
                    tools.Append(inputs.back().shape);
                }

                BRepAlgoAPI_Fuse fuseAPI;
                fuseAPI.SetArguments(arguments);
                fuseAPI.SetTools(tools);
                fuseAPI.SetRunParallel(Standard_True);
                BuildValidBoolean(fuseAPI, state, "Fuse");
                if (!fuseAPI.IsDone()) {
                    state.errors.emplace_back("Error: Fuse API failed");
                } else {
                    resultShape = fuseAPI.Shape();
                    applyBooleanTags(fuseAPI);
                    ReportBoolean(state, type, BooleanKind::Fuse, inputs, resultShape);
                    // A fuse makes one continuous solid; separate pieces mean a
                    // shape does not reach the rest (a floating feature).
                    int solids = 0;
                    for (TopExp_Explorer e(resultShape, TopAbs_SOLID); e.More(); e.Next())
                        ++solids;
                    // ("separate": true says they are meant to be: a joint's bolts drawn apart)
                    if (solids > 1 && !node.value("separate", false))
                        state.errors.push_back(std::format(
                            "Warning: Fuse left {} separate solids; a shape does not touch the rest", solids));
                }
            }
        }
    } else if (type == "Common") {
        auto shapes = node["shapes"];
        if (shapes.size() > 0) {
            resultShape = EvaluateNode(shapes[0], state, "/shapes/0");
            std::vector<BooleanInput> inputs{{resultShape, "shapes/0"}};
            bool made = shapes.size() > 1;
            for (size_t i = 1; i < shapes.size(); ++i) {
                inputs.push_back({EvaluateNode(shapes[i], state, std::format("/shapes/{}", i)), std::format("shapes/{}", i)});
                BRepAlgoAPI_Common commonAPI(resultShape, inputs.back().shape);
                BuildValidBoolean(commonAPI, state, "Common");
                if (!commonAPI.IsDone()) {
                    state.errors.emplace_back("Error: Common API failed");
                    made = false;
                } else {
                    resultShape = commonAPI.Shape();
                    if (i == shapes.size() - 1) {
                        applyBooleanTags(commonAPI);
                    } else {
                        UpdateTags(commonAPI, state);
                    }
                }
            }
            if (made)
                ReportBoolean(state, type, BooleanKind::Common, inputs, resultShape);
        }
    } else if (type == "Cut") {
        auto objects = node["objects"];
        auto tools = node["tools"];
        if (objects.size() > 0 && tools.size() > 0) {
            // The result is checked against the shapes as they were given, so what
            // fusing the objects or the tools loses on the way is found too.
            std::vector<BooleanInput> inputs;
            bool made = true;
            resultShape = EvaluateNode(objects[0], state, "/objects/0");
            inputs.push_back({resultShape, "objects/0"});
            for (size_t i = 1; i < objects.size(); ++i) {
                inputs.push_back({EvaluateNode(objects[i], state, std::format("/objects/{}", i)), std::format("objects/{}", i)});
                BRepAlgoAPI_Fuse fuseAPI(resultShape, inputs.back().shape);
                BuildValidBoolean(fuseAPI, state, "Fuse");
                if (!fuseAPI.IsDone()) {
                    state.errors.emplace_back("Error: Fuse API failed in Cut (objects)");
                    made = false;
                } else {
                    resultShape = fuseAPI.Shape();
                    UpdateTags(fuseAPI, state);
                }
            }
            TopoDS_Shape toolShape = EvaluateNode(tools[0], state, "/tools/0");
            inputs.push_back({toolShape, "tools/0", true});
            for (size_t i = 1; i < tools.size(); ++i) {
                inputs.push_back({EvaluateNode(tools[i], state, std::format("/tools/{}", i)), std::format("tools/{}", i), true});
                BRepAlgoAPI_Fuse fuseAPI(toolShape, inputs.back().shape);
                BuildValidBoolean(fuseAPI, state, "Fuse");
                if (!fuseAPI.IsDone()) {
                    state.errors.emplace_back("Error: Fuse API failed in Cut (tools)");
                    made = false;
                } else {
                    toolShape = fuseAPI.Shape();
                    UpdateTags(fuseAPI, state);
                }
            }
            BRepAlgoAPI_Cut cutter(resultShape, toolShape);
            BuildValidBoolean(cutter, state, "Cut");
            if (!cutter.IsDone()) {
                state.errors.emplace_back("Error: Cut API failed");
            } else {
                resultShape = cutter.Shape();
                applyBooleanTags(cutter);
                if (made)
                    ReportBoolean(state, type, BooleanKind::Cut, inputs, resultShape);
            }
        }
    } else if (type == "Fillet") {
        TopoDS_Shape child = EvaluateNode(node["shape"], state, "/shape");
        double r = GetParam(node["radius"]);
        BRepFilletAPI_MakeFillet mkFillet(child);
        const std::vector<TopoDS_Edge> targetedEdges = SelectEdges(node, child, state, type);
        for (const TopoDS_Edge& e : targetedEdges)
            mkFillet.Add(r, e);
        const bool hasEdges = !targetedEdges.empty();
        if (hasEdges) {
            try {
                mkFillet.Build();
                if (mkFillet.IsDone()) {
                    resultShape = mkFillet.Shape();
                    ReportInvalid(state, type, resultShape);
                    UpdateTags(mkFillet, state, child);
                    for (auto& e : targetedEdges) {
                        auto gen = mkFillet.Generated(e);
                        for (auto it = gen.cbegin(); it != gen.cend(); ++it) {
                            state.faceTagMap["Generated"].push_back(TopoDS::Face(*it));
                        }
                    }
                } else {
                    state.errors.emplace_back("Error: Fillet API failed");
                    resultShape = child;
                }
            } catch (const Standard_Failure& f) {
                state.errors.push_back(std::string("Standard_Failure caught in Fillet. Detail: ") + f.GetMessageString());
                resultShape = child;
            } catch (const std::exception& e) {
                state.errors.push_back(std::string("std::exception caught in Fillet: ") + e.what());
                resultShape = child;
            }
        } else {
            resultShape = child;
        }
    } else if (type == "Chamfer") {
        TopoDS_Shape child = EvaluateNode(node["shape"], state, "/shape");
        double dist = GetParam(node["distance"]);
        BRepFilletAPI_MakeChamfer mkChamfer(child);
        const std::vector<TopoDS_Edge> targetedEdges = SelectEdges(node, child, state, type);
        for (const TopoDS_Edge& e : targetedEdges)
            mkChamfer.Add(dist, e);
        const bool hasEdges = !targetedEdges.empty();
        if (hasEdges) {
            mkChamfer.Build();
            if (mkChamfer.IsDone()) {
                resultShape = mkChamfer.Shape();
                ReportInvalid(state, type, resultShape);
                UpdateTags(mkChamfer, state, child);
                for (auto& e : targetedEdges) {
                    auto gen = mkChamfer.Generated(e);
                    for (auto it = gen.cbegin(); it != gen.cend(); ++it) {
                        state.faceTagMap["Generated"].push_back(TopoDS::Face(*it));
                    }
                }
            } else {
                state.errors.emplace_back("Error: Chamfer API failed");
                resultShape = child;
            }
        } else {
            resultShape = child;
        }
    } else if (type == "MakeShell") {
        TopoDS_Shape child = EvaluateNode(node["shape"], state, "/shape");
        double thickness = GetParam(node["thickness"]);
        TopTools_ListOfShape facesToRemove;
        if (node.contains("facesToRemove")) {
            for (auto& tagVal : node["facesToRemove"]) {
                std::string t = tagVal.get<std::string>();
                if (!HasTag(state.faceTagMap, t))
                    WarnUnmatched(state, type, "facesToRemove", t, "face");
                if (state.faceTagMap.count(t)) {
                    for(auto& f : state.faceTagMap[t]) {
                        facesToRemove.Append(f);
                    }
                }
            }
        }
        // Booleans return their solid wrapped in a compound; the thick-solid
        // algorithm then reports success without hollowing anything.
        TopoDS_Shape solid = child;
        if (child.ShapeType() == TopAbs_COMPOUND) {
            TopExp_Explorer solids(child, TopAbs_SOLID);
            if (solids.More()) {
                solid = solids.Current();
                solids.Next();
                if (solids.More())
                    solid = child; // several solids: leave it to the algorithm
            }
        }
        BRepOffsetAPI_MakeThickSolid mkShell;
        mkShell.MakeThickSolidByJoin(solid, facesToRemove, thickness, 1.e-3);
        if (mkShell.IsDone() && Volume(mkShell.Shape()) < Volume(solid) - 1e-9) {
            resultShape = mkShell.Shape();
            ReportInvalid(state, type, resultShape);
            UpdateTags(mkShell, state, solid);
        } else if (mkShell.IsDone() && thickness > 0 && Volume(mkShell.Shape()) > Volume(solid)) {
            ReportInvalid(state, type, mkShell.Shape());
            resultShape = mkShell.Shape(); // grown outward: the walls lie outside the original
            UpdateTags(mkShell, state, solid);
        } else {
            state.errors.emplace_back(mkShell.IsDone() ? "Error: MakeShell did not hollow the solid"
                                                       : "Error: MakeThickSolid API failed");
            resultShape = child;
        }
    } else if (type == "MakeOffset") {
        TopoDS_Shape child = EvaluateNode(node["shape"], state, "/shape");
        double offsetDistance = GetParam(node["offsetDistance"]);
        BRepOffsetAPI_MakeOffsetShape offsetMaker;
        offsetMaker.PerformByJoin(child, offsetDistance, 1.e-3);
        if (offsetMaker.IsDone()) { resultShape = offsetMaker.Shape(); ReportInvalid(state, type, resultShape); UpdateTags(offsetMaker, state, child); }
        else { state.errors.emplace_back("Error: MakeOffset API failed"); resultShape = child; }
    } else if (type == "Mirror") {
        TopoDS_Shape child = EvaluateNode(node["shape"], state, "/shape");
        auto pOrig = node["planeOrigin"];
        auto pNorm = node["planeNormal"];
        if (pOrig.is_array() && pNorm.is_array() && pOrig.size()>=3 && pNorm.size()>=3) {
            gp_Pnt pt(GetParam(pOrig[0]), GetParam(pOrig[1]), GetParam(pOrig[2]));
            gp_Dir dir(GetParam(pNorm[0]), GetParam(pNorm[1]), GetParam(pNorm[2]));
            gp_Trsf trsf;
            trsf.SetMirror(gp_Ax2(pt, dir));
            BRepBuilderAPI_Transform trsfAPI(child, trsf, true);
            trsfAPI.Build();
            if (trsfAPI.IsDone()) { resultShape = trsfAPI.Shape(); UpdateTags(trsfAPI, state, child); }
            else { state.errors.emplace_back("Error: Mirror API failed"); resultShape = child; }
        } else {
            resultShape = child;
        }
    } else if (type == "LinearPattern") {
        TopoDS_Shape child = EvaluateNode(node["shape"], state, "/shape");
        int count = node.value("count", 1);
        auto step = node["stepOffset"];
        if (step.is_array() && step.size() >= 3 && count > 0) {
            gp_Vec stepVec(GetParam(step[0]), GetParam(step[1]), GetParam(step[2]));
            resultShape = child;
            // All copies are unioned in one boolean pass rather than fused in
            // sequence; with interfering instances the sequential form costs
            // orders of magnitude more.
            TopTools_ListOfShape copies;
            std::unordered_map<std::string, std::vector<TopoDS_Face>> copiedFaces;
            std::unordered_map<std::string, std::vector<TopoDS_Edge>> copiedEdges;
            for (int i = 1; i < count; ++i) {
                gp_Trsf trsf;
                trsf.SetTranslationPart(stepVec * i);
                BRepBuilderAPI_Transform trsfAPI(child, trsf, true);
                if (trsfAPI.IsDone()) {
                    copies.Append(trsfAPI.Shape());
                    CopyTags(trsfAPI, child, state, copiedFaces, copiedEdges);
                }
            }
            MergeTags(state, copiedFaces, copiedEdges);
            if (!copies.IsEmpty()) {
                TopTools_ListOfShape arguments;
                arguments.Append(resultShape);
                BRepAlgoAPI_Fuse fuseAPI;
                fuseAPI.SetArguments(arguments);
                fuseAPI.SetTools(copies);
                fuseAPI.SetRunParallel(Standard_True);
                BuildValidBoolean(fuseAPI, state, "Fuse");
                if (fuseAPI.IsDone()) {
                    resultShape = fuseAPI.Shape();
                    UpdateTags(fuseAPI, state);
                    ReportBoolean(state, type, BooleanKind::Fuse, PatternInputs(child, copies), resultShape);
                } else {
                    state.errors.emplace_back("Error: LinearPattern fuse failed");
                }
            }
        } else { resultShape = child; }
    } else if (type == "CircularPattern") {
        TopoDS_Shape child = EvaluateNode(node["shape"], state, "/shape");
        int count = node.value("count", 1);
        auto axisOrigin = node["axisOrigin"];
        auto axisDir = node["axisDirection"];
        double angleDegrees = GetParam(node["angleDegrees"]);
        
        if (axisOrigin.is_array() && axisDir.is_array() && axisOrigin.size()>=3 && axisDir.size()>=3 && count > 0) {
            gp_Pnt pt(GetParam(axisOrigin[0]), GetParam(axisOrigin[1]), GetParam(axisOrigin[2]));
            gp_Dir dir(GetParam(axisDir[0]), GetParam(axisDir[1]), GetParam(axisDir[2]));
            gp_Ax1 axis(pt, dir);
            resultShape = child;
            double stepAngle = (angleDegrees * std::numbers::pi / 180.0) / count;
            // One boolean pass over every copy, as for LinearPattern.
            TopTools_ListOfShape copies;
            std::unordered_map<std::string, std::vector<TopoDS_Face>> copiedFaces;
            std::unordered_map<std::string, std::vector<TopoDS_Edge>> copiedEdges;
            for (int i = 1; i < count; ++i) {
                gp_Trsf trsf;
                trsf.SetRotation(axis, stepAngle * i);
                BRepBuilderAPI_Transform trsfAPI(child, trsf, true);
                if (trsfAPI.IsDone()) {
                    copies.Append(trsfAPI.Shape());
                    CopyTags(trsfAPI, child, state, copiedFaces, copiedEdges);
                }
            }
            MergeTags(state, copiedFaces, copiedEdges);
            if (!copies.IsEmpty()) {
                TopTools_ListOfShape arguments;
                arguments.Append(resultShape);
                BRepAlgoAPI_Fuse fuseAPI;
                fuseAPI.SetArguments(arguments);
                fuseAPI.SetTools(copies);
                fuseAPI.SetRunParallel(Standard_True);
                BuildValidBoolean(fuseAPI, state, "Fuse");
                if (fuseAPI.IsDone()) {
                    resultShape = fuseAPI.Shape();
                    UpdateTags(fuseAPI, state);
                    ReportBoolean(state, type, BooleanKind::Fuse, PatternInputs(child, copies), resultShape);
                } else {
                    state.errors.emplace_back("Error: CircularPattern fuse failed");
                }
            }
        } else { resultShape = child; }
    } else if (type == "ClearTags") {
        resultShape = EvaluateNode(node["shape"], state, "/shape");
        std::string mode = node.value("mode", "remove");
        std::vector<std::string> faceTags;
        if (node.contains("targetFaceTags")) {
            for (auto& t : node["targetFaceTags"]) faceTags.push_back(t.get<std::string>());
        }
        std::vector<std::string> edgeTags;
        if (node.contains("targetEdgeTags")) {
            for (auto& t : node["targetEdgeTags"]) edgeTags.push_back(t.get<std::string>());
        }

        for (auto& t : faceTags)
            if (!HasTag(state.faceTagMap, t)) WarnUnmatched(state, type, "targetFaceTags", t, "face");
        for (auto& t : edgeTags)
            if (!HasTag(state.edgeTagMap, t)) WarnUnmatched(state, type, "targetEdgeTags", t, "edge");

        // Only the faces and edges of this shape are affected; tags on shapes
        // evaluated elsewhere in the graph (siblings in a Fuse) are left alone.
        TopTools_IndexedMapOfShape ownFaces, ownEdges;
        TopExp::MapShapes(resultShape, TopAbs_FACE, ownFaces);
        TopExp::MapShapes(resultShape, TopAbs_EDGE, ownEdges);
        const bool keep = mode == "keep";
        auto listed = [](const std::vector<std::string>& tags, const std::string& t) {
            return std::find(tags.begin(), tags.end(), t) != tags.end();
        };
        for (auto& [name, faces] : state.faceTagMap)
            if (listed(faceTags, name) != keep)
                std::erase_if(faces, [&](const TopoDS_Face& f) { return ownFaces.Contains(f); });
        for (auto& [name, edges] : state.edgeTagMap)
            if (listed(edgeTags, name) != keep)
                std::erase_if(edges, [&](const TopoDS_Edge& e) { return ownEdges.Contains(e); });
        std::erase_if(state.faceTagMap, [](const auto& entry) { return entry.second.empty(); });
        std::erase_if(state.edgeTagMap, [](const auto& entry) { return entry.second.empty(); });
    } else if (type == "Extrude") {
        std::string error;
        const TopoDS_Face face = BuildProfileFace(node["profile"], node.value("smooth", false), error, node.value("curves", nlohmann::json()));
        if (face.IsNull()) {
            state.errors.push_back("Error: Extrude " + error);
        } else {
            BRepPrimAPI_MakePrism prism(face, gp_Vec(0, 0, GetParam(node["height"])));
            prism.Build();
            if (!prism.IsDone()) {
                state.errors.emplace_back("Error: Extrude API failed");
            } else {
                resultShape = prism.Shape();
                const TopoDS_Shape bottom = prism.FirstShape(), top = prism.LastShape();
                std::unordered_map<std::string, std::vector<TopoDS_Face>> faces;
                faces["Bottom"] = {TopoDS::Face(bottom)};
                faces["Top"] = {TopoDS::Face(top)};
                faces["Side"] = SideFaces(resultShape, bottom, top);
                std::unordered_map<std::string, std::vector<TopoDS_Edge>> edges;
                edges["Bottom_Edge"] = EdgesOf(bottom);
                edges["Top_Edge"] = EdgesOf(top);
                TagIntrinsic(node, state, faces, edges);
            }
        }
    } else if (type == "Revolve") {
        std::string error;
        TopoDS_Face face = BuildProfileFace(node["profile"], node.value("smooth", false), error, node.value("curves", nlohmann::json()));
        if (face.IsNull()) {
            state.errors.push_back("Error: Revolve " + error);
        } else {
            // The profile's x is the radius and y the height: stand it up in XZ.
            gp_Trsf toXZ;
            toXZ.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), std::numbers::pi / 2);
            face = TopoDS::Face(BRepBuilderAPI_Transform(face, toXZ, true).Shape());
            const double degrees = node.contains("angleDegrees") ? GetParam(node["angleDegrees"]) : 360.0;
            const bool full = degrees >= 360.0 - 1e-9;
            BRepPrimAPI_MakeRevol revol(face, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)),
                                        full ? 2 * std::numbers::pi : degrees * std::numbers::pi / 180.0);
            revol.Build();
            if (!revol.IsDone()) {
                state.errors.emplace_back("Error: Revolve API failed");
            } else {
                resultShape = revol.Shape();
                std::unordered_map<std::string, std::vector<TopoDS_Face>> faces;
                std::unordered_map<std::string, std::vector<TopoDS_Edge>> edges;
                const TopoDS_Shape start = full ? TopoDS_Shape() : revol.FirstShape();
                const TopoDS_Shape end = full ? TopoDS_Shape() : revol.LastShape();
                if (!full) {
                    faces["Start"] = {TopoDS::Face(start)};
                    faces["End"] = {TopoDS::Face(end)};
                }
                faces["Surface"] = SideFaces(resultShape, start, end);
                TagIntrinsic(node, state, faces, edges);
            }
        }
    } else if (type == "Sweep") {
        std::string error;
        // A radius sweeps an exact circle: a smooth profile through points is a
        // B-spline whose knots the mesher subdivides (several times the triangles).
        const TopoDS_Face face = node.contains("radius")
            ? BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(
                  gp_Circ(gp_Ax2(), GetParam(node["radius"]))).Edge()).Wire()).Face()
            : BuildProfileFace(node["profile"], node.value("smooth", false), error, node.value("curves", nlohmann::json()));
        const TopoDS_Wire spine = face.IsNull()
            ? TopoDS_Wire()
            : BuildPathWire(node["pathPoints"], node.value("pathType", "Linear") == "Spline", error, node.value("interpolate", false),
                            node.contains("bendRadius") ? GetParam(node["bendRadius"]) : 0.0);
        if (face.IsNull() || spine.IsNull()) {
            state.errors.push_back("Error: Sweep " + error);
        } else {
            // Place the profile square to the path at its start: its local X
            // and Y become a frame perpendicular to the first tangent.
            BRepAdaptor_Curve first(EdgesOf(spine).front());
            gp_Pnt origin;
            gp_Vec tangent;
            first.D1(first.FirstParameter(), origin, tangent);
            gp_Trsf place;
            place.SetTransformation(gp_Ax3(origin, gp_Dir(tangent)), gp_Ax3());
            const TopoDS_Face placed = TopoDS::Face(BRepBuilderAPI_Transform(face, place, true).Shape());
            BRepOffsetAPI_MakePipeShell pipe(spine);
            // The profile's frame along the path: corrected Frenet by default (no twisting
            // along the path), or "Discrete" (OCCT's discrete trihedron). Along a long spline
            // corrected Frenet often fails, and where it builds its surface can stray from the
            // path (20 mm on a 0.75 m cable); the discrete one builds them within 1e-4 mm.
            if (node.value("trihedron", "CorrectedFrenet") == "Discrete")
                pipe.SetDiscreteMode();
            else
                pipe.SetMode(Standard_False);
            // A polyline path's corners: "Right" mitres the segments, "Round" joins
            // them with tori (OCCT's default leaves faces inconsistently oriented).
            const std::string corners = node.value("corners", "");
            if (corners == "Right") pipe.SetTransitionMode(BRepBuilderAPI_RightCorner);
            else if (corners == "Round") pipe.SetTransitionMode(BRepBuilderAPI_RoundCorner);
            pipe.Add(BRepTools::OuterWire(placed));
            pipe.Build();
            if (!pipe.IsDone() || !pipe.MakeSolid()) {
                state.errors.emplace_back("Error: Sweep API failed");
            } else {
                resultShape = pipe.Shape();
                ReportInvalid(state, type, resultShape);
                const TopoDS_Shape startCap = pipe.FirstShape(), endCap = pipe.LastShape();
                std::unordered_map<std::string, std::vector<TopoDS_Face>> faces;
                std::unordered_map<std::string, std::vector<TopoDS_Edge>> edges;
                // The ends of the pipe shell are wires; the solid's caps are the faces bounded by them.
                TopTools_IndexedMapOfShape startEdges, endEdges;
                TopExp::MapShapes(startCap, TopAbs_EDGE, startEdges);
                TopExp::MapShapes(endCap, TopAbs_EDGE, endEdges);
                for (TopExp_Explorer ex(resultShape, TopAbs_FACE); ex.More(); ex.Next()) {
                    const TopoDS_Face f = TopoDS::Face(ex.Current());
                    bool onStart = true, onEnd = true;
                    for (const TopoDS_Edge& e : EdgesOf(f)) {
                        onStart &= startEdges.Contains(e);
                        onEnd &= endEdges.Contains(e);
                    }
                    (onStart ? faces["StartCap"] : onEnd ? faces["EndCap"] : faces["Lateral"]).push_back(f);
                }
                for (int i = 1; i <= startEdges.Extent(); ++i) edges["StartCap_Edge"].push_back(TopoDS::Edge(startEdges(i)));
                for (int i = 1; i <= endEdges.Extent(); ++i) edges["EndCap_Edge"].push_back(TopoDS::Edge(endEdges(i)));
                TagIntrinsic(node, state, faces, edges);
            }
        }
    } else if (type == "Profile") {
        // A planar section; only meaningful inside a Loft, which validation enforces.
        std::string error;
        const TopoDS_Face face = BuildProfileFace(node["profile"], node.value("smooth", false), error, node.value("curves", nlohmann::json()));
        if (face.IsNull())
            state.errors.push_back("Error: Profile " + error);
        else
            resultShape = face;
    } else if (type == "Loft") {
        BRepOffsetAPI_ThruSections loft(Standard_True, node.value("ruled", false));
        loft.CheckCompatibility(Standard_True);
        int sections = 0;
        size_t index = 0;
        for (const auto& child : node["shapes"]) {
            const TopoDS_Shape section = EvaluateNode(child, state, std::format("/shapes/{}", index++));
            if (section.IsNull() || section.ShapeType() != TopAbs_FACE) {
                state.errors.emplace_back("Error: Loft section is not a profile");
                continue;
            }
            loft.AddWire(BRepTools::OuterWire(TopoDS::Face(section)));
            ++sections;
        }
        if (sections >= 2) {
            loft.Build();
            if (!loft.IsDone()) {
                state.errors.emplace_back("Error: Loft API failed");
            } else {
                resultShape = loft.Shape();
                ReportInvalid(state, type, resultShape);
                const TopoDS_Shape bottom = loft.FirstShape(), top = loft.LastShape();
                std::unordered_map<std::string, std::vector<TopoDS_Face>> faces;
                std::unordered_map<std::string, std::vector<TopoDS_Edge>> edges;
                if (!bottom.IsNull()) { faces["Bottom"] = {TopoDS::Face(bottom)}; edges["Bottom_Edge"] = EdgesOf(bottom); }
                if (!top.IsNull()) { faces["Top"] = {TopoDS::Face(top)}; edges["Top_Edge"] = EdgesOf(top); }
                faces["Lateral"] = SideFaces(resultShape, bottom, top);
                TagIntrinsic(node, state, faces, edges);
            }
        }
    } else if (type == "Instance") {
        std::string ref = node.value("ref", "");
        if (ref.empty()) {
            state.errors.emplace_back("Error: Instance operation requires a 'ref' property");
        } else if (!state.library.contains(ref)) {
            state.errors.push_back(std::string("Error: Library does not contain ref: ") + ref);
        } else if (std::find(state.instantiationStack.begin(), state.instantiationStack.end(), ref) != state.instantiationStack.end()) {
            std::string chain;
            for (const auto& activeRef : state.instantiationStack) {
                chain += activeRef + " -> ";
            }
            state.errors.push_back("Circular reference detected in library: " + chain + ref);
            return TopoDS_Shape();
        } else {
            state.instantiationStack.push_back(ref);
            resultShape = EvaluateNode(state.library[ref], state, "/library" + PointerStep(ref));
            state.instantiationStack.pop_back();
        }
    }

    if (node.contains("transform")) {
        auto tnode = node["transform"];
        gp_Trsf trsf;
        if (tnode.contains("translation")) {
            double tx = GetParam(tnode["translation"][0]);
            double ty = GetParam(tnode["translation"][1]);
            double tz = GetParam(tnode["translation"][2]);
            trsf.SetTranslationPart(gp_Vec(tx, ty, tz));
        }
        if (tnode.contains("rotation")) {
            double rx = GetParam(tnode["rotation"]["axis"][0]);
            double ry = GetParam(tnode["rotation"]["axis"][1]);
            double rz = GetParam(tnode["rotation"]["axis"][2]);
            double ang = GetParam(tnode["rotation"]["angleDegrees"]) * std::numbers::pi / 180.0;
            gp_Trsf rTrsf;
            rTrsf.SetRotation(gp_Ax1(gp_Pnt(0,0,0), gp_Dir(rx, ry, rz)), ang);
            trsf = trsf * rTrsf;
        }
        // A uniform scale about the node's origin, applied first: x -> T R (s x).
        if (tnode.contains("scale")) {
            const double scale = GetParam(tnode["scale"]);
            if (!(scale > 0.0)) {
                state.errors.emplace_back("Error: transform scale must be positive");
            } else if (scale != 1.0) {
                gp_Trsf sTrsf;
                sTrsf.SetScale(gp_Pnt(0, 0, 0), scale);
                trsf = trsf * sTrsf;
            }
        }
        if (!resultShape.IsNull()) {
            BRepBuilderAPI_Transform trsfAPI(resultShape, trsf, true);
            trsfAPI.Build();
            if (!trsfAPI.IsDone()) {
                state.errors.emplace_back("Error: Transform API failed");
            } else {
                UpdateTags(trsfAPI, state, resultShape);
                resultShape = trsfAPI.Shape();
            }
        }
    }
    
    if (!resultShape.IsNull()) {
        // Renames add the new name alongside the old. A primitive's own face and
        // edge names were already applied above.
        auto rename = [&](auto& tagMap, const char* block, const std::vector<std::string>& intrinsic,
                          const char* kind) {
            if (!node.contains(block))
                return;
            for (auto& [oldK, newKVal] : node[block].items()) {
                if (std::find(intrinsic.begin(), intrinsic.end(), oldK) != intrinsic.end())
                    continue;
                const std::string newK = newKVal.template get<std::string>();
                if (!HasTag(tagMap, oldK)) {
                    WarnUnmatched(state, type, block, oldK, kind);
                    continue;
                }
                if (newK == oldK)
                    continue;
                // Copied first: appending to the list being read would invalidate it.
                const auto items = tagMap[oldK];
                auto& target = tagMap[newK];
                target.insert(target.end(), items.begin(), items.end());
            }
        };
        rename(state.faceTagMap, "faceTags", IntrinsicFaceTags(type), "face");
        rename(state.edgeTagMap, "edgeTags", IntrinsicEdgeTags(type), "edge");
    }
    
    state.faceTagMap.erase("Generated");
    state.edgeTagMap.erase("Generated");
    
    return resultShape;
}

} // namespace csg
