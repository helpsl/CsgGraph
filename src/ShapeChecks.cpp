#include "Format.hpp"
#include "ShapeChecks.hpp"

#include <BOPTools_AlgoTools3D.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_ListOfStatus.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <Bnd_Box.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <IntTools_Context.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Lin.hxx>
#include <gp_Pnt2d.hxx>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <cstdint>
#include <memory>

namespace csg {

namespace {

// Stretches shorter than this are not judged: booleans merge what lies within
// their tolerances (the fuzzy retry's is 1e-3).
constexpr double kShortest = 0.01; // model units (mm)
constexpr size_t kMostMessages = 3;
constexpr double kHairline = 0.05; // model units (mm): faces that miss each other by less show no gap

enum class Side { In, Out, Unsure };

// A shape's solids, ready to be asked about points and lines.
class Body {
public:
    explicit Body(const TopoDS_Shape& shape) : shape_(shape) {
        if (shape.IsNull())
            return;
        for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next()) {
            auto solid = std::make_unique<Solid>();
            solid->classifier.Load(ex.Current());
            solid->classifier.PerformInfinitePoint(Precision::Confusion());
            solid->insideOut = solid->classifier.State() == TopAbs_IN;
            BRepBndLib::Add(ex.Current(), solid->box, Standard_False);
            box_.Add(solid->box);
            solid->shape = ex.Current();
            solids_.push_back(std::move(solid));
        }
    }

    bool empty() const { return solids_.empty(); }
    const TopoDS_Shape& shape() const { return shape_; }
    // By the space its surface encloses, whichever way round the solid is.
    Side side(const gp_Pnt& p) {
        bool unsure = false;
        for (auto& solid : solids_) {
            if (solid->box.IsOut(p))
                continue;
            solid->classifier.Perform(p, Precision::Confusion());
            const TopAbs_State state = solid->classifier.State();
            if (state == (solid->insideOut ? TopAbs_OUT : TopAbs_IN))
                return Side::In;
            unsure |= state != TopAbs_IN && state != TopAbs_OUT;
        }
        return unsure ? Side::Unsure : Side::Out;
    }

    // Takes the line to be asked about (sideOf) and adds where it passes through the surface, no farther than `reach`.
    void lay(const gp_Lin& line, double reach, std::vector<double>& out) {
        for (auto& solid : solids_) {
            solid->crossings.clear();
            if (solid->box.IsOut(line))
                continue;
            if (!solid->intersector) {
                solid->intersector = std::make_unique<IntCurvesFace_ShapeIntersector>();
                solid->intersector->Load(solid->shape, Precision::Confusion());
            }
            solid->intersector->Perform(line, -Precision::Infinite(), Precision::Infinite());
            if (!solid->intersector->IsDone())
                continue;
            std::vector<double>& at = solid->crossings;
            for (int i = 1; i <= solid->intersector->NbPnt(); ++i)
                at.push_back(solid->intersector->WParameter(i));
            std::sort(at.begin(), at.end());
            // (through an edge is through both its faces)
            at.erase(std::unique(at.begin(), at.end(), [](double x, double y) { return y - x < 1e-6; }), at.end());
            std::copy_if(at.begin(), at.end(), std::back_inserter(out), [&](double t) { return std::abs(t) <= reach; });
        }
    }
    // side() of a point on that line, by how often the line has passed the surface before it: thousands of times
    // quicker on a solid of many curved faces. Unsure where the line passes it an odd number of times in all.
    Side sideOf(double t) const {
        bool unsure = false;
        for (const auto& solid : solids_) {
            const std::vector<double>& at = solid->crossings;
            if (at.size() % 2)
                unsure = true;
            else if ((std::lower_bound(at.begin(), at.end(), t) - at.begin()) % 2)
                return Side::In;
        }
        return unsure ? Side::Unsure : Side::Out;
    }

    // How far along the line, either way, its box can reach from the line's own point (which is within it).
    double reach() const { return std::sqrt(box_.SquareExtent()) + 1.0; }

private:
    struct Solid {
        BRepClass3d_SolidClassifier classifier;
        Bnd_Box box;
        bool insideOut = false;
        TopoDS_Shape shape;
        std::unique_ptr<IntCurvesFace_ShapeIntersector> intersector;
        std::vector<double> crossings; // of the line laid last, sorted
    };
    TopoDS_Shape shape_;
    Bnd_Box box_;
    std::vector<std::unique_ptr<Solid>> solids_;
};

// Lines through a shape, each from a point within one of its faces and leaning a
// little off the face's normal: square ones run along the neighbours' faces and
// edges, where a point is on the surface and says nothing.
std::vector<gp_Lin> LinesThrough(const TopoDS_Shape& shape, size_t most, const Handle(IntTools_Context)& context) {
    std::vector<TopoDS_Face> faces;
    for (TopExp_Explorer ex(shape, TopAbs_FACE); ex.More(); ex.Next())
        faces.push_back(TopoDS::Face(ex.Current()));
    std::vector<gp_Lin> lines;
    const size_t count = std::min(most, faces.size());
    for (size_t i = 0; i < count; ++i) {
        const TopoDS_Face& face = faces[i * faces.size() / count];
        gp_Pnt point;
        gp_Pnt2d uv;
        if (BOPTools_AlgoTools3D::PointInFace(face, point, uv, context) != 0)
            continue;
        gp_Vec du, dv;
        BRepAdaptor_Surface(face, Standard_False).D1(uv.X(), uv.Y(), point, du, dv);
        const gp_Vec normal = du.Crossed(dv);
        if (du.Magnitude() < 1e-9 || dv.Magnitude() < 1e-9 || normal.Magnitude() < 1e-12)
            continue;
        lines.emplace_back(point, gp_Dir(normal.Normalized() + du.Normalized() * 0.13 + dv.Normalized() * 0.07));
    }
    return lines;
}

class Check {
public:
    Check(BooleanKind kind, const std::vector<BooleanInput>& inputs, const TopoDS_Shape& result)
        : kind_(kind), inputs_(inputs), result_(result) {
        for (const BooleanInput& input : inputs)
            bodies_.push_back(std::make_unique<Body>(input.shape));
    }

    std::vector<std::string> run() {
        if (std::any_of(bodies_.begin(), bodies_.end(), [](const auto& b) { return b->empty(); }))
            return {};
        const Handle(IntTools_Context) context = new IntTools_Context();
        // Many inputs (a pattern's copies) are mostly alike, and small.
        const size_t each = bodies_.size() > 16 ? 2 : 4;
        for (const auto& body : bodies_)
            for (const gp_Lin& line : LinesThrough(body->shape(), each, context)) {
                follow(line, body->reach());
                if (messages_.size() >= kMostMessages)
                    return messages_;
            }
        return messages_;
    }

private:
    // Every stretch of the line between two surfaces, as far as the shape it was laid through goes: over a whole
    // assembly, for each of its shapes, would take minutes, and the others have lines of their own.
    void follow(const gp_Lin& line, double reach) {
        std::vector<double> at;
        for (const auto& body : bodies_)
            body->lay(line, reach, at);
        result_.lay(line, reach, at);
        std::sort(at.begin(), at.end());
        for (size_t i = 1; i < at.size() && messages_.size() < kMostMessages; ++i) {
            const double length = at[i] - at[i - 1];
            if (length < kShortest)
                continue;
            const double middle = at[i - 1] + 0.5 * length;
            bool sure = true;
            if (judge([&](Body& body) {
                    const Side side = body.sideOf(middle);
                    sure &= side != Side::Unsure;
                    return side;
                }).empty() && sure)
                continue;
            // Three points must agree: a classifier can be wrong about one.
            std::string wrong;
            for (const double t : {0.5, 0.3, 0.7}) {
                const gp_Pnt p(line.Location().XYZ() + line.Direction().XYZ() * (at[i - 1] + t * length));
                const std::string found = judge([&](Body& body) { return body.side(p); });
                if (found.empty() || (!wrong.empty() && found != wrong)) {
                    wrong.clear();
                    break;
                }
                wrong = found;
            }
            if (!wrong.empty())
                report(wrong);
        }
    }

    // What is wrong at a point; empty where nothing is, or it can't be told.
    template <class SideOfBody>
    std::string judge(const SideOfBody& sideOfBody) {
        const Side got = sideOfBody(result_);
        if (got == Side::Unsure)
            return {};
        const bool inside = got == Side::In;
        const BooleanInput *object = nullptr, *tool = nullptr, *outside = nullptr;
        for (size_t i = 0; i < bodies_.size(); ++i) {
            const Side side = sideOfBody(*bodies_[i]);
            if (side == Side::Unsure)
                return {};
            const BooleanInput& input = inputs_[i];
            if (side == Side::Out)
                outside = outside ? outside : &input;
            else if (kind_ == BooleanKind::Cut && input.tool)
                tool = tool ? tool : &input;
            else
                object = object ? object : &input;
        }
        switch (kind_) {
        case BooleanKind::Fuse:
            if (object && !inside)
                return Format("part of {} is missing", object->name);
            break;
        case BooleanKind::Cut:
            if (object && tool && inside)
                return Format("{} did not cut all it reaches", tool->name);
            if (object && !tool && !inside)
                return Format("part of {} is missing where no tool reaches", object->name);
            break;
        case BooleanKind::Common:
            if (!outside && !inside)
                return "part of what the shapes share is missing";
            if (outside && inside)
                return Format("it reaches outside {}", outside->name);
            break;
        }
        if (!object && inside)
            return "it fills space that no shape does";
        return {};
    }

    void report(const std::string& message) {
        if (std::find(messages_.begin(), messages_.end(), message) == messages_.end())
            messages_.push_back(message);
    }

    BooleanKind kind_;
    const std::vector<BooleanInput>& inputs_;
    std::vector<std::unique_ptr<Body>> bodies_;
    Body result_;
    std::vector<std::string> messages_;
};

} // namespace

bool HasFault(const TopoDS_Shape& shape) {
    if (shape.IsNull())
        return false;
    const BRepCheck_Analyzer analyzer(shape);
    if (analyzer.IsValid())
        return false;
    bool range = false, other = false;
    const auto note = [&](const BRepCheck_ListOfStatus& list) {
        for (const BRepCheck_Status status : list) {
            range |= status == BRepCheck_InvalidRange;
            other |= status != BRepCheck_NoError && status != BRepCheck_InvalidRange && status != BRepCheck_UnorientableShape;
        }
    };
    TopTools_IndexedMapOfShape parts;
    TopExp::MapShapes(shape, parts);
    for (int i = 1; i <= parts.Extent(); ++i) {
        const Handle(BRepCheck_Result)& result = analyzer.Result(parts(i));
        if (result.IsNull())
            continue;
        note(result->Status());
        for (result->InitContextIterator(); result->MoreShapeInContext(); result->NextShapeInContext())
            note(result->StatusOnShape());
    }
    return other || !range;
}

std::vector<std::string> CheckBoolean(BooleanKind kind, const std::vector<BooleanInput>& inputs,
                                      const TopoDS_Shape& result) {
    try {
        return Check(kind, inputs, result).run();
    } catch (const Standard_Failure&) {
        return {}; // the check failed, which says nothing about the result
    }
}

bool IsAllSolid(const TopoDS_Shape& shape) {
    return TopExp_Explorer(shape, TopAbs_SOLID).More() && !TopExp_Explorer(shape, TopAbs_FACE, TopAbs_SOLID).More();
}

std::string CheckClosed(const Mesh& mesh) {
    struct Edge {
        uint32_t from, to;
        int turns; // how often it runs that way, less how often the other: 0 where its triangles match
    };
    // Leaves the edges whose triangles don't match, once each.
    const auto keepOpen = [](std::vector<Edge>& edges) {
        for (Edge& e : edges)
            if (e.from > e.to) {
                std::swap(e.from, e.to);
                e.turns = -e.turns;
            }
        std::sort(edges.begin(), edges.end(), [](const Edge& a, const Edge& b) { return a.from != b.from ? a.from < b.from : a.to < b.to; });
        size_t kept = 0;
        for (size_t i = 0; i < edges.size();) {
            Edge sum = edges[i];
            for (++i; i < edges.size() && edges[i].from == sum.from && edges[i].to == sum.to; ++i)
                sum.turns += edges[i].turns;
            if (sum.turns && sum.from != sum.to)
                edges[kept++] = sum;
        }
        edges.resize(kept);
    };
    const auto at = [&](uint32_t vertex) { return mesh.vertices[vertex].position; };

    // A closed mesh encloses less than nothing where its faces look inwards.
    const auto turned = [&]() -> std::string {
        double volume = 0; // six times it, from the first vertex
        for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3) {
            double v[3][3];
            for (int k = 0; k < 3; ++k)
                for (int d = 0; d < 3; ++d)
                    v[k][d] = double(at(mesh.indices[t + k])[d]) - at(mesh.indices[0])[d];
            volume += v[0][0] * (v[1][1] * v[2][2] - v[1][2] * v[2][1]) + v[0][1] * (v[1][2] * v[2][0] - v[1][0] * v[2][2]) +
                      v[0][2] * (v[1][0] * v[2][1] - v[1][1] * v[2][0]);
        }
        return volume < 0 ? "the solid is inside out" : "";
    };

    // Each face has vertices of its own: those in the same place are one.
    std::vector<uint32_t> order(mesh.vertices.size()), one(mesh.vertices.size());
    for (uint32_t i = 0; i < order.size(); ++i)
        order[i] = i;
    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return std::lexicographical_compare(at(a), at(a) + 3, at(b), at(b) + 3); });
    for (size_t i = 0; i < order.size(); ++i)
        one[order[i]] = i && std::equal(at(order[i]), at(order[i]) + 3, at(order[i - 1])) ? one[order[i - 1]] : order[i];
    std::vector<Edge> edges;
    edges.reserve(mesh.indices.size());
    for (size_t t = 0; t + 2 < mesh.indices.size(); t += 3)
        for (int k = 0; k < 3; ++k)
            edges.push_back({one[mesh.indices[t + k]], one[mesh.indices[t + (k + 1) % 3]], 1});
    keepOpen(edges);
    if (edges.empty())
        return turned();

    // Then the open edges' own vertices, within a hairline. (Joining vertices closes gaps and never opens one.)
    std::vector<uint32_t> ends;
    for (const Edge& e : edges) {
        ends.push_back(e.from);
        ends.push_back(e.to);
    }
    std::sort(ends.begin(), ends.end(), [&](uint32_t a, uint32_t b) { return at(a)[0] != at(b)[0] ? at(a)[0] < at(b)[0] : a < b; });
    ends.erase(std::unique(ends.begin(), ends.end()), ends.end());
    const auto root = [&](uint32_t v) {
        while (one[v] != v)
            v = one[v] = one[one[v]];
        return v;
    };
    for (size_t i = 0; i < ends.size(); ++i)
        for (size_t j = i + 1; j < ends.size() && at(ends[j])[0] - at(ends[i])[0] <= kHairline; ++j)
            if (std::hypot(at(ends[i])[0] - at(ends[j])[0], at(ends[i])[1] - at(ends[j])[1], at(ends[i])[2] - at(ends[j])[2]) <= kHairline)
                one[root(ends[j])] = root(ends[i]);
    for (Edge& e : edges) {
        e.from = root(e.from);
        e.to = root(e.to);
    }
    keepOpen(edges);
    if (edges.empty())
        return turned();
    const float* where = at(edges.front().from);
    return Format("the mesh is not closed: a face is missing, doubled or turned over near ({:.6g}, {:.6g}, {:.6g}) ({} open edges)",
                       double(where[0]), double(where[1]), double(where[2]), edges.size());
}

} // namespace csg
