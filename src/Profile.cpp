#include <BRep_Tool.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomConvert_BSplineCurveToBezierCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax3.hxx>
#include "Profile.hpp"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepFilletAPI_MakeFillet2d.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <Geom_Line.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColStd_HArray1OfBoolean.hxx>
#include <TColgp_Array1OfVec.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>

#include <format>
#include <vector>

namespace csg {

namespace {

struct Corner {
    gp_Pnt point;
    double radius = 0.0;
};

std::vector<Corner> ReadCorners(const nlohmann::json& rows) {
    std::vector<Corner> corners;
    for (const auto& row : rows) {
        Corner c;
        c.point = gp_Pnt(row[0].get<double>(), row[1].get<double>(), 0.0);
        if (row.size() > 2)
            c.radius = row[2].get<double>();
        corners.push_back(c);
    }
    // A closing point equal to the first adds nothing.
    if (corners.size() > 3 && corners.front().point.Distance(corners.back().point) < 1e-9)
        corners.pop_back();
    return corners;
}

// The outline's wire where some of its runs are curves (Profile.hpp).
TopoDS_Wire MixedOutline(const std::vector<Corner>& corners, const nlohmann::json& curves, std::string& error) {
    const size_t n = corners.size();
    std::vector<const nlohmann::json*> starts(n, nullptr);
    std::vector<size_t> ends(n, 0);
    size_t after = 0;
    for (const auto& c : curves) { // (in order, none over another)
        const int from = c.value("from", -1), to = c.value("to", -1);
        if (from < static_cast<int>(after) || to < from + 2 || to >= static_cast<int>(n)) {
            error = std::format("profile: the curve {}..{} is out of order, shorter than 3 points or past the outline", from, to);
            return {};
        }
        starts[from] = &c;
        ends[from] = after = static_cast<size_t>(to);
        for (int i = from; i <= to; ++i)
            if (corners[i].radius > 0.0) {
                error = std::format("profile: point {} is on a curve and has a corner radius", i);
                return {};
            }
    }
    std::vector<TopoDS_Vertex> vertices;
    for (const Corner& c : corners)
        vertices.push_back(BRepBuilderAPI_MakeVertex(c.point));
    BRepBuilderAPI_MakeWire wire;
    for (size_t i = 0; i < n;) {
        if (!starts[i]) {
            const size_t next = (i + 1) % n;
            if (corners[i].point.Distance(corners[next].point) < 1e-9) {
                error = std::format("profile: point {} is repeated", i);
                return {};
            }
            wire.Add(BRepBuilderAPI_MakeEdge(vertices[i], vertices[next]).Edge());
            ++i;
            continue;
        }
        const size_t to = ends[i];
        const int count = static_cast<int>(to - i + 1);
        Handle(TColgp_HArray1OfPnt) points = new TColgp_HArray1OfPnt(1, count);
        for (int k = 1; k <= count; ++k)
            points->SetValue(k, corners[i + k - 1].point);
        GeomAPI_Interpolate curve(points, Standard_False, 1e-7);
        TColgp_Array1OfVec tangents(1, count);
        tangents.Init(gp_Vec(0, 0, 0));
        Handle(TColStd_HArray1OfBoolean) given = new TColStd_HArray1OfBoolean(1, count, Standard_False);
        bool any = false;
        for (const auto& [key, at] : {std::pair{"startTangent", 1}, std::pair{"endTangent", count}})
            if (starts[i]->contains(key)) {
                const auto& t = (*starts[i])[key];
                // (a direction; the knots are by chord length, so its size is 1)
                tangents.SetValue(at, gp_Vec(gp_Dir(t[0].get<double>(), t[1].get<double>(), 0.0)));
                given->SetValue(at, Standard_True);
                any = true;
            }
        if (any)
            curve.Load(tangents, given, Standard_False);
        curve.Perform();
        if (!curve.IsDone()) {
            error = std::format("profile: the curve {}..{} could not be built (repeated points?)", i, to);
            return {};
        }
        wire.Add(BRepBuilderAPI_MakeEdge(curve.Curve(), vertices[i], vertices[to]).Edge());
        i = to;
    }
    if (!wire.IsDone()) {
        error = "profile: the outline could not be built (repeated points?)";
        return {};
    }
    return wire.Wire();
}

} // namespace

TopoDS_Face BuildProfileFace(const nlohmann::json& rows, bool smooth, std::string& error,
                             const nlohmann::json& curves) {
    const std::vector<Corner> corners = ReadCorners(rows);
    if (corners.size() < 3) {
        error = "profile needs at least 3 distinct points";
        return {};
    }
    try {
        TopoDS_Wire wire;
        if (smooth) {
            Handle(TColgp_HArray1OfPnt) points = new TColgp_HArray1OfPnt(1, static_cast<int>(corners.size()));
            for (size_t i = 0; i < corners.size(); ++i)
                points->SetValue(static_cast<int>(i + 1), corners[i].point);
            GeomAPI_Interpolate curve(points, Standard_True, 1e-7);
            curve.Perform();
            if (!curve.IsDone()) {
                error = "smooth profile: the curve through the points could not be built";
                return {};
            }
            wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(curve.Curve()).Edge()).Wire();
        } else if (!curves.empty()) {
            wire = MixedOutline(corners, curves, error);
            if (wire.IsNull())
                return {};
        } else {
            BRepBuilderAPI_MakePolygon polygon;
            for (const Corner& c : corners)
                polygon.Add(c.point);
            polygon.Close();
            if (!polygon.IsDone()) {
                error = "profile: the outline could not be built (repeated points?)";
                return {};
            }
            wire = polygon.Wire();
        }

        BRepBuilderAPI_MakeFace faceMaker(wire, Standard_True);
        if (!faceMaker.IsDone()) {
            error = "profile: the outline does not bound a planar face (self-intersecting?)";
            return {};
        }
        TopoDS_Face face = faceMaker.Face();

        bool rounded = false;
        for (const Corner& c : corners)
            rounded |= !smooth && c.radius > 0.0;
        if (!rounded)
            return face;

        BRepFilletAPI_MakeFillet2d fillets(face);
        for (const Corner& c : corners) {
            if (c.radius <= 0.0)
                continue;
            for (TopExp_Explorer v(face, TopAbs_VERTEX); v.More(); v.Next()) {
                const TopoDS_Vertex vertex = TopoDS::Vertex(v.Current());
                if (BRep_Tool::Pnt(vertex).Distance(c.point) < 1e-7) {
                    fillets.AddFillet(vertex, c.radius);
                    break;
                }
            }
            if (fillets.Status() != ChFi2d_IsDone) {
                error = std::format("profile: corner radius {} at ({}, {}) does not fit", c.radius, c.point.X(),
                                    c.point.Y());
                return {};
            }
        }
        fillets.Build();
        if (!fillets.IsDone()) {
            error = "profile: the corner radii could not be applied";
            return {};
        }
        return TopoDS::Face(fillets.Shape());
    } catch (const Standard_Failure& e) {
        error = std::string("profile: ") + e.GetMessageString();
        return {};
    }
}

TopoDS_Wire BuildPathWire(const nlohmann::json& points, bool spline, std::string& error, bool interpolate, double bendRadius) {
    std::vector<gp_Pnt> pts;
    for (const auto& p : points)
        pts.emplace_back(p[0].get<double>(), p[1].get<double>(), p[2].get<double>());
    if (pts.size() < 2) {
        error = "path needs at least 2 points";
        return {};
    }
    try {
        if (spline && interpolate) {
            Handle(TColgp_HArray1OfPnt) array = new TColgp_HArray1OfPnt(1, static_cast<int>(pts.size()));
            for (size_t i = 0; i < pts.size(); ++i)
                array->SetValue(static_cast<int>(i + 1), pts[i]);
            GeomAPI_Interpolate curve(array, Standard_False, 1e-7);
            curve.Perform();
            if (!curve.IsDone()) {
                error = "path: the interpolating spline could not be built (coincident points?)";
                return {};
            }
            return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(curve.Curve()).Edge()).Wire();
        }
        if (spline) {
            TColgp_Array1OfPnt array(1, static_cast<int>(pts.size()));
            for (size_t i = 0; i < pts.size(); ++i)
                array.SetValue(static_cast<int>(i + 1), pts[i]);
            GeomAPI_PointsToBSpline curve(array);
            if (!curve.IsDone()) {
                error = "path: the spline could not be built";
                return {};
            }
            return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(curve.Curve()).Edge()).Wire();
        }
        // Pipe bends: straight runs joined by true arcs of bendRadius, tangent to both.
        if (bendRadius > 0.0) {
            BRepBuilderAPI_MakeWire wire;
            gp_Pnt last = pts[0];
            TopoDS_Vertex from = BRepBuilderAPI_MakeVertex(last);
            const auto straight = [&](const gp_Pnt& p) {
                if (last.Distance(p) <= 1e-4)
                    return; // two bends back to back
                const TopoDS_Vertex to = BRepBuilderAPI_MakeVertex(p);
                wire.Add(BRepBuilderAPI_MakeEdge(from, to).Edge());
                from = to;
                last = p;
            };
            for (size_t i = 1; i + 1 < pts.size(); ++i) {
                const gp_Vec in(pts[i - 1], pts[i]), out(pts[i], pts[i + 1]);
                if (in.Magnitude() <= Precision::Confusion() || out.Magnitude() <= Precision::Confusion()) {
                    error = std::format("path: point {} is repeated", i);
                    return {};
                }
                const double turn = in.Angle(out);
                if (turn < 1e-4)
                    continue; // straight on
                const double cut = bendRadius * std::tan(turn / 2);
                // what the leg before has left after its own bend, and all of the leg after
                if (cut > last.Distance(pts[i]) + 1e-6 || cut > out.Magnitude() + 1e-6 || turn > 3.1) {
                    error = std::format("path: the bend at point {} is longer than its leg", i);
                    return {};
                }
                const gp_Dir a(in), b(out);
                const gp_Pnt start(pts[i].XYZ() - a.XYZ() * cut), end(pts[i].XYZ() + b.XYZ() * cut);
                straight(start);
                GC_MakeArcOfCircle arc(last, gp_Vec(a), end);
                if (!arc.IsDone()) {
                    error = std::format("path: the bend at point {} could not be built", i);
                    return {};
                }
                const TopoDS_Vertex to = BRepBuilderAPI_MakeVertex(end);
                wire.Add(BRepBuilderAPI_MakeEdge(arc.Value(), from, to).Edge());
                from = to;
                last = end;
            }
            straight(pts.back());
            if (!wire.IsDone()) {
                error = "path: the bent path could not be built (repeated points?)";
                return {};
            }
            return wire.Wire();
        }
        // Each segment a line parameterised by arc length from the path's
        // start, not from its own: a sweep's faces then measure v along the
        // whole path, so a texture runs on round its corners.
        BRepBuilderAPI_MakeWire wire;
        TopoDS_Vertex from = BRepBuilderAPI_MakeVertex(pts[0]);
        gp_Pnt last = pts[0];
        double s = 0.0;
        for (size_t i = 1; i < pts.size(); ++i) {
            const gp_Vec d(last, pts[i]);
            const double length = d.Magnitude();
            if (length <= Precision::Confusion())
                continue; // a repeated point
            const gp_Dir dir(d);
            Handle(Geom_Line) line = new Geom_Line(gp_Pnt(last.XYZ() - dir.XYZ() * s), dir);
            const TopoDS_Vertex to = BRepBuilderAPI_MakeVertex(pts[i]);
            wire.Add(BRepBuilderAPI_MakeEdge(line, from, to, s, s + length).Edge());
            from = to;
            last = pts[i];
            s += length;
        }
        if (s == 0.0 || !wire.IsDone()) {
            error = "path: the polyline could not be built (repeated points?)";
            return {};
        }
        return wire.Wire();
    } catch (const Standard_Failure& e) {
        error = std::string("path: ") + e.GetMessageString();
        return {};
    }
}

bool TubeOfSweep(const nlohmann::json& node, Tube& out, std::string& error) {
    out = Tube{};
    if (node.value("type", "") != "Sweep" || !node.contains("radius") || !node["radius"].is_number() ||
        node.value("pathType", "Linear") != "Spline" || node.contains("transform"))
        return false;
    const TopoDS_Wire spine = BuildPathWire(node["pathPoints"], true, error, node.value("interpolate", false));
    if (spine.IsNull())
        return false;
    try {
        TopExp_Explorer ex(spine, TopAbs_EDGE);
        double first = 0.0, last = 0.0;
        Handle(Geom_Curve) curve = BRep_Tool::Curve(TopoDS::Edge(ex.Current()), first, last);
        Handle(Geom_BSplineCurve) bs = Handle(Geom_BSplineCurve)::DownCast(curve);
        if (bs.IsNull() || bs->IsRational()) {
            error = "tube: the path is not a polynomial B-spline";
            return false;
        }
        GeomConvert_BSplineCurveToBezierCurve split(bs);
        const int n = split.NbArcs();
        TColStd_Array1OfReal knots(1, n + 1);
        split.Knots(knots);
        out.degree = static_cast<uint32_t>(bs->Degree());
        out.radius = static_cast<float>(node["radius"].get<double>());
        GeomAdaptor_Curve adaptor(bs);
        double s = 0.0;
        for (int i = 1; i <= n; ++i) {
            Handle(Geom_BezierCurve) arc = split.Arc(i);
            if (arc->Degree() != bs->Degree() || arc->IsRational()) {
                error = "tube: a segment's degree differs from the curve's";
                out = Tube{};
                return false;
            }
            for (int k = 1; k <= arc->NbPoles(); ++k) {
                const gp_Pnt p = arc->Pole(k);
                out.poles.insert(out.poles.end(), {static_cast<float>(p.X()), static_cast<float>(p.Y()), static_cast<float>(p.Z())});
            }
            out.lengths.push_back(static_cast<float>(s));
            s += GCPnts_AbscissaPoint::Length(adaptor, knots(i), knots(i + 1));
        }
        out.lengths.push_back(static_cast<float>(s));
        // The profile's X as the solid places it: gp_Ax3(origin, first tangent)'s X direction.
        gp_Pnt origin;
        gp_Vec tangent;
        bs->D1(bs->FirstParameter(), origin, tangent);
        const gp_Dir x = gp_Ax3(origin, gp_Dir(tangent)).XDirection();
        out.startX[0] = static_cast<float>(x.X()), out.startX[1] = static_cast<float>(x.Y()), out.startX[2] = static_cast<float>(x.Z());
        return true;
    } catch (const Standard_Failure& e) {
        error = std::string("tube: ") + e.GetMessageString();
        out = Tube{};
        return false;
    }
}

} // namespace csg
