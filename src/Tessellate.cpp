#include "Tessellate.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools_History.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopTools_ListOfShape.hxx>
#include <IMeshTools_Parameters.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include <algorithm>
#include <cmath>
#include <utility>

namespace csg {

namespace {

// Resolves a tag map against the shape's own faces or edges: outNames gets the
// tags that name at least one of them (sorted), and outByShape[i] the ids of the
// tags on shapes.FindKey(i). Matching is by IsSame, so orientation is ignored
// and stale entries for shapes no longer in the solid simply drop out.
template <typename TopoShape>
void ResolveTags(const std::unordered_map<std::string, std::vector<TopoShape>>& tagMap,
                 const TopTools_IndexedMapOfShape& shapes, std::vector<std::string>& outNames,
                 std::vector<std::vector<uint32_t>>& outByShape) {
    std::vector<std::string> names;
    names.reserve(tagMap.size());
    for (const auto& entry : tagMap)
        names.push_back(entry.first);
    std::sort(names.begin(), names.end());

    outByShape.assign(static_cast<size_t>(shapes.Extent()) + 1, {});
    for (const std::string& name : names) {
        bool used = false;
        for (const TopoShape& s : tagMap.at(name)) {
            const int index = s.IsNull() ? 0 : shapes.FindIndex(s);
            if (index == 0)
                continue;
            auto& ids = outByShape[static_cast<size_t>(index)];
            const uint32_t id = static_cast<uint32_t>(outNames.size());
            if (ids.empty() || ids.back() != id)
                ids.push_back(id); // names are visited in order, so ids stay sorted
            used = true;
        }
        if (used)
            outNames.push_back(name);
    }
}

} // namespace

TopoDS_Shape UnifyFaces(const TopoDS_Shape& shape, std::unordered_map<std::string, std::vector<TopoDS_Face>>& faceTags,
                        std::unordered_map<std::string, std::vector<TopoDS_Edge>>& edgeTags) {
    ShapeUpgrade_UnifySameDomain unify(shape, /*UnifyEdges*/ true, /*UnifyFaces*/ true, /*ConcatBSplines*/ false);
    unify.AllowInternalEdges(false);
    unify.Build();
    const TopoDS_Shape merged = unify.Shape();
    if (merged.IsNull())
        return shape;
    const Handle(BRepTools_History) history = unify.History();
    // A tag follows its shape: kept as is, or onto what it was merged into.
    auto follow = [&](auto& tags, auto cast) {
        for (auto& [name, list] : tags) {
            std::remove_reference_t<decltype(list)> moved;
            for (const auto& s : list) {
                if (history.IsNull() || !history->IsRemoved(s)) {
                    const TopTools_ListOfShape& to = history.IsNull() ? TopTools_ListOfShape() : history->Modified(s);
                    if (to.IsEmpty())
                        moved.push_back(s);
                    for (const TopoDS_Shape& m : to)
                        moved.push_back(cast(m));
                }
            }
            list = std::move(moved);
        }
    };
    follow(faceTags, [](const TopoDS_Shape& m) { return TopoDS::Face(m); });
    follow(edgeTags, [](const TopoDS_Shape& m) { return TopoDS::Edge(m); });
    return merged;
}

Mesh TessellateShape(const TopoDS_Shape& shape, const TagMaps& tags, double linearDeflection,
                     double angularDeflection, double minSize, std::vector<std::string>& errors) {
    IMeshTools_Parameters params;
    params.Deflection = linearDeflection;
    params.Angle = angularDeflection;
    if (minSize > 0.0)
        params.MinSize = minSize;
    BRepMesh_IncrementalMesh mesher(shape, params);

    if (!mesher.IsDone()) {
        errors.emplace_back("Error: BRepMesh_IncrementalMesh API failed");
        return {};
    }

    Mesh mesh;

    TopTools_IndexedMapOfShape faceMap, edgeMap;
    TopExp::MapShapes(shape, TopAbs_FACE, faceMap);
    TopExp::MapShapes(shape, TopAbs_EDGE, edgeMap);
    std::vector<std::vector<uint32_t>> tagsByFace, tagsByEdge;
    ResolveTags(tags.faces, faceMap, mesh.faceTagNames, tagsByFace);
    ResolveTags(tags.edges, edgeMap, mesh.edgeTagNames, tagsByEdge);
    // Each edge borders two faces; it is emitted once, from the first.
    std::vector<bool> edgeEmitted(static_cast<size_t>(edgeMap.Extent()) + 1, false);

    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next()) {
        TopoDS_Face face = TopoDS::Face(exp.Current());
        TopLoc_Location loc;
        Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull())
            continue;

        const gp_Trsf trsf = loc.Transformation();
        const bool isReversed = (face.Orientation() == TopAbs_REVERSED);
        BRepAdaptor_Surface surface(face);
        // UVs as distance over the surface in model units, so a tiling texture
        // has one scale on every face: each parameter is scaled by the
        // surface's rate of change at the face's middle (exact for planes,
        // cylinders and cones along their axis; close for the rest).
        double su = 1.0, sv = 1.0;
        double u0, u1, v0, v1;
        {
            BRepTools::UVBounds(face, u0, u1, v0, v1);
            gp_Pnt mid;
            gp_Vec du, dv;
            surface.D1(0.5 * (u0 + u1), 0.5 * (v0 + v1), mid, du, dv);   // the adaptor applies the face's location
            if (du.Magnitude() > 1e-12)
                su = du.Magnitude();
            if (dv.Magnitude() > 1e-12)
                sv = dv.Magnitude();
        }
        const uint32_t firstVertex = static_cast<uint32_t>(mesh.vertices.size());
        const uint32_t firstIndex = static_cast<uint32_t>(mesh.indices.size());

        for (int i = 1; i <= tri->NbNodes(); ++i) {
            gp_Pnt p = tri->Node(i);
            p.Transform(trsf);

            Vertex v;
            v.position[0] = static_cast<float>(p.X());
            v.position[1] = static_cast<float>(p.Y());
            v.position[2] = static_cast<float>(p.Z());

            // The true parametric normal, not one averaged from triangles, so
            // curved faces shade smoothly at any deflection.
            gp_Dir normal(0, 1, 0); // fallback
            if (tri->HasUVNodes()) {
                const gp_Pnt2d uv = tri->UVNode(i);
                v.uv[0] = static_cast<float>(uv.X() * su);
                v.uv[1] = static_cast<float>(uv.Y() * sv);

                BRepLProp_SLProps props(surface, uv.X(), uv.Y(), 1, 1e-6);
                // At a pole (a dome's crown, a cone's tip) the surface has no
                // normal of its own: the one just beside it, toward the face's middle.
                for (const double step : {1e-4, 1e-3, 1e-2}) {
                    if (props.IsNormalDefined())
                        break;
                    props.SetParameters(uv.X() + step * (0.5 * (u0 + u1) - uv.X()), uv.Y() + step * (0.5 * (v0 + v1) - uv.Y()));
                }
                if (props.IsNormalDefined()) {
                    normal = props.Normal();
                    if (isReversed)
                        normal.Reverse();
                }
            }
            normal.Transform(trsf);
            v.normal[0] = static_cast<float>(normal.X());
            v.normal[1] = static_cast<float>(normal.Y());
            v.normal[2] = static_cast<float>(normal.Z());

            // Accumulated per triangle below, then orthonormalised.
            v.tangent[0] = v.tangent[1] = v.tangent[2] = 0.0f;
            v.tangent[3] = 1.0f;

            mesh.vertices.push_back(v);
        }

        for (int i = 1; i <= tri->NbTriangles(); ++i) {
            int n1, n2, n3;
            tri->Triangle(i).Get(n1, n2, n3);
            if (isReversed)
                std::swap(n2, n3);

            const uint32_t i1 = firstVertex + n1 - 1;
            const uint32_t i2 = firstVertex + n2 - 1;
            const uint32_t i3 = firstVertex + n3 - 1;
            mesh.indices.push_back(i1);
            mesh.indices.push_back(i2);
            mesh.indices.push_back(i3);

            if (!tri->HasUVNodes())
                continue;

            gp_Pnt p1 = tri->Node(n1);
            gp_Pnt p2 = tri->Node(n2);
            gp_Pnt p3 = tri->Node(n3);
            p1.Transform(trsf);
            p2.Transform(trsf);
            p3.Transform(trsf);

            const double ux = p2.X() - p1.X(), uy = p2.Y() - p1.Y(), uz = p2.Z() - p1.Z();
            const double vx = p3.X() - p1.X(), vy = p3.Y() - p1.Y(), vz = p3.Z() - p1.Z();

            const gp_Pnt2d uv1 = tri->UVNode(n1);
            const gp_Pnt2d uv2 = tri->UVNode(n2);
            const gp_Pnt2d uv3 = tri->UVNode(n3);
            const double du1 = uv2.X() - uv1.X(), dv1 = uv2.Y() - uv1.Y();
            const double du2 = uv3.X() - uv1.X(), dv2 = uv3.Y() - uv1.Y();

            const double det = du1 * dv2 - dv1 * du2;
            if (std::abs(det) <= 1e-12)
                continue;
            const double invDet = 1.0 / det;
            const float t[3] = {static_cast<float>((dv2 * ux - dv1 * vx) * invDet),
                                static_cast<float>((dv2 * uy - dv1 * vy) * invDet),
                                static_cast<float>((dv2 * uz - dv1 * vz) * invDet)};
            for (uint32_t index : {i1, i2, i3})
                for (int c = 0; c < 3; ++c)
                    mesh.vertices[index].tangent[c] += t[c];
        }

        // Gram-Schmidt: make each tangent orthogonal to its normal.
        for (size_t i = firstVertex; i < mesh.vertices.size(); ++i) {
            Vertex& v = mesh.vertices[i];
            const float nx = v.normal[0], ny = v.normal[1], nz = v.normal[2];
            float& tx = v.tangent[0];
            float& ty = v.tangent[1];
            float& tz = v.tangent[2];

            const float dot = tx * nx + ty * ny + tz * nz;
            tx -= dot * nx;
            ty -= dot * ny;
            tz -= dot * nz;

            float length = std::sqrt(tx * tx + ty * ty + tz * tz);
            if (length <= 1e-12f) {
                // No usable UV gradient: any vector orthogonal to the normal will do.
                if (std::abs(nx) < 0.9f || std::abs(nz) < 0.9f) {
                    tx = nz; ty = 0.0f; tz = -nx;
                } else {
                    tx = -ny; ty = nx; tz = 0.0f;
                }
                length = std::sqrt(tx * tx + ty * ty + tz * tz);
            }
            tx /= length;
            ty /= length;
            tz /= length;
            v.tangent[3] = isReversed ? -1.0f : 1.0f;
        }

        MeshFace meshFace;
        meshFace.firstIndex = firstIndex;
        meshFace.indexCount = static_cast<uint32_t>(mesh.indices.size()) - firstIndex;
        meshFace.firstVertex = firstVertex;
        meshFace.vertexCount = static_cast<uint32_t>(mesh.vertices.size()) - firstVertex;
        meshFace.tags = tagsByFace[static_cast<size_t>(faceMap.FindIndex(face))];
        mesh.faces.push_back(std::move(meshFace));

        // The face's boundary edges, as polylines through the vertices just added.
        for (TopExp_Explorer edges(face, TopAbs_EDGE); edges.More(); edges.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(edges.Current());
            const size_t edgeIndex = static_cast<size_t>(edgeMap.FindIndex(edge));
            if (edgeIndex == 0 || edgeEmitted[edgeIndex])
                continue;
            if (BRep_Tool::Degenerated(edge) || BRep_Tool::IsClosed(edge, face))
                continue; // a pole or a seam, not an edge of the solid
            Handle(Poly_PolygonOnTriangulation) polygon = BRep_Tool::PolygonOnTriangulation(edge, tri, loc);
            if (polygon.IsNull())
                continue;
            edgeEmitted[edgeIndex] = true;

            MeshEdge meshEdge;
            meshEdge.firstIndex = static_cast<uint32_t>(mesh.edgeIndices.size());
            for (int i = 1; i <= polygon->NbNodes(); ++i)
                mesh.edgeIndices.push_back(firstVertex + static_cast<uint32_t>(polygon->Node(i)) - 1);
            meshEdge.indexCount = static_cast<uint32_t>(mesh.edgeIndices.size()) - meshEdge.firstIndex;
            meshEdge.tags = tagsByEdge[edgeIndex];
            mesh.edges.push_back(std::move(meshEdge));
        }
    }

    if (mesh.vertices.empty()) {
        errors.emplace_back("Error: tessellated geometry is empty");
        return {};
    }
    return mesh;
}

void ShapeBounds(const TopoDS_Shape& shape, float outMin[3], float outMax[3]) {
    outMin[0] = outMin[1] = outMin[2] = 0.0f;
    outMax[0] = outMax[1] = outMax[2] = 0.0f;
    if (shape.IsNull())
        return;

    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    if (box.IsVoid())
        return;

    Standard_Real xMin, yMin, zMin, xMax, yMax, zMax;
    box.Get(xMin, yMin, zMin, xMax, yMax, zMax);
    outMin[0] = static_cast<float>(xMin);
    outMin[1] = static_cast<float>(yMin);
    outMin[2] = static_cast<float>(zMin);
    outMax[0] = static_cast<float>(xMax);
    outMax[1] = static_cast<float>(yMax);
    outMax[2] = static_cast<float>(zMax);
}

} // namespace csg
