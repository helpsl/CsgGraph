#pragma once

// The model the evaluator produces. Deliberately plain: an indexed triangle list
// with the attributes every renderer and file format wants, so converting it to
// a host's own mesh type is a single loop.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace csg {

struct Vertex {
    float position[3] = {0.0f, 0.0f, 0.0f};
    float normal[3] = {0.0f, 0.0f, 1.0f};
    float uv[2] = {0.0f, 0.0f}; // distance over the face's surface in model units (its parameters scaled), not a packed atlas
    float tangent[4] = {1.0f, 0.0f, 0.0f, 1.0f}; // xyz, w = bitangent sign
};

// One face of the solid. Its triangles are indices[firstIndex, firstIndex + indexCount)
// and use only vertices [firstVertex, firstVertex + vertexCount).
struct MeshFace {
    uint32_t firstIndex = 0;
    uint32_t indexCount = 0;
    uint32_t firstVertex = 0;
    uint32_t vertexCount = 0;
    std::vector<uint32_t> tags; // into Mesh::faceTagNames; sorted, no duplicates
};

// One edge of the solid, as a polyline through mesh vertices:
// edgeIndices[firstIndex, firstIndex + indexCount).
struct MeshEdge {
    uint32_t firstIndex = 0;
    uint32_t indexCount = 0;
    std::vector<uint32_t> tags; // into Mesh::edgeTagNames; sorted, no duplicates
};

struct Mesh {
    std::vector<Vertex> vertices;
    // Triangle list, counter-clockwise when seen from outside the solid.
    std::vector<uint32_t> indices;

    // The graph's face and edge tags, carried through to the triangles. Every
    // face is listed, in index order, untagged ones with no tags. Edges cover the
    // solid's real edges; seams of closed surfaces and degenerate edges (a
    // sphere's poles) are not edges of the shape and are left out.
    std::vector<MeshFace> faces;
    std::vector<std::string> faceTagNames; // sorted
    std::vector<MeshEdge> edges;
    std::vector<uint32_t> edgeIndices;
    std::vector<std::string> edgeTagNames; // sorted

    bool empty() const { return vertices.empty() || indices.empty(); }
    size_t triangleCount() const { return indices.size() / 3; }
};

} // namespace csg
