// Evaluates a CSG graph and writes it as Wavefront OBJ: the smallest complete
// integration, converting csg::Mesh into a model format the library knows
// nothing about. Each face of the solid becomes a group named after its tags.
//
// Usage: csg2obj <graph.geom.json> <out.obj> [--preview | --deflection <linear> <angular> [<shortest edge>]]
//
// Exit status: 0 = clean; 1 = failed (no mesh, bad arguments or unwritable
// output); 2 = the OBJ was written but the evaluation reported messages, such as
// a fillet that failed or a target tag that matched nothing.

#include <CsgGraph/Evaluate.hpp>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "Usage: csg2obj <graph.geom.json> <out.obj> [--preview | --deflection <linear> <angular> [<shortest edge>]]\n");
        return 1;
    }
    // Deflections are absolute, in the graph's units: large parts want a coarser
    // linear deflection than the presets, which suit parts a few units across.
    csg::TessellationQuality quality = csg::TessellationQuality::Fine();
    if (argc > 3 && std::strcmp(argv[3], "--preview") == 0)
        quality = csg::TessellationQuality::Preview();
    else if (argc > 5 && std::strcmp(argv[3], "--deflection") == 0)
        quality = {std::atof(argv[4]), std::atof(argv[5]), argc > 6 ? std::atof(argv[6]) : 0.0};

    const csg::EvalResult result = csg::EvaluateFile(argv[1], quality);
    for (const auto& error : result.errors)
        std::fprintf(stderr, "%s\n", error.c_str());
    if (!result.ok())
        return 1;

    std::ofstream out(argv[2]);
    if (!out) {
        std::fprintf(stderr, "Failed to open %s\n", argv[2]);
        return 1;
    }

    for (const csg::Vertex& v : result.mesh.vertices) {
        out << "v " << v.position[0] << ' ' << v.position[1] << ' ' << v.position[2] << '\n';
        out << "vn " << v.normal[0] << ' ' << v.normal[1] << ' ' << v.normal[2] << '\n';
        out << "vt " << v.uv[0] << ' ' << v.uv[1] << '\n';
    }
    // One OBJ group per face of the solid, named by its tags, so they show up in
    // any OBJ viewer. OBJ indices are 1-based, and its counter-clockwise front
    // faces match ours.
    const csg::Mesh& mesh = result.mesh;
    for (size_t f = 0; f < mesh.faces.size(); ++f) {
        const csg::MeshFace& face = mesh.faces[f];
        out << "g face" << f;
        for (uint32_t tag : face.tags)
            out << ' ' << mesh.faceTagNames[tag];
        out << '\n';
        for (uint32_t i = face.firstIndex; i + 2 < face.firstIndex + face.indexCount; i += 3) {
            out << 'f';
            for (uint32_t k = 0; k < 3; ++k) {
                const uint32_t n = mesh.indices[i + k] + 1;
                out << ' ' << n << '/' << n << '/' << n;
            }
            out << '\n';
        }
    }

    std::printf("%s: %u triangles in %.0f ms\n", argv[2], result.triangleCount(), result.evalMs);
    if (result.tube.valid())
        std::printf("tube: radius %g, degree %u, %u segments, length %g\n", result.tube.radius, result.tube.degree,
                    result.tube.segmentCount(), result.tube.lengths.back());
    return result.errors.empty() ? 0 : 2;
}
