# CsgGraph

CsgGraph turns a part described in JSON into a triangle mesh. The description is a graph of solid-modelling
operations (boxes, profiles, sweeps, cuts, fillets), evaluated by the CAD kernel
[OpenCASCADE](https://dev.opencascade.org). It is a C++ library for games, engines and tools that build their
parts from data.

![A bearing bracket: a rounded base plate with four counterbored holes, and a ribbed boss with a stepped bore](docs/bearing_bracket.png)

That is [`examples/bearing_bracket.geom.json`](examples/bearing_bracket.geom.json), its bore and bolt holes coloured
by the tags the graph gives them. In outline:

```json
{"operation": {"type": "Cut",
  "objects": [{"type": "Fillet", "radius": 4, "edgesBetween": ["deck", "upright"], "shape": {"...": "the plate and the boss"}},
              {"...": "the rib"}],
  "tools": [{"type": "MakeCylinder", "radius": 16, "height": 60, "faceTags": {"Lateral": "bore"}},
            {"type": "Instance", "ref": "bolt_hole", "transform": {"translation": [-50, -26, 0]}}]}}
```

- **Parts as data.** A graph follows [`schema/csg_graph.schema.json`](schema/csg_graph.schema.json) and can hold
  a library of its own shapes. It holds values only: formulas and scripts belong to whatever writes the graph.
- **Tags** name faces and edges, for later operations and for the host (materials, picking).
- **Messages name the node** they are about, and booleans are compared with the shapes they were made of.
- **Pieces to collide with**: the same graph as boxes, cylinders and convex hulls, without making the solid.

The public headers name no OpenCASCADE, nlohmann or host-engine types. The
dependencies are private, so linking CsgGraph does not leak them into your
project.

## Integrating

Use only as much as you need:

| You want to... | Use | Header |
|---|---|---|
| Turn a graph into a mesh | `csg::EvaluateFile` / `csg::EvaluateJson` | `CsgGraph/Evaluate.hpp` |
| The same, safe from a graph that crashes, hangs or takes all the memory | `csg::EvaluatorProcess` (Linux) | `CsgGraph/EvaluatorProcess.hpp` |
| Bake every graph referenced by your scene tree | implement `csg::SceneAdapter`, call `csg::BakeScene` | `CsgGraph/SceneAdapter.hpp` |
| Read a graph node by node | `csg::Document` | `CsgGraph/Document.hpp` |
| Name a graph by what is in it, to keep its mesh | `csg::Sha256Hex(csg::CanonicalJson(...))` | `CsgGraph/Hash.hpp` |
| Get simple solids for physics | `csg::PiecesOfJson` | `CsgGraph/Pieces.hpp` |
| List every operation and its properties | `csg::Operations` | `CsgGraph/Schema.hpp` |

### 1. Graph → mesh

```cpp
#include <CsgGraph/Evaluate.hpp>

csg::EvalResult r = csg::EvaluateFile("part.geom.json", csg::TessellationQuality::Preview());
for (const auto& e : r.errors) log(e);   // never throws; all failures land here
if (r.ok())
    upload(r.mesh);                      // csg::Mesh -> your model type
```

`csg::Mesh` is an indexed triangle list. Each vertex has a position, normal,
uv and tangent (w holds the bitangent sign). Triangles wind counter-clockwise
when seen from outside the solid. Converting it to your own model type is a
single loop. See [`examples/csg2obj.cpp`](examples/csg2obj.cpp) for a complete
converter to Wavefront OBJ (`csg2obj graph.json out.obj [--preview]`; exits 0
when clean, 1 on failure, 2 when the mesh was written but messages were
reported).

Graphs are validated before evaluation: a missing parameter, an unknown
operation or a property the schema does not define (a typo such as `radius2`)
is an error. Messages that start with `Warning:` accompany a mesh that was
still built. Examples: a fillet target tag that matches no edge, or a `Fuse`
that left separate solids because a shape doesn't touch the rest (a floating
feature; `"separate": true` on the `Fuse` says they are meant to be apart).

The graph's tags come through too, so a host can tell which triangles are the
`bore` or where the edge `lip` runs (for picking, highlighting or per-tag
materials):

- `mesh.faces` lists every face of the solid in index order: its triangles'
  index range, its vertex range, and its tags (ids into `mesh.faceTagNames`).
- `mesh.edges` lists the solid's edges as polylines through mesh vertices
  (ranges into `mesh.edgeIndices`), with tags into `mesh.edgeTagNames`. Seams
  of closed surfaces and a sphere's poles are not edges and are left out.

```cpp
for (const csg::MeshFace& f : r.mesh.faces)
    for (uint32_t tag : f.tags)
        if (r.mesh.faceTagNames[tag] == "bore")
            highlight(f.firstIndex, f.indexCount);   // triangles of the bore
```

### 2. Your tree → models

Implement four methods over whatever tree you have: a scene graph, an ECS
hierarchy or a JSON document. `NodeHandle` is a `uint64_t` the library never
interprets. Store a pointer, an entity id or an index in it.

```cpp
#include <CsgGraph/SceneAdapter.hpp>

class MyAdapter : public csg::SceneAdapter {
    csg::NodeHandle root() override;
    std::vector<csg::NodeHandle> children(csg::NodeHandle) override;
    std::filesystem::path graphPath(csg::NodeHandle) override;      // empty = no graph
    void attachModel(csg::NodeHandle, const csg::EvalResult&) override;
    void reportError(csg::NodeHandle, const std::string&) override; // optional
};

csg::BakeSummary s = csg::BakeScene(adapter, {.baseDirectory = sceneDir});
```

`BakeScene` walks the tree depth-first. It evaluates each distinct graph file
once, however many nodes reference it, and passes those nodes the same
`EvalResult`, so you can cache your converted model by its address.
[`tests/test_scene_adapter.cpp`](tests/test_scene_adapter.cpp) is a minimal
working adapter.

### 3. Reading a graph

`csg::Document` loads a graph, validates it, evaluates it and gives back its
JSON. `flatten()` lists its nodes as `NodeView`s, addressed by JSON pointer
(`/operation/tools/1`), each carrying its parameters as a `csg::Params`.

`Document` is not an editor. A host that edits graphs holds them in its own
tree and gives CsgGraph the JSON to evaluate; edits, undo and saving are the host's.

`csg::Params` is a deliberately small key/value set: string, number, bool or
number array. Convert it to your property-editor type at the boundary.

## Modelling

A graph is a tree of operations: primitives (`MakeBox`, `MakeCylinder`,
`MakeCone`, `MakeSphere`, `MakeTorus`, `MakeWedge`, `MakePipe`,
`MakePolygonPrism`), booleans (`Fuse`, `Cut`, `Common`), modifiers (`Fillet`,
`Chamfer`, `MakeShell`, `MakeOffset`, `Mirror`, patterns) and library
`Instance`s. `CsgGraph/Schema.hpp` describes them all, with every property's
kind, limits and default: a host makes its component types from it, validation
goes by it, and `csg_schema` writes it out as
[`schema/csg_graph.schema.json`](schema/csg_graph.schema.json) (don't edit that).

**Shaped solids** start from a **profile**: a closed 2-D outline given as rows
of `[x, y]` or `[x, y, r]`, all the same width, where `r` rounds that corner.
With `"smooth": true`, a closed spline passes through the points instead.
`"curves": [{"from": i, "to": j, "startTangent": [x, y], "endTangent": [x, y]}]`
makes only points i to j (0-based) one smooth curve, the rest straight: a tank's
dome on its wall, a nozzle's bell. Draw curves this way, not as short straight
lines: those are real flats, and show as facets however finely they are meshed.

| Operation | Makes | Named faces / edges |
|---|---|---|
| `Extrude` | the profile pushed `height` along +Z | Top, Bottom, Side / Top_Edge, Bottom_Edge |
| `Revolve` | the profile (x = radius, y = height) turned about Z, 360° unless `angleDegrees` | Surface, Start, End |
| `Sweep` | the profile (or, with `radius`, an exact circle, which meshes far lighter than a smooth profile) carried along `pathPoints` (`pathType` Linear or Spline; a Spline is fitted to the points, up to degree 8, or with `interpolate` true a cubic exactly through them: steadier on dense or uneven points); `trihedron` CorrectedFrenet (default) or Discrete, the profile's frame along the path (Discrete builds long splines that CorrectedFrenet fails or approximates loosely), kept square to the path; `corners` Right (mitred) or Round (tori) joins a polyline path's segments into one valid solid; `bendRadius` rounds a Linear path's corners with true arcs, as a bent pipe (cylinders and tori: fewer faces than a faceted bend; an error if a bend is longer than its leg) | Lateral, StartCap, EndCap / StartCap_Edge, EndCap_Edge |
| `Loft` | a skin through two or more `Profile` sections in `shapes`, each placed by its transform (`ruled` for flat sides) | Lateral, Bottom, Top / Bottom_Edge, Top_Edge |

```json
{"type": "Revolve", "profile": [[0, 0, 0], [30, 0, 3], [20, 150, 6], [0, 150, 0]]}
```

**Rounding edges.** `Fillet` and `Chamfer` act on edges named by
`targetEdges`, and on any combination of these selectors:
- `"allEdges": true`;
- `"edgesOfFaces": ["tag", ...]`: edges bounding faces with those tags;
- `"edgesBetween": ["a", "b"]`: edges where an `a` face meets a `b` face;
- `"edgesParallelTo": [x, y, z]`: straight edges along that direction
  (within `parallelToleranceDegrees`, default 5).

Selectors reach edges that booleans create, which `targetEdges` cannot
name. The rounds themselves can be tagged through `faceTags {"Generated": ...}`.

**Patterns keep tags.** Every copy made by `LinearPattern` or `CircularPattern`
carries the original's face and edge tags.

**Tags are scoped.** An operation only renames, keeps or drops tags on its own
shape. A `Fillet` on one child of a `Fuse` leaves its siblings' tags alone,
and `ClearTags` (`mode` `keep` or `remove`) affects only the faces and edges
of its `shape`. A part can therefore end in a `ClearTags` `keep` that lists
the tags it exports, its interface to whatever places it.

**Messages name their node** as a JSON pointer: `(at /operation/tools/1)`, or `(at /library/knob)`
within a library graph.

**Boolean results are checked.** Booleans leave their inputs untouched, so
library shapes shared by several `Instance`s are never altered. If a result
is not a valid solid, which can happen when solids barely touch or graze
tangentially, it is rebuilt once with a 0.001 fuzzy tolerance. If it is
still invalid, a `Warning:` says so.

A valid solid can still lack a piece or a cut. Points along lines through every input are
therefore compared with the result: `Warning: Check: Cut came out wrong: tools/1 did not cut all it reaches`.
The lines are samples: a small loss between them can go unseen. A solid's mesh must also be closed:
`Warning: Check: the mesh is not closed` means a face is missing, doubled or turned over. The mesh is
returned all the same. Messages of these checks begin with `csg::kCheckWarning`.

## Building

Requires CMake 3.25+ and a C++ compiler: C++23 to build CsgGraph by itself, C++20 as part of another project.

```sh
cmake --preset linux-debug          # or x64-debug on Windows
cmake --build --preset linux-debug
ctest --preset linux-debug
```

By default, OpenCASCADE 7.8.1 and nlohmann/json are fetched and built from
source (OpenCASCADE takes a while the first time) into `.external_sources/` (override with `-DFETCHCONTENT_SRC_DIR=...`).
To use an installed OpenCASCADE and nlohmann/json instead, pass `-DCSGGRAPH_USE_SYSTEM_DEPS=ON`.

### As a subproject

```cmake
FetchContent_Declare(CsgGraph SOURCE_DIR ${CMAKE_SOURCE_DIR}/../CsgGraph)  # or GIT_REPOSITORY
FetchContent_MakeAvailable(CsgGraph)
target_link_libraries(my_app PRIVATE CsgGraph::CsgGraph)
```

If the parent project already defines the OpenCASCADE toolkit targets
(`TKernel`, ...) or `nlohmann_json::nlohmann_json`, CsgGraph reuses them
instead of building its own. Tests and examples are built only when CsgGraph
is the top-level project (`CSGGRAPH_BUILD_TESTS`, `CSGGRAPH_BUILD_EXAMPLES`).

### From a release

Each [release](https://github.com/helpsl/CsgGraph/releases) has a zip for each platform, so that neither CsgGraph nor
OpenCASCADE has to be compiled, and the JavaScript package (`helpsl-csggraph-1.2.3.tgz`).

```cmake
FetchContent_Declare(CsgGraph
    URL https://github.com/helpsl/CsgGraph/releases/download/v1.2.3/csggraph-linux-x64-1.2.3.zip
    URL_HASH SHA256=...)   # the release's page shows it
FetchContent_MakeAvailable(CsgGraph)
find_package(CsgGraph CONFIG REQUIRED PATHS ${csggraph_SOURCE_DIR} NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
target_link_libraries(my_app PRIVATE CsgGraph::CsgGraph)
```

The API is C++, so the host's compiler and C++ standard library have to go with those of the zip:

| Zip | Compiler | C++ standard library | Runs on |
|---|---|---|---|
| `linux-x64`, `linux-arm64` | clang 18 | libstdc++ 13; hosts use it or a newer one, with GCC or clang, as C++20 or C++23 (tested with 13 and 16) | glibc 2.39 (Ubuntu 24.04) or newer |
| `android-arm64-v8a`, `android-x86_64` | clang 18, of NDK r27 | its libc++, shared: `-DANDROID_STL=c++_shared`, with NDK r27 or newer | API level 29 or newer |

The exact versions are in the zip's `share/CsgGraph/build.txt`, and in `CsgGraph_COMPILER` and `CsgGraph_CXX_LIBRARY` after
`find_package`. All are built with `-ffp-contract=off`. A zip holds the headers, the library (static, and fit to go into
a shared library), OpenCASCADE as shared libraries, the schema, the licences, `csg_evaluator`
(the target `CsgGraph::csg_evaluator`), and for Linux `csg2obj`, `csg_check` and `csg_schema`. A host ships the `libTK*.so`
files and `csg_evaluator` beside its own program, and on Android `libc++_shared.so` as well. (An Android app may start
only programs that were installed with its libraries: pack it under a name such as `libcsg_evaluator.so`.)

Publishing a release with a tag `v1.2.3` builds and attaches these (`.github/workflows/build.yml`).

### For a web page

```sh
cmake -S . -B .build/wasm -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=cmake/wasi-sdk.cmake
cmake --build .build/wasm
ctest --test-dir .build/wasm
```

makes `.build/wasm/package`, the JavaScript package `@helpsl/csggraph`: a WebAssembly module, what loads and calls it,
and its types. [`wasm/README.md`](wasm/README.md) says how a page uses it. The toolchain,
[wasi-sdk](https://github.com/WebAssembly/wasi-sdk) 25, is fetched unless `WASI_SDK_PREFIX` names one.

## Layout

```
include/CsgGraph/   public API
src/                parser, validation, tessellation (OpenCASCADE stays here)
wasm/               the WebAssembly module and its JavaScript package
schema/             the graph file format, written by csg_schema
examples/           csg2obj (graph -> OBJ, the smallest complete integration) and a graph to try it on
tools/              csg_check (checks graphs and scenes), csg_schema, csg_tess_report
tests/              dependency-free checks, run by ctest
```

## Licence

Copyright 2026 Lawrence Helps. Under the Apache License 2.0: see [LICENSE](LICENSE).

The build fetches OpenCASCADE (LGPL 2.1 with an exception) and nlohmann/json (MIT).
[THIRD_PARTY.md](THIRD_PARTY.md) says what that means for a program you distribute.
