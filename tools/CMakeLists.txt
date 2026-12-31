# csg_design: resolves parametric graphs and evaluates design modules without
# OpenCASCADE (Design.hpp), for the checks and for comparing against the fixture.
add_executable(csg_design csg_design.cpp)
target_link_libraries(csg_design PRIVATE CsgGraph::Design nlohmann_json::nlohmann_json)

# csg_schema: writes schema/csg_graph.schema.json from Schema.hpp's description.
add_executable(csg_schema csg_schema.cpp)
target_link_libraries(csg_schema PRIVATE CsgGraph::Design)

# csg_check: graphs load, flatten and validate, and a scene's graph paths
# resolve; it evaluates nothing, so whole repositories check in seconds.
add_executable(csg_check csg_check.cpp)
target_link_libraries(csg_check PRIVATE CsgGraph::CsgGraph nlohmann_json::nlohmann_json)

# csg_tess_report: a scene's graphs' triangle counts, now and with the
# experimental tessellation options (unified faces, small-part angle).
add_executable(csg_tess_report csg_tess_report.cpp)
target_link_libraries(csg_tess_report PRIVATE CsgGraph::CsgGraph nlohmann_json::nlohmann_json)
