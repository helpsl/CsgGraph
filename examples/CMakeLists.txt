# csg2obj: the smallest complete integration -- evaluate a graph and convert the
# mesh into another model format.
add_executable(csg2obj csg2obj.cpp)
target_link_libraries(csg2obj PRIVATE CsgGraph::CsgGraph)
