# A project of its own that fetches a release's zip: cmake -S tests/package -B DIR -DCSGGRAPH_ZIP=FILE
cmake_minimum_required(VERSION 3.25)
project(CsgGraphPackageTest LANGUAGES CXX)

include(FetchContent)
FetchContent_Declare(CsgGraph URL ${CSGGRAPH_ZIP})
FetchContent_MakeAvailable(CsgGraph)
find_package(CsgGraph CONFIG REQUIRED PATHS ${csggraph_SOURCE_DIR} NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
message(STATUS "CsgGraph ${CsgGraph_VERSION}: ${CsgGraph_COMPILER}, ${CsgGraph_CXX_LIBRARY}")

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# As a host's plug-in would be: the library inside a shared one, loaded by a program that knows nothing of it
add_library(probe SHARED probe.cpp)
target_link_libraries(probe PRIVATE CsgGraph::CsgGraph)
add_executable(package_test main.cpp)
target_link_libraries(package_test PRIVATE ${CMAKE_DL_LIBS})

enable_testing()
add_test(NAME CsgGraphPackageTest COMMAND package_test $<TARGET_FILE:probe>
         ${CMAKE_CURRENT_LIST_DIR}/../../examples/bearing_bracket.geom.json $<TARGET_FILE:CsgGraph::csg_evaluator>)
