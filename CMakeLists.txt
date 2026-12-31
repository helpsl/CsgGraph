cmake_minimum_required(VERSION 3.25)
project(CsgGraph VERSION 0.1.0 LANGUAGES CXX)

# Usable standalone or as a subproject (add_subdirectory / FetchContent). As a
# subproject it reuses OpenCASCADE and nlohmann_json targets the parent already
# defines, so the two never get built twice.

option(CSGGRAPH_BUILD_TESTS "Build CsgGraph's tests" ${PROJECT_IS_TOP_LEVEL})
option(CSGGRAPH_BUILD_EXAMPLES "Build CsgGraph's examples" ${PROJECT_IS_TOP_LEVEL})
option(CSGGRAPH_BUILD_TOOLS "Build csg_design" ${PROJECT_IS_TOP_LEVEL})
option(CSGGRAPH_USE_SYSTEM_DEPS "Use installed OpenCASCADE and nlohmann_json instead of fetching them" OFF)

if(PROJECT_IS_TOP_LEVEL)
    set(CMAKE_CXX_STANDARD 23)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
    if(NOT FETCHCONTENT_SRC_DIR)
        set(FETCHCONTENT_SRC_DIR "${CMAKE_CURRENT_LIST_DIR}/.external_sources")
    endif()
    set(FETCHCONTENT_UPDATES_DISCONNECTED ON)
endif()

# No fused multiply-adds: on ARM64 clang and GCC merge a * b + c into one rounding, and OpenCASCADE's
# booleans then lose geometry (a loft cut by a box came back empty) or leave reversed slivers.
# Baseline x86-64 has none, so this also keeps the two alike. Set before the dependencies: it is theirs.
if(NOT MSVC)
    add_compile_options(-ffp-contract=off)
endif()

list(PREPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_LIST_DIR}/cmake")

set(CSGGRAPH_OCCT_TOOLKITS TKernel TKMath TKBRep TKGeomBase TKGeomAlgo TKTopAlgo TKPrim TKBO TKMesh TKOffset TKFillet)

if(NOT TARGET TKernel)
    if(CSGGRAPH_USE_SYSTEM_DEPS)
        find_package(OpenCASCADE CONFIG REQUIRED)
    else()
        find_package(opencascade REQUIRED)
    endif()
endif()

if(NOT TARGET nlohmann_json::nlohmann_json)
    if(CSGGRAPH_USE_SYSTEM_DEPS)
        find_package(nlohmann_json CONFIG REQUIRED)
    else()
        find_package(json REQUIRED)
    endif()
endif()

if(NOT TARGET Luau.VM)
    find_package(luau REQUIRED)
endif()

# Expressions and design modules (Design.hpp), and what a graph can hold (Schema.hpp): Luau and nlohmann, no OpenCASCADE,
# so tools that only resolve or check a design need no CAD kernel.
add_library(CsgGraphDesign STATIC src/Design.cpp src/Pieces.cpp src/Schema.cpp)
add_library(CsgGraph::Design ALIAS CsgGraphDesign)
target_compile_features(CsgGraphDesign PUBLIC cxx_std_20)
target_include_directories(CsgGraphDesign PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(CsgGraphDesign PRIVATE nlohmann_json::nlohmann_json Luau.VM Luau.Compiler)

add_library(CsgGraph STATIC
    src/Document.cpp
    src/Evaluate.cpp
    src/GraphValidation.cpp
    src/Parser.cpp
    src/Profile.cpp
    src/SceneAdapter.cpp
    src/ShapeChecks.cpp
    src/Tessellate.cpp
)
add_library(CsgGraph::CsgGraph ALIAS CsgGraph)

target_compile_features(CsgGraph PUBLIC cxx_std_20)
target_include_directories(CsgGraph PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)

# OpenCASCADE and nlohmann are PRIVATE on purpose: nothing under include/ names
# either, so linking CsgGraph does not drag CAD types into the host.
target_link_libraries(CsgGraph PUBLIC CsgGraphDesign PRIVATE nlohmann_json::nlohmann_json ${CSGGRAPH_OCCT_TOOLKITS})
if(OpenCASCADE_INCLUDE_DIR)
    target_include_directories(CsgGraph SYSTEM PRIVATE ${OpenCASCADE_INCLUDE_DIR})
elseif(NOT CSGGRAPH_USE_SYSTEM_DEPS)
    # A source-built OCCT collects its headers here, and a parent project's own
    # find module may not have put that on the toolkit targets.
    target_include_directories(CsgGraph SYSTEM PRIVATE ${CMAKE_BINARY_DIR}/include/opencascade)
endif()

if(CSGGRAPH_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(CSGGRAPH_BUILD_TOOLS)
    add_subdirectory(tools)
endif()

if(CSGGRAPH_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
