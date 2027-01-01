cmake_minimum_required(VERSION 3.25)
project(CsgGraph VERSION 0.1.1 LANGUAGES CXX)

# Usable standalone or as a subproject (add_subdirectory / FetchContent). As a
# subproject it reuses OpenCASCADE and nlohmann_json targets the parent already
# defines, so the two never get built twice.

option(CSGGRAPH_BUILD_TESTS "Build CsgGraph's tests" ${PROJECT_IS_TOP_LEVEL})
option(CSGGRAPH_BUILD_EXAMPLES "Build CsgGraph's examples" ${PROJECT_IS_TOP_LEVEL})
option(CSGGRAPH_BUILD_TOOLS "Build CsgGraph's tools" ${PROJECT_IS_TOP_LEVEL})
set(CSGGRAPH_VERSION ${PROJECT_VERSION} CACHE STRING "The version the packages say they are")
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

# WebAssembly (cmake/wasi-sdk.cmake): the module and its JavaScript package are what is built.
if(CMAKE_SYSTEM_NAME STREQUAL "WASI")
    set(CSGGRAPH_BUILD_TESTS OFF)
    set(CSGGRAPH_BUILD_EXAMPLES OFF)
    set(CSGGRAPH_BUILD_TOOLS OFF)
    add_compile_options(-fwasm-exceptions) # (theirs too: errors are thrown through all of them)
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

# What a graph can hold (Schema.hpp), its name (Hash.hpp) and its pieces to collide with (Pieces.hpp): no OpenCASCADE,
# so tools that only check or write graphs need no CAD kernel.
add_library(CsgGraphCore STATIC src/Format.cpp src/Hash.cpp src/Pieces.cpp src/Schema.cpp)
add_library(CsgGraph::Core ALIAS CsgGraphCore)
target_compile_features(CsgGraphCore PUBLIC cxx_std_20)
target_include_directories(CsgGraphCore PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(CsgGraphCore PRIVATE nlohmann_json::nlohmann_json)

# PiecesRulesHash(): of the file as the repository keeps it (LF), so that every checkout gives the same.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/Pieces.cpp)
file(READ src/Pieces.cpp pieces_rules)
string(REPLACE "\r\n" "\n" pieces_rules "${pieces_rules}")
string(SHA256 pieces_rules_hash "${pieces_rules}")
set_source_files_properties(src/Pieces.cpp PROPERTIES COMPILE_DEFINITIONS CSGGRAPH_PIECES_RULES="${pieces_rules_hash}")

add_library(CsgGraph STATIC
    src/Document.cpp
    src/Evaluate.cpp
    src/EvaluatorProcess.cpp
    src/GraphValidation.cpp
    src/Parser.cpp
    src/Profile.cpp
    src/SceneAdapter.cpp
    src/ShapeChecks.cpp
    src/Tessellate.cpp
    src/Wire.cpp
)
add_library(CsgGraph::CsgGraph ALIAS CsgGraph)

target_compile_features(CsgGraph PUBLIC cxx_std_20)
target_include_directories(CsgGraph PUBLIC ${CMAKE_CURRENT_LIST_DIR}/include)

# OpenCASCADE and nlohmann are PRIVATE on purpose: nothing under include/ names
# either, so linking CsgGraph does not drag CAD types into the host.
target_link_libraries(CsgGraph PUBLIC CsgGraphCore PRIVATE nlohmann_json::nlohmann_json ${CSGGRAPH_OCCT_TOOLKITS})
# Static, but a host may link them into a shared library of its own
if(NOT CMAKE_SYSTEM_NAME STREQUAL "WASI")
    set_target_properties(CsgGraph CsgGraphCore PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif()
if(OpenCASCADE_INCLUDE_DIR)
    target_include_directories(CsgGraph SYSTEM PRIVATE ${OpenCASCADE_INCLUDE_DIR})
elseif(NOT CSGGRAPH_USE_SYSTEM_DEPS)
    # A source-built OCCT collects its headers here, and a parent project's own
    # find module may not have put that on the toolkit targets.
    target_include_directories(CsgGraph SYSTEM PRIVATE ${CMAKE_BINARY_DIR}/include/opencascade)
endif()

# The program an EvaluatorProcess starts: a host puts it beside its own.
if(CMAKE_SYSTEM_NAME MATCHES "^(Linux|Android)$")
    find_package(Threads REQUIRED)
    add_executable(csg_evaluator src/evaluator_main.cpp)
    target_link_libraries(csg_evaluator PRIVATE CsgGraph Threads::Threads)
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "WASI")
    enable_testing()
    add_subdirectory(wasm)
endif()

if(CSGGRAPH_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(CSGGRAPH_BUILD_TOOLS)
    add_subdirectory(tools)
endif()

# What a release's zip holds (cmake --install DIR --component CsgGraph --prefix TO). Not on Windows yet.
if(PROJECT_IS_TOP_LEVEL AND UNIX AND NOT CSGGRAPH_USE_SYSTEM_DEPS AND NOT CMAKE_SYSTEM_NAME STREQUAL "WASI")
    include(cmake/Install.cmake)
endif()

if(CSGGRAPH_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
