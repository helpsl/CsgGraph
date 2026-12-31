# The library as a WebAssembly module, and the package a page imports (csggraph.wasm, CsgGraph.mjs, its types):
#   cmake -S . -B DIR -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=cmake/wasi-sdk.cmake && cmake --build DIR
add_executable(csggraph_wasm CsgGraph.cpp Platform.cpp)
target_link_libraries(csggraph_wasm PRIVATE CsgGraph::CsgGraph nlohmann_json::nlohmann_json TKernel)
target_link_options(csggraph_wasm PRIVATE -mexec-model=reactor -Wl,-z,stack-size=8388608 -Wl,--strip-all
                    LINKER:--export=malloc LINKER:--export=free)

# wasi-sdk's C++ library comes without exceptions: then ours.
include(CheckCXXSourceCompiles)
set(CMAKE_REQUIRED_FLAGS -fwasm-exceptions)
check_cxx_source_compiles("int main(int n, char**) { try { if (n) throw n; } catch (int i) { return i; } return 0; }" CSGGRAPH_WASI_HAS_EXCEPTIONS)
unset(CMAKE_REQUIRED_FLAGS)
if(NOT CSGGRAPH_WASI_HAS_EXCEPTIONS)
    target_sources(csggraph_wasm PRIVATE Exceptions.cpp)
endif()

set(package ${CMAKE_BINARY_DIR}/package)
set_target_properties(csggraph_wasm PROPERTIES OUTPUT_NAME csggraph SUFFIX .wasm RUNTIME_OUTPUT_DIRECTORY ${package})
configure_file(package.json.in ${package}/package.json @ONLY NEWLINE_STYLE LF)
foreach(file wasm/CsgGraph.mjs wasm/CsgGraph.d.ts wasm/README.md LICENSE THIRD_PARTY.md)
    get_filename_component(name ${file} NAME)
    configure_file(${PROJECT_SOURCE_DIR}/${file} ${package}/${name} @ONLY NEWLINE_STYLE LF)
endforeach()
file(COPY ${CMAKE_BINARY_DIR}/data/licences/ DESTINATION ${package}/licences)

find_program(CSGGRAPH_NODE node)
if(CSGGRAPH_NODE)
    add_test(NAME CsgGraphWasmTest COMMAND ${CSGGRAPH_NODE} ${PROJECT_SOURCE_DIR}/tests/test_wasm.mjs ${package} ${PROJECT_SOURCE_DIR}/examples)
endif()
