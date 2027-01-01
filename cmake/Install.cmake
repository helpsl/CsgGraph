# The library as a folder another project can use: static CsgGraph, and OpenCASCADE as shared libraries, which its
# licence asks can be replaced. A component of its own, as OpenCASCADE's build installs far more than is needed.
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
set(CMAKE_INSTALL_DEFAULT_COMPONENT_NAME CsgGraph)

# (CSGGRAPH_OCCT_TOOLKITS, and those they need in turn)
set(CSGGRAPH_PACKAGED_TOOLKITS TKFillet TKOffset TKMesh TKBool TKBO TKPrim TKShHealing TKTopAlgo TKGeomAlgo TKBRep
    TKGeomBase TKG3d TKG2d TKMath TKernel)
# Found beside each other, wherever the folder is put
set_target_properties(${CSGGRAPH_PACKAGED_TOOLKITS} PROPERTIES INSTALL_RPATH "$ORIGIN")

# (the NDK adds -g to every build: three quarters of these two, and --strip leaves it in them)
foreach(library CsgGraph CsgGraphCore)
    target_compile_options(${library} PRIVATE $<$<AND:$<PLATFORM_ID:Android>,$<CONFIG:Release>>:-g0>)
endforeach()
install(TARGETS CsgGraph CsgGraphCore ARCHIVE DESTINATION lib)
install(TARGETS ${CSGGRAPH_PACKAGED_TOOLKITS} LIBRARY DESTINATION lib)
install(DIRECTORY include/CsgGraph DESTINATION include)
install(FILES schema/csg_graph.schema.json ${CMAKE_BINARY_DIR}/build.txt DESTINATION share/CsgGraph)
install(FILES LICENSE README.md THIRD_PARTY.md ${CMAKE_BINARY_DIR}/attributions.md DESTINATION share/doc/CsgGraph)
install(DIRECTORY ${CMAKE_BINARY_DIR}/data/licences DESTINATION share/doc/CsgGraph/data)

foreach(program csg2obj csg_check csg_schema)
    if(TARGET ${program})
        set_target_properties(${program} PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
        install(TARGETS ${program} RUNTIME DESTINATION bin)
    endif()
endforeach()

# The API is C++, so a host has to know what made it: said in share/CsgGraph/build.txt, and by find_package.
set(CSGGRAPH_BUILD_COMPILER "${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
separate_arguments(flags UNIX_COMMAND "${CMAKE_CXX_FLAGS}")
if(CMAKE_CXX_COMPILER_TARGET)
    list(APPEND flags --target=${CMAKE_CXX_COMPILER_TARGET})
endif()
execute_process(COMMAND ${CMAKE_CXX_COMPILER} ${flags} -std=c++20 -x c++ -include version -dM -E /dev/null
                OUTPUT_VARIABLE macros COMMAND_ERROR_IS_FATAL ANY)
if(macros MATCHES "#define _LIBCPP_VERSION ([0-9]+)")
    set(CSGGRAPH_BUILD_CXX_LIBRARY "libc++ ${CMAKE_MATCH_1}")
elseif(macros MATCHES "#define _GLIBCXX_RELEASE ([0-9]+)")
    set(CSGGRAPH_BUILD_CXX_LIBRARY "libstdc++ ${CMAKE_MATCH_1}")
else()
    message(FATAL_ERROR "Which C++ standard library is this?")
endif()
if(ANDROID)
    string(APPEND CSGGRAPH_BUILD_CXX_LIBRARY " (${CMAKE_ANDROID_STL_TYPE}, NDK ${CMAKE_ANDROID_NDK_VERSION}, API level ${ANDROID_PLATFORM_LEVEL})")
else()
    execute_process(COMMAND getconf GNU_LIBC_VERSION OUTPUT_VARIABLE libc OUTPUT_STRIP_TRAILING_WHITESPACE)
    string(APPEND CSGGRAPH_BUILD_CXX_LIBRARY " (${libc})")
endif()
file(WRITE ${CMAKE_BINARY_DIR}/build.txt "CsgGraph ${CSGGRAPH_VERSION}
System: ${CMAKE_SYSTEM_NAME} ${CMAKE_SYSTEM_PROCESSOR}
Compiler: ${CSGGRAPH_BUILD_COMPILER}
C++ standard library: ${CSGGRAPH_BUILD_CXX_LIBRARY}
Flags: -fPIC -ffp-contract=off
OpenCASCADE: 7.8.1, shared
")
message(STATUS "CsgGraph's package: ${CSGGRAPH_BUILD_COMPILER}, ${CSGGRAPH_BUILD_CXX_LIBRARY}")

if(TARGET csg_evaluator)
    # (it is put beside the host's own program, and there finds OpenCASCADE beside it too)
    set_target_properties(csg_evaluator PROPERTIES INSTALL_RPATH "$ORIGIN:$ORIGIN/../lib")
    install(TARGETS csg_evaluator RUNTIME DESTINATION bin)
endif()

configure_package_config_file(cmake/CsgGraphConfig.cmake.in ${CMAKE_BINARY_DIR}/CsgGraphConfig.cmake
                              INSTALL_DESTINATION lib/cmake/CsgGraph)
write_basic_package_version_file(${CMAKE_BINARY_DIR}/CsgGraphConfigVersion.cmake VERSION ${CSGGRAPH_VERSION}
                                 COMPATIBILITY SameMinorVersion)
install(FILES ${CMAKE_BINARY_DIR}/CsgGraphConfig.cmake ${CMAKE_BINARY_DIR}/CsgGraphConfigVersion.cmake
        DESTINATION lib/cmake/CsgGraph)
