include(FetchContent)
if(NOT COMMAND generate_attribution)
  include(${CMAKE_CURRENT_LIST_DIR}/Attribution.cmake)
endif()

# For WebAssembly only the sources are fetched, and built by OpenCascadeWasi.cmake: there is no CMakeLists.txt in "src".
if(CMAKE_SYSTEM_NAME STREQUAL "WASI")
  set(sources_only SOURCE_SUBDIR src)
endif()

FetchContent_Declare(
  opencascade
  ${sources_only}
  SYSTEM
  GIT_REPOSITORY https://github.com/Open-Cascade-SAS/OCCT.git
  GIT_TAG V7_8_1
  SOURCE_DIR "${FETCHCONTENT_SRC_DIR}/opencascade"
  GIT_CONFIG core.longpaths=true
  GIT_PROGRESS TRUE
  PATCH_COMMAND ${CMAKE_COMMAND} -DPATCH_FILE=${CMAKE_CURRENT_LIST_DIR}/opencascade.patch -P ${CMAKE_CURRENT_LIST_DIR}/ApplyGitPatch.cmake
)

# Major Modules
set(BUILD_MODULE_Visualization OFF CACHE BOOL "" FORCE)
set(BUILD_MODULE_ApplicationFramework OFF CACHE BOOL "" FORCE)
set(BUILD_MODULE_DETools OFF CACHE BOOL "" FORCE)
set(BUILD_MODULE_Draw OFF CACHE BOOL "" FORCE)
set(BUILD_MODULE_DataExchange OFF CACHE BOOL "" FORCE)
# (none: STEP and the document toolkits pull in the display code, which needs the X11 headers)
set(BUILD_ADDITIONAL_TOOLKITS "" CACHE STRING "" FORCE)

# 3rd-Party Dependencies
set(USE_TCL OFF CACHE BOOL "" FORCE)
set(USE_TK OFF CACHE BOOL "" FORCE)
set(USE_XLIB OFF CACHE BOOL "" FORCE)
set(USE_FREETYPE OFF CACHE BOOL "" FORCE)
set(USE_FREEIMAGE OFF CACHE BOOL "" FORCE)
set(USE_OPENGL OFF CACHE BOOL "" FORCE)
set(USE_GLES2 OFF CACHE BOOL "" FORCE)
set(USE_D3D OFF CACHE BOOL "" FORCE)
set(USE_VTK OFF CACHE BOOL "" FORCE)
set(USE_TBB OFF CACHE BOOL "" FORCE)
set(USE_EIGEN OFF CACHE BOOL "" FORCE)
set(USE_RAPIDJSON OFF CACHE BOOL "" FORCE)
set(USE_DRACO OFF CACHE BOOL "" FORCE)
set(USE_FFMPEG OFF CACHE BOOL "" FORCE)
set(USE_OPENVR OFF CACHE BOOL "" FORCE)

# Build & Installation Options
set(BUILD_LIBRARY_TYPE "Shared" CACHE STRING "" FORCE)
set(BUILD_DOC_Overview OFF CACHE BOOL "" FORCE)
set(BUILD_SAMPLES_MFC OFF CACHE BOOL "" FORCE)
set(BUILD_SAMPLES_QT OFF CACHE BOOL "" FORCE)
set(BUILD_RESOURCES OFF CACHE BOOL "" FORCE)
set(INSTALL_SAMPLES OFF CACHE BOOL "" FORCE)
set(INSTALL_TEST_CASES OFF CACHE BOOL "" FORCE)

FetchContent_MakeAvailable(opencascade)

# Generate License Attribution
generate_attribution("OpenCASCADE" "7.8.1" "https://github.com/Open-Cascade-SAS/OCCT" "LGPL" "Open CASCADE S.A.S." "${opencascade_SOURCE_DIR}/LICENSE_LGPL_21.txt" "e237fa56668030e928551ddd60f05df5fe957f75eab874bbd017e085ed722e7c" "${opencascade_SOURCE_DIR}/OCCT_LGPL_EXCEPTION.txt")

set(opencascade_FOUND TRUE)

if(CMAKE_SYSTEM_NAME STREQUAL "WASI")
  include(${CMAKE_CURRENT_LIST_DIR}/OpenCascadeWasi.cmake)
  return()
endif()

# Fix OpenCascade targets so they natively propagate their include directories to consumers
set(OCCT_MODULES TKMath TKernel TKPrim TKTopAlgo TKBO TKBRep TKMesh TKGeomAlgo TKGeomBase TKBool TKOffset TKFillet)
foreach(occt_target IN LISTS OCCT_MODULES)
    if(TARGET ${occt_target})
        target_include_directories(${occt_target} INTERFACE "$<BUILD_INTERFACE:${CMAKE_BINARY_DIR}/include/opencascade>")
    endif()
endforeach()
