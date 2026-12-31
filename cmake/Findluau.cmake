include(FetchContent)
if(NOT COMMAND generate_attribution)
  include(${CMAKE_CURRENT_LIST_DIR}/Attribution.cmake)
endif()

# A host that uses luau too can declare it the same way: whichever is configured
# first provides the one copy both link.
FetchContent_Declare(
  luau
  SYSTEM
  GIT_REPOSITORY https://github.com/luau-lang/luau.git
  GIT_TAG 0.744
  SOURCE_DIR "${FETCHCONTENT_SRC_DIR}/luau"
)

set(LUAU_BUILD_CLI OFF CACHE BOOL "Disable luau CLI" FORCE)
set(LUAU_BUILD_TESTS OFF CACHE BOOL "Disable luau tests" FORCE)
set(LUAU_BUILD_WEB OFF CACHE BOOL "Disable luau web" FORCE)

FetchContent_MakeAvailable(luau)

if(TARGET Luau.VM AND NOT TARGET luau::Luau.VM)
  add_library(luau::Luau.VM ALIAS Luau.VM)
  add_library(luau::Luau.Compiler ALIAS Luau.Compiler)
  add_library(luau::Luau.Ast ALIAS Luau.Ast)
  add_library(luau::Luau.CodeGen ALIAS Luau.CodeGen)
endif()

# Optimised even in Debug: design solvers run in the interpreter.
if(NOT MSVC)
  foreach(target Luau.VM Luau.Compiler Luau.Ast Luau.Common)
    if(TARGET ${target})
      target_compile_options(${target} PRIVATE $<$<CONFIG:Debug>:-O2>)
    endif()
  endforeach()
endif()

generate_attribution("luau" "0.744" "https://github.com/luau-lang/luau" "MIT" "Roblox" "${luau_SOURCE_DIR}/LICENSE.txt" "c7c6f287cc2594eec205aac1a5561d2a9d12c375483aff6b32f379da99544f84")

set(luau_FOUND TRUE)
