include(FetchContent)
if(NOT COMMAND generate_attribution)
  include(${CMAKE_CURRENT_LIST_DIR}/Attribution.cmake)
endif()

FetchContent_Declare(
  json
  SYSTEM
  GIT_REPOSITORY https://github.com/nlohmann/json.git
  GIT_TAG 55f93686c01528224f448c19128836e7df245f72 #v3.12.0
  SOURCE_DIR "${FETCHCONTENT_SRC_DIR}/json"
)
FetchContent_MakeAvailable(json)

generate_attribution("nlohmann/json" "3.12.0" "https://github.com/nlohmann/json" "MIT" "Niels Lohmann" "${json_SOURCE_DIR}/LICENSE.MIT" "46a65cffd1ea955132d95a8dd921640714a8d6b537d2e4e482d31145ae95b603")
# Embedded dependencies
generate_attribution("nlohmann/json (UTF-8 Decoder)" "" "https://bjoern.hoehrmann.de/" "MIT" "Bjoern Hoehrmann" "${json_SOURCE_DIR}/LICENSES/MIT.txt" "b85dcd3e453d05982552c52b5fc9e0bdd6d23c6f8e844b984a88af32570b0cc0")
generate_attribution("nlohmann/json (Grisu2)" "" "https://florian.loitsch.com/" "MIT" "Florian Loitsch" "${json_SOURCE_DIR}/LICENSES/MIT.txt" "b85dcd3e453d05982552c52b5fc9e0bdd6d23c6f8e844b984a88af32570b0cc0")
generate_attribution("nlohmann/json (Hedley)" "" "https://nemequ.github.io/hedley/" "CC0-1.0" "Evan Nemerson" "" "")
generate_attribution("nlohmann/json (Google Abseil)" "" "https://github.com/abseil/abseil-cpp" "Apache 2.0" "The Abseil Authors" "${json_SOURCE_DIR}/LICENSES/Apache-2.0.txt" "074e6e32c86a4c0ef8b3ed25b721ca23aca83df277cd88106ef7177c354615ff")

set(json_FOUND TRUE)
