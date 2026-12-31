# Portable Git patch runner for FetchContent/ExternalProject
if (NOT PATCH_FILE)
    message(FATAL_ERROR "PATCH_FILE not specified")
endif()

message("Running git reset --hard...")
execute_process(
    COMMAND git reset --hard
    RESULT_VARIABLE reset_result
)
if (NOT reset_result EQUAL 0)
    message(FATAL_ERROR "git reset --hard failed with code ${reset_result}")
endif()

message("Running git apply for patch: ${PATCH_FILE}...")
execute_process(
    COMMAND git apply --ignore-whitespace "${PATCH_FILE}"
    RESULT_VARIABLE apply_result
)
if (NOT apply_result EQUAL 0)
    message(FATAL_ERROR "git apply failed with code ${apply_result}")
endif()
