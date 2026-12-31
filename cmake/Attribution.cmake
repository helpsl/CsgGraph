include_guard()
# Clear the attributions file at configure time
file(WRITE "${CMAKE_BINARY_DIR}/attributions.md" "# Third-Party Attributions\n\n")

macro(generate_attribution name version url licence authors licence_file hash)
    set(ATTRIBUTION_FILE "${CMAKE_BINARY_DIR}/attributions.md")
    set(LICENSE_OUTPUT_DIR "${CMAKE_BINARY_DIR}/data/licences")
    file(MAKE_DIRECTORY "${LICENSE_OUTPUT_DIR}")
    
    # Check if the attribution for this library is already generated to avoid duplicates
    get_property(ALREADY_ATTRIBUTED GLOBAL PROPERTY "ATTRIBUTION_${name}")
    
    if(NOT ALREADY_ATTRIBUTED)
        # Copy the licence file if it exists and was provided
        set(RELATIVE_LICENSE_PATH "")
        if (EXISTS "${licence_file}")
            file(READ "${licence_file}" FILE_CONTENT)
            string(REPLACE "\r\n" "\n" FILE_CONTENT "${FILE_CONTENT}")
            string(SHA256 CALCULATED_HASH "${FILE_CONTENT}")
            if (NOT "${CALCULATED_HASH}" STREQUAL "${hash}")
                message(SEND_ERROR "Licence hash mismatch for ${name}. Expected ${hash}, got ${CALCULATED_HASH}")
            endif()
            get_filename_component(LICENSE_BASENAME "${licence_file}" NAME)
            set(DEST_LICENSE_FILE "${LICENSE_OUTPUT_DIR}/${name}_${LICENSE_BASENAME}")
            
            # Configure file handles copying at configure time
            configure_file("${licence_file}" "${DEST_LICENSE_FILE}" COPYONLY)
            
            # Relative path from the build dir
            file(RELATIVE_PATH RELATIVE_LICENSE_PATH "${CMAKE_BINARY_DIR}" "${DEST_LICENSE_FILE}")
        endif()

        # Check for an optional notice file (supplemental file)
        set(RELATIVE_NOTICE_PATH "")
        if (${ARGC} GREATER 7)
            set(notice_file "${ARGV7}")
            if (EXISTS "${notice_file}")
                get_filename_component(NOTICE_BASENAME "${notice_file}" NAME)
                set(DEST_NOTICE_FILE "${LICENSE_OUTPUT_DIR}/${name}_${NOTICE_BASENAME}")
                configure_file("${notice_file}" "${DEST_NOTICE_FILE}" COPYONLY)
                file(RELATIVE_PATH RELATIVE_NOTICE_PATH "${CMAKE_BINARY_DIR}" "${DEST_NOTICE_FILE}")
            endif()
        endif()

        # Create a formatted markdown entry
        if (version)
            set(VERSION_STR " (v${version})")
        else()
            set(VERSION_STR "")
        endif()
        set(ATTRIBUTION_ENTRY "## ${name}${VERSION_STR}\n- **Authors:** ${authors}\n- **URL:** [${url}](${url})\n- **Licence:** ${licence}\n")
        
        if (RELATIVE_LICENSE_PATH)
            string(APPEND ATTRIBUTION_ENTRY "- **Licence File:** [${LICENSE_BASENAME}](${RELATIVE_LICENSE_PATH})\n")
        endif()
        
        if (RELATIVE_NOTICE_PATH)
            string(APPEND ATTRIBUTION_ENTRY "- **Notice File:** [${NOTICE_BASENAME}](${RELATIVE_NOTICE_PATH})\n")
        endif()
        
        string(APPEND ATTRIBUTION_ENTRY "\n")
        
        # Append to the attributions file
        file(APPEND "${ATTRIBUTION_FILE}" "${ATTRIBUTION_ENTRY}")
        
        # Mark as attributed
        set_property(GLOBAL PROPERTY "ATTRIBUTION_${name}" TRUE)
    endif()
endmacro()
