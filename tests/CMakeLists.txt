function(csggraph_add_test name source)
    add_executable(${name} ${source})
    target_link_libraries(${name} PRIVATE CsgGraph::CsgGraph)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

csggraph_add_test(CsgGraphEvaluateTest test_evaluate.cpp)
csggraph_add_test(CsgGraphDocumentTest test_document.cpp)
# (an internal header, with OpenCASCADE's types)
csggraph_add_test(CsgGraphShapeChecksTest test_shape_checks.cpp)
target_link_libraries(CsgGraphShapeChecksTest PRIVATE ${CSGGRAPH_OCCT_TOOLKITS})
target_include_directories(CsgGraphShapeChecksTest PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_include_directories(CsgGraphShapeChecksTest SYSTEM PRIVATE $<TARGET_PROPERTY:CsgGraph,INCLUDE_DIRECTORIES>)
csggraph_add_test(CsgGraphSceneAdapterTest test_scene_adapter.cpp)
csggraph_add_test(CsgGraphDesignTest test_design.cpp)
target_link_libraries(CsgGraphDesignTest PRIVATE nlohmann_json::nlohmann_json)

csggraph_add_test(CsgGraphSchemaTest test_schema.cpp)
target_link_libraries(CsgGraphSchemaTest PRIVATE nlohmann_json::nlohmann_json)
target_compile_definitions(CsgGraphSchemaTest PRIVATE SCHEMA_FILE="${PROJECT_SOURCE_DIR}/schema/csg_graph.schema.json")

# (needs no OpenCASCADE: nor may what it tests)
add_executable(CsgGraphPiecesTest test_pieces.cpp)
target_link_libraries(CsgGraphPiecesTest PRIVATE CsgGraph::Design)
add_test(NAME CsgGraphPiecesTest COMMAND CsgGraphPiecesTest)

# Authored content checks (csg_check).
if(TARGET csg_check)
    # --design: a graph that calls a design's functions is checked resolved, with each
    # scene reference's CsgArgs; a bad argument must fail
    add_test(NAME CsgCheckDesign COMMAND csg_check --design design.luau hw.geom.json ok.scene.json
             WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/fixtures/check_design")
    add_test(NAME CsgCheckDesignBadArgs COMMAND csg_check --design design.luau bad.scene.json
             WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/fixtures/check_design")
    set_tests_properties(CsgCheckDesignBadArgs PROPERTIES WILL_FAIL TRUE)
    add_test(NAME CsgCheckExamples COMMAND csg_check "${PROJECT_SOURCE_DIR}/examples")
endif()
