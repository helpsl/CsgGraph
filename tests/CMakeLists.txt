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
# (an internal header)
csggraph_add_test(CsgGraphFormatTest test_format.cpp)
target_include_directories(CsgGraphFormatTest PRIVATE ${PROJECT_SOURCE_DIR}/src)
csggraph_add_test(CsgGraphSceneAdapterTest test_scene_adapter.cpp)

if(TARGET csg_evaluator)
    csggraph_add_test(CsgGraphEvaluatorProcessTest test_evaluator_process.cpp)
    add_executable(crashing_evaluator crashing_evaluator.cpp)
    target_compile_definitions(CsgGraphEvaluatorProcessTest PRIVATE
        EVALUATOR="$<TARGET_FILE:csg_evaluator>" CRASHING_EVALUATOR="$<TARGET_FILE:crashing_evaluator>"
        EXAMPLE="${PROJECT_SOURCE_DIR}/examples/bearing_bracket.geom.json")
    add_dependencies(CsgGraphEvaluatorProcessTest csg_evaluator crashing_evaluator)
endif()

csggraph_add_test(CsgGraphSchemaTest test_schema.cpp)
target_link_libraries(CsgGraphSchemaTest PRIVATE nlohmann_json::nlohmann_json)
target_compile_definitions(CsgGraphSchemaTest PRIVATE SCHEMA_FILE="${PROJECT_SOURCE_DIR}/schema/csg_graph.schema.json")

# (needs no OpenCASCADE: nor may what it tests)
add_executable(CsgGraphPiecesTest test_pieces.cpp)
target_link_libraries(CsgGraphPiecesTest PRIVATE CsgGraph::Core)
target_compile_definitions(CsgGraphPiecesTest PRIVATE PIECES_SOURCE="${PROJECT_SOURCE_DIR}/src/Pieces.cpp")
add_test(NAME CsgGraphPiecesTest COMMAND CsgGraphPiecesTest)

# Authored content checks (csg_check).
if(TARGET csg_check)
    # a scene and the graph it names; a graph with a formula left in it must fail
    add_test(NAME CsgCheckScene COMMAND csg_check block.geom.json ok.scene.json
             WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/fixtures/check")
    add_test(NAME CsgCheckFormula COMMAND csg_check formula.geom.json
             WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/fixtures/check")
    set_tests_properties(CsgCheckFormula PROPERTIES WILL_FAIL TRUE)
    add_test(NAME CsgCheckExamples COMMAND csg_check "${PROJECT_SOURCE_DIR}/examples")
endif()
