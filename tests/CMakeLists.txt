if(BUILD_PYTHON_INTERFACE)
    set(${PROJECT_NAME}_PYTHON_TESTS
        test_collisions
        test_integration
        test_velocity_avoidance
    )

    foreach(TEST ${${PROJECT_NAME}_PYTHON_TESTS})
        set(TEST_NAME "${PROJECT_NAME}-test-py-${TEST}")
        add_python_unit_test(${TEST_NAME} "tests/${TEST}.py" "python")
    endforeach(TEST ${${PROJECT_NAME}_PYTHON_TESTS})

    # every example runs, without its viewer and GUI;
    # paper_scenes fails if a constrained trajectory is in collision
    set(${PROJECT_NAME}_PYTHON_EXAMPLES
        benchmark
        main_ocp
        main_ocp_interactive
        paper_scenes
        param_parsers
        scene_vizualisation
    )
    foreach(EXAMPLE ${${PROJECT_NAME}_PYTHON_EXAMPLES})
        set(TEST_NAME "${PROJECT_NAME}-example-py-${EXAMPLE}")
        add_python_unit_test(${TEST_NAME} "examples/${EXAMPLE}.py" "python")
        set_property(
            TEST ${TEST_NAME}
            APPEND
            PROPERTY ENVIRONMENT "COLMPC_NO_VIEWER=1"
        )
    endforeach()
endif()

if(NOT BUILD_STANDALONE_PYTHON_INTERFACE)
    add_unit_test(
        test-free-fwddyn-no-constraints
        test-free-fwddyn-no-constraints.cpp
    )
    target_link_libraries(
        test-free-fwddyn-no-constraints
        PRIVATE ${PROJECT_NAME}::${PROJECT_NAME}
    )
endif()
