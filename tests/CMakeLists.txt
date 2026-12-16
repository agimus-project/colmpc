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

    # the paper's scenes: fails if a constrained trajectory is in collision
    add_python_unit_test(
        "${PROJECT_NAME}-example-paper-scenes"
        "examples/paper_scenes.py"
        "python"
    )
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
