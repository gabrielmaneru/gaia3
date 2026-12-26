# Create modelEditor executable
add_executable(modelEditor
    src/main.cpp
    src/animationFiles.cpp
    src/animationPanel.cpp
    src/assetFolders.cpp
    src/bodyOperations.cpp
    src/colliderOperations.cpp
    src/colliderPanel.cpp
    src/curveOperations.cpp
    src/editableModel.cpp
    src/editableModelSource.cpp
    src/gmodelFile.cpp
    src/jointPanel.cpp
    src/materialPanel.cpp
    src/modelEditor.cpp
    src/modelOperations.cpp
    src/modelSelection.cpp
    src/panelWidgets.cpp
    src/polygonPrimitives.cpp
    src/viewPresets.cpp
    src/components/previewModelComponent.cpp
)

# Apply C++ 20 Standard
target_compile_features(modelEditor PRIVATE cxx_std_20)

# Include directories from the core engine (gaia3) and the editor's own sources
target_include_directories(modelEditor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# Note: The paths are absolute, so assets are found from any working directory. The editor works on the assets of one
# project, which is its own unless -project gives another. It also opens and writes the assets of the labs, the sandbox
# and any folder given with -extra
target_compile_definitions(modelEditor PRIVATE
    GAIA3_ASSETS_PATH="${CMAKE_SOURCE_DIR}/gaia3/assets/"
    PROJECT_ASSETS_PATH="${CMAKE_CURRENT_SOURCE_DIR}/assets/"
    LABS_ASSETS_PATH="${CMAKE_SOURCE_DIR}/labs/_common/assets/"
    SANDBOX_ASSETS_PATH="${CMAKE_SOURCE_DIR}/samples/sandbox/assets/"
)

# Link against the core engine
# Note: Whole archive keeps every engine file, so every resource type and component registers itself
target_link_libraries(modelEditor PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,gaia3>")

# Note: Opens a real window for a few frames, so it needs a GPU
add_test(NAME model_editor_starts COMMAND modelEditor -frames 30)
set_tests_properties(model_editor_starts PROPERTIES RUN_SERIAL TRUE)

# Note: The tests of the code that is in the editor and not in the engine
if(GAIA3_BUILD_TESTS)
    add_executable(modelEditor_tests
        tests/animationFiles_tests.cpp
        tests/assetFolders_tests.cpp
        tests/bodyOperations_tests.cpp
        tests/colliderOperations_tests.cpp
        tests/curveOperations_tests.cpp
        tests/editableModelSource_tests.cpp
        tests/gmodelFile_tests.cpp
        tests/modelOperations_tests.cpp
        tests/modelSelection_tests.cpp
        tests/polygonPrimitives_tests.cpp
        tests/viewPresets_tests.cpp
        src/animationFiles.cpp
        src/assetFolders.cpp
        src/bodyOperations.cpp
        src/colliderOperations.cpp
        src/curveOperations.cpp
        src/editableModelSource.cpp
        src/gmodelFile.cpp
        src/modelOperations.cpp
        src/modelSelection.cpp
        src/polygonPrimitives.cpp
        src/viewPresets.cpp
    )

    target_compile_features(modelEditor_tests PRIVATE cxx_std_20)

    # Note: testAsserts.h is in the folder of the engine's tests, so these tests handle asserts in the same way
    target_include_directories(modelEditor_tests PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../../gaia3_tests/src
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )

    target_compile_definitions(modelEditor_tests PRIVATE
        GAIA3_ASSETS_PATH="${CMAKE_SOURCE_DIR}/gaia3/assets/"
        LABS_ASSETS_PATH="${CMAKE_SOURCE_DIR}/labs/_common/assets/"
    )

    find_package(GTest REQUIRED)

    target_link_libraries(modelEditor_tests PRIVATE
        "$<LINK_LIBRARY:WHOLE_ARCHIVE,gaia3>"
        GTest::gtest_main
    )

    include(GoogleTest)
    gtest_discover_tests(modelEditor_tests)
endif()
