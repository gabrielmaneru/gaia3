# Create geometryLab executable
add_executable(geometryLab
    src/main.cpp
    src/geometryLab.cpp
    src/labModels.cpp
    src/labScene.cpp
    src/labShapes.cpp
    src/scenes/boundingVolumeScene.cpp
    src/scenes/bvhScene.cpp
    src/scenes/closestPointScene.cpp
    src/scenes/cullingScene.cpp
    src/scenes/overlapScene.cpp
    src/scenes/raycastScene.cpp
    src/scenes/shapesScene.cpp
)

# Apply C++ 20 Standard
target_compile_features(geometryLab PRIVATE cxx_std_20)

# Include directories from the core engine (gaia3) and the lab's own sources
target_include_directories(geometryLab PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../gaia3/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# Note: Absolute so assets are found from any working directory. The lab's models are the samples' shared ones
target_compile_definitions(geometryLab PRIVATE
    GAIA3_ASSETS_PATH="${CMAKE_SOURCE_DIR}/gaia3/assets/"
    SAMPLES_ASSETS_PATH="${CMAKE_SOURCE_DIR}/samples/assets/"
)

# Link against the core engine
# Note: Whole archive keeps every engine file, so every resource type and component registers itself
target_link_libraries(geometryLab PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,gaia3>")

# Note: Opens a real window for a few frames, so it needs a GPU
add_test(NAME geometry_lab_starts COMMAND geometryLab -frames 30)
set_tests_properties(geometry_lab_starts PROPERTIES RUN_SERIAL TRUE)
