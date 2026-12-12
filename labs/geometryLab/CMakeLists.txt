include(../_common/addLab.cmake)

# Create geometryLab executable
add_lab(geometryLab
    src/main.cpp
    src/scenes/boundingVolumeScene.cpp
    src/scenes/bvhScene.cpp
    src/scenes/closestPointScene.cpp
    src/scenes/cullingScene.cpp
    src/scenes/overlapScene.cpp
    src/scenes/raycastScene.cpp
    src/scenes/shapesScene.cpp
)

# Note: Opens a real window for a few frames, so it needs a GPU
add_test(NAME geometry_lab_starts COMMAND geometryLab -frames 30)
set_tests_properties(geometry_lab_starts PROPERTIES RUN_SERIAL TRUE)
