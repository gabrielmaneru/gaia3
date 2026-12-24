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

# Note: Opens a real window, so it needs a GPU. It fails when a setup crashes or logs an error
add_test(NAME geometry_lab_opens_every_setup COMMAND geometryLab -all)
set_tests_properties(geometry_lab_opens_every_setup PROPERTIES RUN_SERIAL TRUE FAIL_REGULAR_EXPRESSION "\\[error\\];\\[critical\\];unknown argument")
