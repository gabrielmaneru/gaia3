include(../_common/addLab.cmake)

# Create physicsLab executable
add_lab(physicsLab
    src/labColliders.cpp
    src/main.cpp
    src/scenes/contactPairScene.cpp
    src/scenes/contactWorldScene.cpp
    src/scenes/gjkScene.cpp
    src/scenes/jointScene.cpp
    src/scenes/labRagdoll.cpp
    src/scenes/meshContactScene.cpp
    src/scenes/queryScene.cpp
    src/scenes/satScene.cpp
    src/scenes/solverScene.cpp
)

# Note: Opens a real window for a few frames, so it needs a GPU
add_test(NAME physics_lab_starts COMMAND physicsLab -frames 30)
set_tests_properties(physics_lab_starts PROPERTIES RUN_SERIAL TRUE)
