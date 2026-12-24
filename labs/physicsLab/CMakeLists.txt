include(../_common/addLab.cmake)

# Create physicsLab executable
add_lab(physicsLab
    src/driftingScene.cpp
    src/entityScene.cpp
    src/labColliders.cpp
    src/labEntities.cpp
    src/main.cpp
    src/satPairs.cpp
    src/scenes/contactPairScene.cpp
    src/scenes/contactWorldScene.cpp
    src/scenes/gjkScene.cpp
    src/scenes/jointScene.cpp
    src/scenes/satScene.cpp
    src/scenes/sensorScene.cpp
    src/scenes/solverScene.cpp
    src/scenes/terrainScene.cpp
)

# Note: Opens a real window, so it needs a GPU. It fails when a setup crashes or logs an error
add_test(NAME physics_lab_opens_every_setup COMMAND physicsLab -all)
set_tests_properties(physics_lab_opens_every_setup PROPERTIES RUN_SERIAL TRUE FAIL_REGULAR_EXPRESSION "\\[error\\];\\[critical\\];unknown argument")
