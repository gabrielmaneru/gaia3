include(../_common/addLab.cmake)

# Create physicsLab executable
add_lab(physicsLab
    src/entityScene.cpp
    src/labColliders.cpp
    src/labEntities.cpp
    src/main.cpp
    src/scenes/contactPairScene.cpp
    src/scenes/contactWorldScene.cpp
    src/scenes/gjkScene.cpp
    src/scenes/jointScene.cpp
    src/scenes/meshContactScene.cpp
    src/scenes/queryScene.cpp
    src/scenes/satScene.cpp
    src/scenes/solverScene.cpp
)

# Note: Opens a real window for a few frames, so it needs a GPU
add_test(NAME physics_lab_starts COMMAND physicsLab -frames 30)
add_test(NAME physics_lab_solver_starts COMMAND physicsLab -scene 5 -frames 30)
add_test(NAME physics_lab_contacts_start COMMAND physicsLab -scene 4 -frames 30)
add_test(NAME physics_lab_joints_start COMMAND physicsLab -scene 6 -frames 30)
add_test(NAME physics_lab_queries_start COMMAND physicsLab -scene 7 -frames 30)
set_tests_properties(physics_lab_starts physics_lab_solver_starts physics_lab_contacts_start physics_lab_joints_start physics_lab_queries_start PROPERTIES RUN_SERIAL TRUE)
