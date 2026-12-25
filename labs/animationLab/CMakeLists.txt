include(../_common/addLab.cmake)

# Create animationLab executable
add_lab(animationLab
    src/main.cpp
    src/scenes/animationScene.cpp
    src/scenes/clipsScene.cpp
    src/scenes/crossfadeScene.cpp
    src/scenes/layersScene.cpp
    src/scenes/locomotionScene.cpp
    src/scenes/stateMachineScene.cpp
)

# Note: Opens a real window, so it needs a GPU. It fails when a setup crashes or logs an error
add_test(NAME animation_lab_opens_every_setup COMMAND animationLab -all)
set_tests_properties(animation_lab_opens_every_setup PROPERTIES RUN_SERIAL TRUE FAIL_REGULAR_EXPRESSION "\\[error\\];\\[critical\\];unknown argument")
