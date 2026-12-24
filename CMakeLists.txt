cmake_minimum_required(VERSION 3.24)
project(gaia3 VERSION 0.1.0 LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Option flags for selective builds
option(GAIA3_BUILD_TESTS "Build gaia3 test suite" ON)
option(GAIA3_BUILD_SAMPLES "Build gaia3 samples, labs and tools" ON)
option(GAIA3_USE_PCH "Build the engine with its precompiled header, off checks every file includes what it uses" ON)

# Compile option flags
add_compile_options(-Wno-invalid-offsetof) # Silence invalid-offsetof warning

# 1. Base Engine Library
add_subdirectory(gaia3)

# 2. Test Suite
if(GAIA3_BUILD_TESTS)
    enable_testing()
    add_subdirectory(gaia3_tests)
endif()

# 3. Samples, labs and tools
if(GAIA3_BUILD_SAMPLES)
    add_subdirectory(labs/animationLab)
    add_subdirectory(labs/geometryLab)
    add_subdirectory(labs/physicsLab)
    add_subdirectory(samples/sandbox)
    add_subdirectory(tools/modelEditor)
endif()
