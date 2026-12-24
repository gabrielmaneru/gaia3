# A lab's executable from its own sources and the ones every lab shares
function(add_lab name)
    add_executable(${name}
        ${ARGN}
        ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/entityScene.cpp
        ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/labEditor.cpp
        ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/labModels.cpp
        ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/labScene.cpp
        ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src/labShapes.cpp
    )

    # Apply C++ 20 Standard
    target_compile_features(${name} PRIVATE cxx_std_20)

    # Include directories from the core engine (gaia3), the shared sources and the lab's own
    target_include_directories(${name} PRIVATE
        ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )

    # Note: Absolute so assets are found from any working directory. LABS_ASSETS_PATH has the models every lab shares, and
    # their colliders
    target_compile_definitions(${name} PRIVATE
        GAIA3_ASSETS_PATH="${CMAKE_SOURCE_DIR}/gaia3/assets/"
        LABS_ASSETS_PATH="${CMAKE_CURRENT_FUNCTION_LIST_DIR}/assets/"
    )

    # Link against the core engine
    # Note: Whole archive keeps every engine file, so every resource type and component registers itself
    target_link_libraries(${name} PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,gaia3>")
endfunction()
