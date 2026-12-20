# Create gaia3_tests executable
add_executable(gaia3_tests
    src/animation/animation_tests.cpp
    src/animation/skeleton_tests.cpp
    src/components/components_tests.cpp
    src/components/light_tests.cpp
    src/components/multiBody_tests.cpp
    src/components/physicsComponent_tests.cpp
    src/core/containers_tests.cpp
    src/core/logPolicy_tests.cpp
    src/core/log_tests.cpp
    src/core/serializationTypes_tests.cpp
    src/core/session_tests.cpp
    src/core/text_tests.cpp
    src/core/time_tests.cpp
    src/editor/debugDraw_tests.cpp
    src/editor/editorGizmo_tests.cpp
    src/editor/editorIcons_tests.cpp
    src/editor/physicsDraw_tests.cpp
    src/gfx/color_tests.cpp
    src/gfx/material_tests.cpp
    src/gfx/model/fbxDocument_tests.cpp
    src/gfx/model/fbxFile_tests.cpp
    src/gfx/model/matrixPalette_tests.cpp
    src/gfx/model/modelAsset_tests.cpp
    src/gfx/model/modelData_tests.cpp
    src/gfx/model/objFile_tests.cpp
    src/gfx/model/polygonMesh_tests.cpp
    src/gfx/model/polygonPrimitives_tests.cpp
    src/gfx/model/utils/fbxTransformParts_tests.cpp
    src/gfx/renderer/drawList_tests.cpp
    src/gfx/renderer/pickBuffer_tests.cpp
    src/gfx/renderer/rendererCulling_tests.cpp
    src/gfx/renderer/rendererRaycast_tests.cpp
    src/gfx/renderer/shadowMap_tests.cpp
    src/gfx/shader_tests.cpp
    src/gfx/texture_tests.cpp
    src/main.cpp
    src/math/boundingBox_tests.cpp
    src/math/conversions_tests.cpp
    src/math/geometry/boundingVolume_tests.cpp
    src/math/geometry/closestPoint_tests.cpp
    src/math/geometry/helpers_tests.cpp
    src/math/geometry/intersection_tests.cpp
    src/math/geometry/polygon_tests.cpp
    src/math/geometry/raycast_tests.cpp
    src/math/mathHelpers_tests.cpp
    src/math/matrixTransforms_tests.cpp
    src/math/matrix_tests.cpp
    src/math/orientedBoundingBox_tests.cpp
    src/math/quaternion_tests.cpp
    src/math/rasterizer_tests.cpp
    src/math/rigidTransform_tests.cpp
    src/math/scaledTransform_tests.cpp
    src/math/shapes/axisAlignedBox_tests.cpp
    src/math/shapes/capsule_tests.cpp
    src/math/shapes/convexHull_tests.cpp
    src/math/shapes/frustum_tests.cpp
    src/math/shapes/orientedBox_tests.cpp
    src/math/shapes/plane_tests.cpp
    src/math/shapes/ray_tests.cpp
    src/math/shapes/segment_tests.cpp
    src/math/shapes/sphere_tests.cpp
    src/math/shapes/triangle_tests.cpp
    src/math/spatial/bvh_tests.cpp
    src/math/spatial/dynamicBvh_tests.cpp
    src/math/spatial/staticBvh_tests.cpp
    src/math/spatial/triangleBvh_tests.cpp
    src/math/topology/box_tests.cpp
    src/math/topology/halfEdgeMesh_tests.cpp
    src/math/topology/quad_tests.cpp
    src/math/vector_tests.cpp
    src/physics/actorJoints_tests.cpp
    src/physics/broadPhase_tests.cpp
    src/physics/collider/colliderRaycast_tests.cpp
    src/physics/collider/collider_tests.cpp
    src/physics/collider/compoundCollider_tests.cpp
    src/physics/colliderAsset_tests.cpp
    src/physics/colliderData_tests.cpp
    src/physics/collisionFlags_tests.cpp
    src/physics/contacts/compoundContacts_tests.cpp
    src/physics/contacts/contacts_tests.cpp
    src/physics/contacts/gjkEpaContacts_tests.cpp
    src/physics/contacts/hullContacts_tests.cpp
    src/physics/contacts/restingPoints_tests.cpp
    src/physics/islandFinder_tests.cpp
    src/physics/joints/ballJoint_tests.cpp
    src/physics/joints/hingeJoint_tests.cpp
    src/physics/joints/humanoid_tests.cpp
    src/physics/joints/springJoint_tests.cpp
    src/physics/massProperties_tests.cpp
    src/physics/physicsActor_tests.cpp
    src/physics/physicsWorld_tests.cpp
    src/physics/shapes/collisionMesh_tests.cpp
    src/physics/sleeping_tests.cpp
    src/physics/solver/contactConstraintSolver_tests.cpp
    src/physics/worldQueries_tests.cpp
    src/scene/authoring_tests.cpp
    src/scene/componentFactory_tests.cpp
    src/scene/editor_tests.cpp
    src/scene/entity_tests.cpp
    src/scene/level_tests.cpp
    src/scene/testComponents.cpp
    src/system/eventDispatcher_tests.cpp
    src/system/resourceManager_tests.cpp
    src/system/resourceRef_tests.cpp
    src/system/resource_tests.cpp
    src/system/rtti_tests.cpp
)

# Apply C++ 20 Standard
target_compile_features(gaia3_tests PRIVATE cxx_std_20)

# Include directories from the core engine (gaia3)
target_include_directories(gaia3_tests PRIVATE 
    ${CMAKE_CURRENT_SOURCE_DIR}/../gaia3/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# Note: Lets tests check the engine's own assets, and the ones the labs share
target_compile_definitions(gaia3_tests PRIVATE
    GAIA3_ASSETS_PATH="${CMAKE_SOURCE_DIR}/gaia3/assets/"
    LABS_ASSETS_PATH="${CMAKE_SOURCE_DIR}/labs/_common/assets/"
)

# Find vcpkg packages
find_package(GTest REQUIRED)

# Link against the core engine and vcpkg packages
# Note: Whole archive keeps every engine file, so every resource type and component registers itself
target_link_libraries(gaia3_tests PRIVATE
    "$<LINK_LIBRARY:WHOLE_ARCHIVE,gaia3>"
    GTest::gtest_main
)

# Register tests with CTest
include(GoogleTest)
gtest_discover_tests(gaia3_tests)
