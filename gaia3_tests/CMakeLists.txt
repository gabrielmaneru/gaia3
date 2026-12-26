# Create gaia3_tests executable
add_executable(gaia3_tests
    src/animation/animLayer_tests.cpp
    src/animation/animPose_tests.cpp
    src/animation/animStateMachinePlayer_tests.cpp
    src/animation/animStateMachine_tests.cpp
    src/animation/blendSpace_tests.cpp
    src/animation/clipDictionary_tests.cpp
    src/animation/clipPlayer_tests.cpp
    src/animation/clipSampling_tests.cpp
    src/animation/crossfade_tests.cpp
    src/animation/dofSet_tests.cpp
    src/animation/humanoidClips_tests.cpp
    src/animation/poseBlending_tests.cpp
    src/components/components_tests.cpp
    src/components/light_tests.cpp
    src/components/multiBody_tests.cpp
    src/components/physicsComponent_tests.cpp
    src/editor/debugDraw_tests.cpp
    src/editor/editorGizmo_tests.cpp
    src/editor/editorIcons_tests.cpp
    src/gfx/material_tests.cpp
    src/gfx/renderer/drawList_tests.cpp
    src/gfx/renderer/pickBuffer_tests.cpp
    src/gfx/renderer/rendererCulling_tests.cpp
    src/gfx/renderer/rendererRaycast_tests.cpp
    src/gfx/renderer/shadowMap_tests.cpp
    src/gfx/shader_tests.cpp
    src/gfx/texture_tests.cpp
    src/labs/labMath_tests.cpp
    src/labs/movingJoints_tests.cpp
    src/labs/satPairs_tests.cpp
    src/labs/terrain_tests.cpp

    # Note: The boxes of the Physics Lab, to test that they touch as it says
    ${CMAKE_SOURCE_DIR}/labs/physicsLab/src/satPairs.cpp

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
    src/model/animationClip_tests.cpp
    src/model/formats/fbxDocument_tests.cpp
    src/model/formats/fbxFile_tests.cpp
    src/model/formats/fbxTransformParts_tests.cpp
    src/model/formats/mtlFile_tests.cpp
    src/model/formats/objFile_tests.cpp
    src/model/matrixPalette_tests.cpp
    src/model/modelDefinition_tests.cpp
    src/model/modelDrawData_tests.cpp
    src/model/modelSource_tests.cpp
    src/model/polygonMesh_tests.cpp
    src/model/skeletonAsset_tests.cpp
    src/model/skeleton_tests.cpp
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
    src/physics/physicsDebugDraw_tests.cpp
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
    src/scene/session_tests.cpp
    src/scene/testComponents.cpp
    src/system/coreFolder_tests.cpp
    src/system/eventDispatcher_tests.cpp
    src/system/logPolicy_tests.cpp
    src/system/log_tests.cpp
    src/system/resourceManager_tests.cpp
    src/system/resourceRef_tests.cpp
    src/system/resource_tests.cpp
    src/system/rtti_tests.cpp
    src/system/serializationTypes_tests.cpp
    src/system/time_tests.cpp
    src/utils/color_tests.cpp
    src/utils/containers_tests.cpp
    src/utils/text_tests.cpp
)

# Apply C++ 20 Standard
target_compile_features(gaia3_tests PRIVATE cxx_std_20)

# Include directories from the core engine (gaia3)
target_include_directories(gaia3_tests PRIVATE 
    ${CMAKE_CURRENT_SOURCE_DIR}/src

    # Note: For what the labs calculate by themselves
    ${CMAKE_SOURCE_DIR}/labs/_common/src
    ${CMAKE_SOURCE_DIR}/labs/physicsLab/src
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
