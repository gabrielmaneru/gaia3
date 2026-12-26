# Create Static library gaia3
add_library(gaia3 STATIC
    src/app/app.cpp
    src/app/components/animationComponent.cpp
    src/app/components/cameraComponent.cpp
    src/app/components/lightComponent.cpp
    src/app/components/modelComponent.cpp
    src/app/components/physicsComponent.cpp
    src/app/editor/editorGizmo.cpp
    src/app/editor/editorIcons.cpp
    src/app/editor/editorShell.cpp
    src/app/editor/editorStyle.cpp
    src/app/editor/inspector.cpp
    src/app/editor/levelEditor.cpp
    src/app/scene/component.cpp
    src/app/scene/componentFactory.cpp
    src/app/scene/entity.cpp
    src/app/scene/level.cpp
    src/app/scene/session.cpp
    src/core/animation/animLayer.cpp
    src/core/animation/animPose.cpp
    src/core/animation/animStateMachine.cpp
    src/core/animation/animStateMachinePlayer.cpp
    src/core/animation/blendPlayer.cpp
    src/core/animation/blendSpace.cpp
    src/core/animation/clipDictionary.cpp
    src/core/animation/clipPlayer.cpp
    src/core/animation/clipSampling.cpp
    src/core/animation/crossfade.cpp
    src/core/animation/dofSet.cpp
    src/core/animation/poseBlending.cpp
    src/core/editor/debugDraw.cpp
    src/core/gfx/framebuffer.cpp
    src/core/gfx/material.cpp
    src/core/gfx/meshBuffers.cpp
    src/core/gfx/model.cpp
    src/core/gfx/poseBuffer.cpp
    src/core/gfx/renderer/drawList.cpp
    src/core/gfx/renderer/pickBuffer.cpp
    src/core/gfx/renderer/renderer.cpp
    src/core/gfx/renderer/shadowMap.cpp
    src/core/gfx/shader.cpp
    src/core/gfx/texture.cpp
    src/core/gfx/texture2D.cpp
    src/core/math/boundingBox.cpp
    src/core/math/conversions.cpp
    src/core/math/geometry/boundingVolume.cpp
    src/core/math/geometry/closestPoint.cpp
    src/core/math/geometry/helpers.cpp
    src/core/math/geometry/intersection.cpp
    src/core/math/geometry/polygon.cpp
    src/core/math/geometry/raycast.cpp
    src/core/math/mathHelpers.cpp
    src/core/math/matrix.cpp
    src/core/math/matrixTransforms.cpp
    src/core/math/orientedBoundingBox.cpp
    src/core/math/quaternion.cpp
    src/core/math/quaternionTransforms.cpp
    src/core/math/rasterizer.cpp
    src/core/math/rigidTransform.cpp
    src/core/math/scaledTransform.cpp
    src/core/math/shapes/axisAlignedBox.cpp
    src/core/math/shapes/capsule.cpp
    src/core/math/shapes/convexHull.cpp
    src/core/math/shapes/frustum.cpp
    src/core/math/shapes/orientedBox.cpp
    src/core/math/shapes/plane.cpp
    src/core/math/shapes/ray.cpp
    src/core/math/shapes/segment.cpp
    src/core/math/shapes/sphere.cpp
    src/core/math/shapes/triangle.cpp
    src/core/math/spatial/bvh.cpp
    src/core/math/spatial/dynamicBvh.cpp
    src/core/math/spatial/staticBvh.cpp
    src/core/math/spatial/triangleBvh.cpp
    src/core/math/topology/box.cpp
    src/core/math/topology/halfEdgeMesh.cpp
    src/core/math/topology/quad.cpp
    src/core/math/vector.cpp
    src/core/math/vectorTransforms.cpp
    src/core/model/animationClip.cpp
    src/core/model/dofData.cpp
    src/core/model/formats/fbxDocument.cpp
    src/core/model/formats/fbxFile.cpp
    src/core/model/formats/fbxTransformParts.cpp
    src/core/model/formats/mtlFile.cpp
    src/core/model/formats/objFile.cpp
    src/core/model/materialData.cpp
    src/core/model/modelDefinition.cpp
    src/core/model/modelDrawData.cpp
    src/core/model/modelSource.cpp
    src/core/model/polygonMesh.cpp
    src/core/model/skeleton.cpp
    src/core/model/skeletonAsset.cpp
    src/core/model/skeletonData.cpp
    src/core/physics/bodyMass.cpp
    src/core/physics/collider/boxCollider.cpp
    src/core/physics/collider/capsuleCollider.cpp
    src/core/physics/collider/collider.cpp
    src/core/physics/collider/compoundCollider.cpp
    src/core/physics/collider/cylinderCollider.cpp
    src/core/physics/collider/hullCollider.cpp
    src/core/physics/collider/meshCollider.cpp
    src/core/physics/collider/sphereCollider.cpp
    src/core/physics/collider/triangleCollider.cpp
    src/core/physics/colliderAsset.cpp
    src/core/physics/colliderData.cpp
    src/core/physics/collisionFlags.cpp
    src/core/physics/contacts/contactManifold.cpp
    src/core/physics/contacts/contacts.cpp
    src/core/physics/contacts/faceClipping.cpp
    src/core/physics/contacts/gjkEpaContacts.cpp
    src/core/physics/contacts/restingPoints.cpp
    src/core/physics/contacts/roundContacts.cpp
    src/core/physics/contacts/satContacts.cpp
    src/core/physics/contacts/surfaceContacts.cpp
    src/core/physics/islandFinder.cpp
    src/core/physics/joints/ballJoint.cpp
    src/core/physics/joints/hingeJoint.cpp
    src/core/physics/joints/joint.cpp
    src/core/physics/joints/springJoint.cpp
    src/core/physics/massProperties.cpp
    src/core/physics/physicsActor.cpp
    src/core/physics/physicsWorld.cpp
    src/core/physics/rigidBody.cpp
    src/core/physics/shapes/collisionHull.cpp
    src/core/physics/shapes/collisionMesh.cpp
    src/core/physics/shapes/polytope.cpp
    src/core/physics/shapes/surfaceTriangle.cpp
    src/core/physics/solver/constraintAxis.cpp
    src/core/physics/solver/constraintSpring.cpp
    src/core/physics/solver/contactConstraintSolver.cpp
    src/core/physics/solver/jointConstraintSolver.cpp
    src/core/physics/solver/lastImpulses.cpp
    src/core/physics/solver/pointHold.cpp
    src/core/physics/solver/solver.cpp
    src/core/physics/solver/solverBody.cpp
    src/core/physics/solver/turnFriction.cpp
    src/core/platform/input.cpp
    src/core/platform/window.cpp
    src/core/system/eventDispatcher.cpp
    src/core/system/log.cpp
    src/core/system/resource.cpp
    src/core/system/resourceManager.cpp
    src/core/system/rtti.cpp
    src/core/system/serializationTypes.cpp
    src/core/system/time.cpp
    src/core/utils/color.cpp
    src/core/utils/jsonText.cpp
    src/core/utils/text.cpp
)

# Apply C++ 20 Standard
target_compile_features(gaia3 PUBLIC cxx_std_20)
# Configure Precompiled Headers
# Note: CMake adds this header to every .cpp of the engine, so no file includes it. Every file still includes what it
# uses, so the engine also builds with GAIA3_USE_PCH off
if(GAIA3_USE_PCH)
    target_precompile_headers(gaia3 PRIVATE src/gaia3_pch.h)
endif()

# Include Directories
target_include_directories(gaia3 PUBLIC 
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<INSTALL_INTERFACE:include>
)

# Find vcpkg packages
find_package(glfw3 CONFIG REQUIRED)
find_package(glad CONFIG REQUIRED)
find_package(jsoncpp CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
find_package(imgui CONFIG REQUIRED)
find_package(imguizmo CONFIG REQUIRED)
find_package(Stb REQUIRED)

# Link against vcpkg packages
target_link_libraries(gaia3 PUBLIC
    glfw
    glad::glad
    jsoncpp_lib
)

# Note: Only log.cpp uses it
target_link_libraries(gaia3 PRIVATE spdlog::spdlog)

# Note: ImGui is public, so samples can make their own editors with EditorShell. Only EditorGizmo uses ImGuizmo
target_link_libraries(gaia3 PUBLIC imgui::imgui)
target_link_libraries(gaia3 PRIVATE imguizmo::imguizmo)

# Note: stb only has headers, and texture.cpp compiles its image loader
target_include_directories(gaia3 PRIVATE ${Stb_INCLUDE_DIR})
