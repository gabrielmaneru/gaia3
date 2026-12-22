# Create Static library gaia3
add_library(gaia3 STATIC
    src/animation/animation.cpp
    src/animation/skeleton.cpp
    src/components/animationComponent.cpp
    src/components/cameraComponent.cpp
    src/components/lightComponent.cpp
    src/components/modelComponent.cpp
    src/components/physicsComponent.cpp
    src/core/app.cpp
    src/core/log.cpp
    src/core/serializationTypes.cpp
    src/core/session.cpp
    src/core/text.cpp
    src/core/time.cpp
    src/editor/debugDraw.cpp
    src/editor/editorGizmo.cpp
    src/editor/editorIcons.cpp
    src/editor/editorShell.cpp
    src/editor/editorStyle.cpp
    src/editor/inspector.cpp
    src/editor/levelEditor.cpp
    src/editor/physicsDraw.cpp
    src/gfx/color.cpp
    src/gfx/framebuffer.cpp
    src/gfx/material.cpp
    src/gfx/model.cpp
    src/gfx/model/modelAsset.cpp
    src/gfx/model/modelData.cpp
    src/gfx/model/polygonMesh.cpp
    src/gfx/model/polygonPrimitives.cpp
    src/gfx/model/poseBuffer.cpp
    src/gfx/model/utils/fbxDocument.cpp
    src/gfx/model/utils/fbxFile.cpp
    src/gfx/model/utils/fbxTransformParts.cpp
    src/gfx/model/utils/objFile.cpp
    src/gfx/renderer/drawList.cpp
    src/gfx/renderer/pickBuffer.cpp
    src/gfx/renderer/renderer.cpp
    src/gfx/renderer/rendererTypes.cpp
    src/gfx/renderer/shadowMap.cpp
    src/gfx/shader.cpp
    src/gfx/texture.cpp
    src/gfx/texture2D.cpp
    src/math/boundingBox.cpp
    src/math/conversions.cpp
    src/math/geometry/boundingVolume.cpp
    src/math/geometry/closestPoint.cpp
    src/math/geometry/helpers.cpp
    src/math/geometry/intersection.cpp
    src/math/geometry/polygon.cpp
    src/math/geometry/raycast.cpp
    src/math/mathHelpers.cpp
    src/math/matrix.cpp
    src/math/matrixTransforms.cpp
    src/math/orientedBoundingBox.cpp
    src/math/quaternion.cpp
    src/math/quaternionTransforms.cpp
    src/math/rasterizer.cpp
    src/math/rigidTransform.cpp
    src/math/scaledTransform.cpp
    src/math/shapes/axisAlignedBox.cpp
    src/math/shapes/capsule.cpp
    src/math/shapes/convexHull.cpp
    src/math/shapes/frustum.cpp
    src/math/shapes/orientedBox.cpp
    src/math/shapes/plane.cpp
    src/math/shapes/ray.cpp
    src/math/shapes/segment.cpp
    src/math/shapes/sphere.cpp
    src/math/shapes/triangle.cpp
    src/math/spatial/bvh.cpp
    src/math/spatial/dynamicBvh.cpp
    src/math/spatial/staticBvh.cpp
    src/math/spatial/triangleBvh.cpp
    src/math/topology/box.cpp
    src/math/topology/halfEdgeMesh.cpp
    src/math/topology/quad.cpp
    src/math/vector.cpp
    src/math/vectorTransforms.cpp
    src/physics/bodyMass.cpp
    src/physics/collider/boxCollider.cpp
    src/physics/collider/capsuleCollider.cpp
    src/physics/collider/collider.cpp
    src/physics/collider/compoundCollider.cpp
    src/physics/collider/cylinderCollider.cpp
    src/physics/collider/hullCollider.cpp
    src/physics/collider/meshCollider.cpp
    src/physics/collider/sphereCollider.cpp
    src/physics/collider/triangleCollider.cpp
    src/physics/colliderAsset.cpp
    src/physics/colliderData.cpp
    src/physics/collisionFlags.cpp
    src/physics/contacts/contactManifold.cpp
    src/physics/contacts/contacts.cpp
    src/physics/contacts/faceClipping.cpp
    src/physics/contacts/gjkEpaContacts.cpp
    src/physics/contacts/restingPoints.cpp
    src/physics/contacts/roundContacts.cpp
    src/physics/contacts/satContacts.cpp
    src/physics/contacts/surfaceContacts.cpp
    src/physics/islandFinder.cpp
    src/physics/joints/ballJoint.cpp
    src/physics/joints/hingeJoint.cpp
    src/physics/joints/joint.cpp
    src/physics/joints/springJoint.cpp
    src/physics/massProperties.cpp
    src/physics/physicsActor.cpp
    src/physics/physicsWorld.cpp
    src/physics/rigidBody.cpp
    src/physics/shapes/collisionHull.cpp
    src/physics/shapes/collisionMesh.cpp
    src/physics/shapes/polytope.cpp
    src/physics/shapes/surfaceTriangle.cpp
    src/physics/solver/constraintAxis.cpp
    src/physics/solver/constraintSpring.cpp
    src/physics/solver/contactConstraintSolver.cpp
    src/physics/solver/jointConstraintSolver.cpp
    src/physics/solver/lastImpulses.cpp
    src/physics/solver/pointHold.cpp
    src/physics/solver/solver.cpp
    src/physics/solver/solverBody.cpp
    src/physics/solver/turnFriction.cpp
    src/platform/input.cpp
    src/platform/window.cpp
    src/scene/component.cpp
    src/scene/componentFactory.cpp
    src/scene/entity.cpp
    src/scene/level.cpp
    src/system/eventDispatcher.cpp
    src/system/resource.cpp
    src/system/resourceManager.cpp
    src/system/rtti.cpp
)

# Apply C++ 20 Standard
target_compile_features(gaia3 PUBLIC cxx_std_20)
# Configure Precompiled Headers
# Note: CMake includes the header in every engine .cpp itself, so files don't include it. Every file still includes
# what it uses, so the engine also builds with GAIA3_USE_PCH off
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
    spdlog::spdlog
)

# Note: ImGui is public so samples can build their own editors on EditorShell, ImGuizmo stays inside EditorGizmo
target_link_libraries(gaia3 PUBLIC imgui::imgui)
target_link_libraries(gaia3 PRIVATE imguizmo::imguizmo)

# Note: stb is header only, texture.cpp compiles the image loader
target_include_directories(gaia3 PRIVATE ${Stb_INCLUDE_DIR})
