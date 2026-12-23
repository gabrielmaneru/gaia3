#pragma once

#include <core/math/matrix.h>
#include <core/model/modelSource.h>
#include <core/physics/colliderData.h>
#include <core/system/types.h>

#include <string>
#include <vector>

// What the Collider tab does to the bodies of a collider and to the joints between them, keeping each joint between the same two
namespace BodyOperations
{
// Note: With its joints
void DeleteBody( ColliderData& data, u32 body );

// Note: To that place in the list, with the ones in between one place closer to where it was
void MoveBody( ColliderData& data, u32 from, u32 to );

// Note: A body left without shapes goes too
void DeleteShape( ColliderData& data, u32 body, u32 shape );

// Note: After the ones it has. Returns the index of that body afterwards, as the other one can go
u32 MoveShape( ColliderData& data, u32 body, u32 shape, u32 toBody );

// Note: ColliderBody::kNoBone for none
void SetBone( ColliderBody& body, const ModelSource& source, u32 bone );

// Note: Finds the bones again by their labels, for when the model has them in another order. Returns the labels it couldn't
// find, whose bodies are left without a bone
std::vector<std::string> FindBones( ColliderData& data, const ModelSource& source );

// Note: The meshes its shapes are made from that don't follow its bone, so they would stay behind
std::vector<std::string> GetStrayMeshes( const ColliderBody& body, const ModelSource& source );

// Note: A body for each bone without one, with a capsule around the part of the model it moves most. The bones under it that
// have no body count as it. Returns how many it made, none for a bone that moves nothing
u32 AddBodiesFromBones( ColliderData& data, const ModelSource& source, std::vector<u32> bones );

// Note: A ball from the body of the nearest bone above to each body, at its own bone, unless they already have a joint. Returns
// how many it made
u32 AddJointsFromBones( ColliderData& data, const ModelSource& source );

// Note: At the second's bone, or at its middle without one
ColliderJoint MakeJointBetween( const ColliderData& data, const ModelSource& source, u32 first, u32 second );

// Note: The bodies that go with the second one when it turns around the joint. In a loop they would all go, but never the first
std::vector<u32> GetMovedBodies( const ColliderData& data, u32 joint );

// Note: Of the box around its shapes
Vec3 GetMiddle( const ColliderBody& body );

// Note: How many bones are from it to the top, with itself
u32 GetDepth( const ModelSource& source, u32 bone );

void Transform( ColliderData& data, const Matrix44& matrix );
} // namespace BodyOperations
