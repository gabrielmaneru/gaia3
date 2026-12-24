#pragma once

#include <core/math/matrix.h>
#include <core/model/modelSource.h>
#include <core/physics/colliderData.h>
#include <core/system/types.h>

#include <string>
#include <vector>

// The edits that the Collider tab makes to the bodies and joints of a collider. Each joint stays between the same two bodies
namespace BodyOperations
{
// Note: Also deletes the joints of the body
void DeleteBody( ColliderData& data, u32 body );

// Note: Moves the body to that place in the list, and shifts the ones in between
void MoveBody( ColliderData& data, u32 from, u32 to );

// Note: Also deletes the body when it has no shapes left
void DeleteShape( ColliderData& data, u32 body, u32 shape );

// Note: Adds the shape after the ones of toBody. Returns the new index of toBody, as the other body is deleted when it has no shapes left
u32 MoveShape( ColliderData& data, u32 body, u32 shape, u32 toBody );

// Note: ColliderBody::kNoBone leaves the body without a bone
void SetBone( ColliderBody& body, const ModelSource& source, u32 bone );

// Note: Finds the bones of the bodies again by name, for a model whose bones are in another order. Returns the names that it couldn't find,
// and their bodies are left without a bone
std::vector<std::string> FindBones( ColliderData& data, const ModelSource& source );

// Note: The meshes that the shapes of the body are made from but that don't follow its bone, so they wouldn't move with it
std::vector<std::string> GetStrayMeshes( const ColliderBody& body, const ModelSource& source );

// Note: Adds a body for each bone that has none, with a capsule around the part of the model that the bone moves the most. A bone without a
// body counts as part of the nearest one above that has it. Returns how many it added, as a bone that moves nothing gets none
u32 AddBodiesFromBones( ColliderData& data, const ModelSource& source, std::vector<u32> bones );

// Note: Adds a ball joint at the bone of each body, to the body of the nearest bone above, unless both already have a joint. Returns how many
// it added
u32 AddJointsFromBones( ColliderData& data, const ModelSource& source );

// Note: Places it at the bone of the second body, or at the middle of that body when it has no bone
ColliderJoint MakeJointBetween( const ColliderData& data, const ModelSource& source, u32 first, u32 second );

// Note: The bodies that turn with the second one around the joint. In a loop that would be all of them, but the first one never moves
std::vector<u32> GetMovedBodies( const ColliderData& data, u32 joint );

// Note: The middle of the box around the shapes of the body
Vec3 GetMiddle( const ColliderBody& body );

// Note: The number of bones from this one up to the root, both included
u32 GetDepth( const ModelSource& source, u32 bone );

void Transform( ColliderData& data, const Matrix44& matrix );
} // namespace BodyOperations
