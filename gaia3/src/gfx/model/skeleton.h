#pragma once

#include <core/types.h>
#include <math/matrix.h>
#include <math/quaternion.h>
#include <math/scaledTransform.h>
#include <math/vector.h>

#include <string>
#include <vector>

// Note: Its default transform is its place inside its parent
struct BoneData
{
	static constexpr u32 kNoParent = ~0u;

	std::string     name;
	u32             parent = kNoParent;
	ScaledTransform defaultTransform;
};

// What a skeleton starts from, one per model resource. The root matrix sits above the bones without a parent. It
// resets and poses the Skeleton each instance has
struct SkeletonData
{
	static constexpr u32 kNoParent = BoneData::kNoParent;

	std::vector<BoneData> bones;
	Matrix44              rootMatrix;

	u64  GetBoneCount() const { return bones.size(); }
	bool IsEmpty() const { return bones.empty(); }
};

// Where something else than its parent puts a bone, in the model
struct PlacedBone
{
	u32      bone = 0;
	Matrix44 matrix;
};

// One instance's pose of a SkeletonData, one per model component: each bone's place in its parent, and in the model
class Skeleton
{
public:
	// Note: Every bone at its default transform, posed
	void Reset( const SkeletonData& data );

	// Note: Every bone at its default transform, Pose afterwards
	void ResetLocals( const SkeletonData& data );

	// Note: Parents before children, whatever their order. The placed ones stay where they are put, and those under them follow
	void Pose( const SkeletonData& data, const std::vector<PlacedBone>& placedBones = {} );

	// Note: Whether the last Pose had any, as a Reset takes them back
	bool HasPlacedBones() const { return m_bPlacedBones; }

	void Clear();
	bool IsEmpty() const { return m_Locals.empty(); }
	u64  GetBoneCount() const { return m_Locals.size(); }

	// Note: The setters normalize the rotation, which asserts it isn't zero. Pose afterwards
	const ScaledTransform& GetLocalTransform( u32 bone ) const;
	void                   SetLocalTransform( u32 bone, const ScaledTransform& local );
	const Vec3&            GetLocalPosition( u32 bone ) const;
	void                   SetLocalPosition( u32 bone, const Vec3& position );
	const Quat&            GetLocalRotation( u32 bone ) const;
	void                   SetLocalRotation( u32 bone, const Quat& rotation );
	const Vec3&            GetLocalScale( u32 bone ) const;
	void                   SetLocalScale( u32 bone, const Vec3& scale );

	// Note: The bone's matrix in the model, from the last Pose
	const Matrix44& GetObjectMatrix( u32 bone ) const;

private:
	std::vector<ScaledTransform> m_Locals;
	std::vector<Matrix44>        m_Objects;
	bool                         m_bPlacedBones = false;
};
