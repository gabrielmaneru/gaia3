#pragma once

#include <core/types.h>
#include <math/matrix.h>
#include <math/scaledTransform.h>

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

// The place of each bone in its parent
struct SkeletonPose
{
	std::vector<ScaledTransform> bones;

	bool IsEmpty() const { return bones.empty(); }
};

// The bones of a model, one per model resource. The root matrix sits above those without a parent
struct SkeletonData
{
	static constexpr u32 kNoParent = BoneData::kNoParent;

	std::vector<BoneData> bones;
	Matrix44              rootMatrix;

	u64  GetBoneCount() const { return bones.size(); }
	bool IsEmpty() const { return bones.empty(); }

	SkeletonPose GetRestPose() const;
};

// Where something else than its parent puts a bone, in the model
struct PlacedBone
{
	u32      bone = 0;
	Matrix44 matrix;
};

// The bones of one entity in their pose, which its model is drawn with. It doesn't know who poses it
class Skeleton
{
public:
	// Note: Starts at rest with these bones. They have to outlive it, or be changed before it is posed again
	void SetData( const SkeletonData& data );

	// Note: Null without any bones
	const SkeletonData* GetData() const { return m_Data; }

	// Note: A pose of other bones, or an empty one, is the one at rest. The placed bones stay where they are put, and those
	// under them follow
	void                SetPose( const SkeletonPose& pose, const std::vector<PlacedBone>& placedBones = {} );
	const SkeletonPose& GetPose() const { return m_Pose; }

	void Clear();
	bool IsEmpty() const { return m_Objects.empty(); }
	u64  GetBoneCount() const { return m_Objects.size(); }

	// Note: The bone's matrix in the model
	const Matrix44& GetObjectMatrix( u32 bone ) const;

private:
	const SkeletonData*   m_Data = nullptr;
	SkeletonPose          m_Pose;
	std::vector<Matrix44> m_Objects;
};
