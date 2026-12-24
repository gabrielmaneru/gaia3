#pragma once

#include <core/math/matrix.h>
#include <core/model/skeletonData.h>
#include <core/system/types.h>

#include <vector>

// The place of a bone in the model, for a bone that doesn't follow its parent
struct BoneMatrix
{
	u32      bone = 0;
	Matrix44 matrix;
};

// The pose of the bones of one entity, to draw its model with. It doesn't know what poses it
class Skeleton
{
public:
	// Note: Starts in the rest pose of these bones. The data has to outlive the skeleton, or be replaced before the next pose
	void SetData( const SkeletonData& data );

	// Note: Null when it has no bones
	const SkeletonData* GetData() const { return m_Data; }

	// Note: A pose that doesn't fit the bones gives the rest pose. The bones in boneMatrices go there, and their children follow them
	void                SetPose( const SkeletonPose& pose, const std::vector<BoneMatrix>& boneMatrices = {} );
	const SkeletonPose& GetPose() const { return m_Pose; }

	void Clear();
	bool IsEmpty() const { return m_Objects.empty(); }
	u64  GetBoneCount() const { return m_Objects.size(); }

	// Note: The matrix of the bone in the model's space
	const Matrix44& GetObjectMatrix( u32 bone ) const;

private:
	const SkeletonData*   m_Data = nullptr;
	SkeletonPose          m_Pose;
	std::vector<Matrix44> m_Objects;
};
