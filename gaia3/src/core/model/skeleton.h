#pragma once

#include <core/math/matrix.h>
#include <core/model/skeletonData.h>
#include <core/system/types.h>

#include <vector>

// Where something else than its parent puts a bone, in the model
struct BoneMatrix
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

	// Note: A pose of other bones, or an empty one, is the one at rest. The bones with a matrix stay there, and those
	// under them follow
	void                SetPose( const SkeletonPose& pose, const std::vector<BoneMatrix>& boneMatrices = {} );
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
