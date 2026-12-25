#pragma once

#include <core/math/matrix.h>
#include <core/math/scaledTransform.h>
#include <core/system/types.h>

#include <string>
#include <string_view>
#include <vector>

// Note: Its default transform is its place in its parent
struct BoneData
{
	static constexpr u32 kNoParent = ~0u;

	std::string     name;
	u32             parent = kNoParent;
	ScaledTransform defaultTransform;

	// Note: The index after the last bone under it, so the bone and everything under it go from its own index to this one
	u32 end = 0;
};

// The place of every bone in its parent
struct SkeletonPose
{
	std::vector<ScaledTransform> bones;

	bool IsEmpty() const { return bones.empty(); }
};

// The bones of a model. Each one comes after its parent and next to the others under it. The root matrix goes above the bones without a parent
struct SkeletonData
{
	static constexpr u32 kNoParent = BoneData::kNoParent;

	std::vector<BoneData> bones;
	Matrix44              rootMatrix;

	u64  GetBoneCount() const { return bones.size(); }
	bool IsEmpty() const { return bones.empty(); }

	// Note: The first one with that name, or kNoParent
	u32 FindBone( std::string_view name ) const;

	SkeletonPose GetRestPose() const;
};
