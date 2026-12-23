#pragma once

#include <core/math/matrix.h>
#include <core/math/scaledTransform.h>
#include <core/system/types.h>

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
