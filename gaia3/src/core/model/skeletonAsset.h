#pragma once

#include <core/system/resource.h>
#include <core/system/types.h>

#include <string>
#include <string_view>
#include <vector>

// The names of some bones and which one each is under. Each one goes after its parent, next to the others under it
struct SkeletonHierarchy
{
	static constexpr u32 kNoBone = ~0u;

	struct Bone
	{
		std::string name;
		u32         parent = kNoBone;

		bool operator==( const Bone& rhs ) const = default;
	};

	std::vector<Bone> bones;

	// Note: kNoBone when it doesn't have it
	u32 FindBone( std::string_view name ) const;

	// Note: The first thing that other doesn't have like this, to say it in a message. Empty when it has these bones, under the same ones and in any
	// order. It can have more, even between two of these
	std::string FindDifference( const SkeletonHierarchy& other ) const;
};

// A .skel file: the bones that several models share, so they can use the same clips. Where the bones are belongs to each model, so the models
// can have other proportions
class SkeletonAsset : public Resource
{
	RTTI_DECLARE_RESOURCE( SkeletonAsset )
public:
	explicit SkeletonAsset( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: Returns false when the file isn't valid, for example when two bones have the same name. The log says why
	static bool ReadFile( std::string_view path, SkeletonHierarchy& outHierarchy );

	// Note: The same, from the text of a file
	static bool ReadText( const std::string& text, SkeletonHierarchy& outHierarchy );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	const SkeletonHierarchy& GetHierarchy() const { return m_Hierarchy; }

	static bool        Editor_WriteFile( std::string_view path, const SkeletonHierarchy& hierarchy );
	static std::string Editor_WriteText( const SkeletonHierarchy& hierarchy );
	bool               Editor_SaveAsInternal( std::string_view path ) override;

private:
	SkeletonHierarchy m_Hierarchy;
};
