#pragma once

#include <core/model/animationClip.h>
#include <core/model/skeletonAsset.h>
#include <core/system/resource.h>
#include <core/system/resourceRef.h>

#include <string>
#include <string_view>
#include <vector>

struct ClipDictionaryData
{
	// Note: The name of the asset
	std::string skeleton;

	// Note: The channels of the clips have indices into these names
	std::vector<std::string> bones;

	AnimationLibrary library;

	// Note: Changes the indices to those of the skeleton. The channels of a bone that it doesn't have are removed, and each bone gives a warning
	void UseBonesOf( const SkeletonHierarchy& hierarchy );
};

// A .clips file: the clips of a skeleton, for all the models that share it. In the file the bones have names, so it still works when the bones of
// the skeleton change order
class ClipDictionary : public Resource
{
	RTTI_DECLARE_RESOURCE( ClipDictionary )
public:
	explicit ClipDictionary( std::string_view path, ResourceState state = ResourceState::NotLoaded );

	// Note: Returns false when the file isn't valid, for example when the keys of a curve aren't in order. The log says why. It doesn't look for the
	// skeleton
	static bool ReadFile( std::string_view path, ClipDictionaryData& outData );

	// Note: The same, from the text of a file
	static bool ReadText( const std::string& text, ClipDictionaryData& outData );

	// Note: For one made in code. ResourceManager::LinkResource then finds its skeleton
	void Build( ClipDictionaryData data );

	bool LoadInternal() override;
	bool UnloadInternal() override;

	// Note: The bones of the clips have the indices of the skeleton
	const AnimationLibrary&           GetLibrary() const { return m_Data.library; }
	const ResourceRef<SkeletonAsset>& GetSkeleton() const { return m_Skeleton; }

	static bool        Editor_WriteFile( std::string_view path, const ClipDictionaryData& data );
	static std::string Editor_WriteText( const ClipDictionaryData& data );
	bool               Editor_SaveAsInternal( std::string_view path ) override;

protected:
	void GetReferences( std::vector<ResourceRefBase*>& outReferences ) override;
	bool LinkInternal() override;

private:
	ClipDictionaryData         m_Data;
	ResourceRef<SkeletonAsset> m_Skeleton;
};
