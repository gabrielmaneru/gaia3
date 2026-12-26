#include "animationFiles.h"

#include "assetFolders.h"
#include "gmodelFile.h"
#include "modelOperations.h"

#include <core/animation/clipDictionary.h>
#include <core/gfx/model.h>
#include <core/model/formats/fbxFile.h>
#include <core/system/log.h>
#include <core/system/resourceManager.h>
#include <core/utils/containers.h>
#include <core/utils/jsonText.h>
#include <core/utils/text.h>

#include <filesystem>
#include <utility>

namespace
{
std::string GetStem( const std::string& path )
{
	return std::filesystem::path( path ).stem().string();
}

// Note: Every bone, with the indices of the model
SkeletonHierarchy GetAllBones( const ModelSource& source )
{
	SkeletonHierarchy bones;
	for( const BoneData& bone : source.skeleton.bones )
	{
		bones.bones.push_back( { bone.name, bone.parent } );
	}
	return bones;
}

// Note: Only the bones that the skeleton has. The others give a warning
ClipDictionaryData MakeDictionary( const EditableModelSource& source )
{
	ClipDictionaryData data;
	data.skeleton = source.skeletonName;
	data.library  = source.animationLib;
	for( const BoneData& bone : source.skeleton.bones )
	{
		data.bones.push_back( bone.name );
	}
	data.UseBonesOf( source.GetHierarchy() );
	return data;
}

std::string MakeText( const EditableModelSource& source )
{
	return ClipDictionary::Editor_WriteText( MakeDictionary( source ) );
}

// Note: The text of one clip, to know if two are the same
std::string MakeClipText( const EditableModelSource& source, const AnimationClip& clip )
{
	ClipDictionaryData data;
	data.library.clips = { clip };
	for( const BoneData& bone : source.skeleton.bones )
	{
		data.bones.push_back( bone.name );
	}
	return ClipDictionary::Editor_WriteText( data );
}

// Note: A dictionary finds its clips by name, and those of another program can have none or repeat it
void GiveClipsTheirOwnNames( EditableModelSource& source )
{
	const std::vector<AnimationClip> clips = std::move( source.animationLib.clips );
	source.animationLib.clips.clear();
	for( const AnimationClip& clip : clips )
	{
		const std::string name = ModelOperations::GetUniqueClipName( source, clip.name.empty() ? "Clip" : clip.name );
		source.animationLib.clips.push_back( clip );
		source.animationLib.clips.back().name = name;
	}
}

// Note: The bones that the skeleton doesn't have are only of the model
void MarkExtraBones( EditableModelSource& source, const SkeletonHierarchy& skeleton )
{
	for( u32 bone = 0; bone < source.GetBoneCount(); ++bone )
	{
		source.bones[bone].Editor_bExtra = skeleton.FindBone( source.skeleton.bones[bone].name ) == SkeletonHierarchy::kNoBone;
	}
}

// Note: The bone above it in the skeleton. The ones that only the model has don't count
u32 GetSkeletonParent( const ModelSource& source, u32 bone, const SkeletonHierarchy& skeleton )
{
	u32 parent = source.skeleton.bones[bone].parent;
	while( parent < source.GetBoneCount() && skeleton.FindBone( source.skeleton.bones[parent].name ) == SkeletonHierarchy::kNoBone )
	{
		parent = source.skeleton.bones[parent].parent;
	}
	return parent < source.GetBoneCount() ? parent : ModelSource::kNoIndex;
}

// Note: Adds the bones that the model doesn't have, and puts the others under the ones that the skeleton says. The bones that only the model has
// stay as they are. SortBones has to be called after it
void AddSkeletonBones( EditableModelSource& source, const SkeletonHierarchy& skeleton )
{
	const bool bJoints = ModelOperations::HasJoints( source ) || source.GetBoneCount() == 0;
	for( const SkeletonHierarchy::Bone& bone : skeleton.bones )
	{
		if( source.FindBone( bone.name ) != ModelSource::kNoIndex )
			continue;

		// Note: It goes to the same place as its parent, and moves nothing
		const u32 parent = bone.parent < skeleton.bones.size() ? source.FindBone( skeleton.bones[bone.parent].name ) : ModelSource::kNoIndex;
		const u32 added  = source.AddBone( bone.name, parent, ScaledTransform(), bJoints );
		if( parent != ModelSource::kNoIndex )
		{
			source.bones[added].bBound     = source.bones[parent].bBound;
			source.bones[added].bindMatrix = source.bones[parent].bindMatrix;
		}
	}

	// Note: From the first to the last, so the bones above are already in place
	for( const SkeletonHierarchy::Bone& bone : skeleton.bones )
	{
		const u32 index  = source.FindBone( bone.name );
		const u32 parent = bone.parent < skeleton.bones.size() ? source.FindBone( skeleton.bones[bone.parent].name ) : ModelSource::kNoIndex;
		if( GetSkeletonParent( source, index, skeleton ) != parent )
		{
			ModelOperations::SetBoneParent( source, index, parent );
		}
	}
	MarkExtraBones( source, skeleton );
}
} // namespace

void AnimationFiles::Open( EditableModelSource& source, const std::string& modelPath )
{
	m_SavedSkeletons.clear();
	m_SavedClips.clear();
	GiveClipsTheirOwnNames( source );
	OpenSkeleton( source, modelPath );
	OpenClips( source, modelPath );
}

std::string AnimationFiles::KeepSkeleton( const EditableModelSource& before, EditableModelSource& edited )
{
	const SkeletonHierarchy skeleton   = before.GetHierarchy();
	const std::string       difference = skeleton.FindDifference( GetAllBones( edited ) );
	if( difference.empty() )
	{
		MarkExtraBones( edited, skeleton );
	}
	return difference;
}

bool AnimationFiles::Save( EditableModelSource& source, const std::string& modelPath )
{
	// Note: A model that nothing moves has neither
	const bool bMoves = ModelOperations::HasJoints( source ) || !source.animationLib.IsEmpty() || !source.skeletonName.empty();
	return !bMoves || ( SaveSkeleton( source, modelPath ) && SaveClips( source, modelPath ) );
}

bool AnimationFiles::UseSkeleton( EditableModelSource& source, const std::string& name, const std::string& modelPath )
{
	const std::string path = FindPath<SkeletonAsset>( name, modelPath );
	SkeletonHierarchy skeleton;
	if( !SkeletonAsset::ReadFile( path, skeleton ) )
		return false;

	source.skeletonName = name;
	source.clipsName.clear();
	AddSkeletonBones( source, skeleton );
	m_SavedSkeletons[path] = std::move( skeleton );
	return true;
}

bool AnimationFiles::UseClips( EditableModelSource& source, const std::string& name, const std::string& modelPath )
{
	const std::string  path = FindPath<ClipDictionary>( name, modelPath );
	ClipDictionaryData data;
	if( !ClipDictionary::ReadFile( path, data ) || data.skeleton != source.skeletonName )
		return false;

	data.UseBonesOf( GetAllBones( source ) );
	source.animationLib = std::move( data.library );
	source.clipsName    = name;
	m_SavedClips[path]  = MakeText( source );
	return true;
}

bool AnimationFiles::HasClips( const std::string& name, const std::string& modelPath ) const
{
	return Contains( GetNames<ClipDictionary>( modelPath ), name );
}

std::vector<std::string> AnimationFiles::GetSkeletonNames( const std::string& modelPath ) const
{
	return GetNames<SkeletonAsset>( modelPath );
}

std::vector<std::string> AnimationFiles::GetClipsNames( const std::string& skeleton, const std::string& modelPath ) const
{
	std::vector<std::string> names;
	for( const std::string& name : GetNames<ClipDictionary>( modelPath ) )
	{
		ClipDictionaryData data;
		if( ClipDictionary::ReadFile( FindPath<ClipDictionary>( name, modelPath ), data ) && data.skeleton == skeleton )
		{
			names.push_back( name );
		}
	}
	return names;
}

bool AnimationFiles::HasSkeletonFile( const EditableModelSource& source, const std::string& modelPath ) const
{
	return m_SavedSkeletons.contains( FindPath<SkeletonAsset>( source.skeletonName, modelPath ) );
}

std::vector<std::string> AnimationFiles::FindSkeletonUsers( const EditableModelSource& source, const std::string& modelPath ) const
{
	std::vector<std::string> users;
	for( const std::string& name : GetClipsNames( source.skeletonName, modelPath ) )
	{
		if( name != source.clipsName )
		{
			users.push_back( name + ".clips" );
		}
	}

	// Note: The .fbx and the .gmodel of this same model have the same name
	std::vector<ResourceFile> files;
	for( const std::string& folder : m_Manager.GetFolders() )
	{
		for( const std::vector<ResourceFile>& found : { m_Manager.Editor_GetFiles<Model>( folder ), m_Manager.Editor_GetFiles<GModel>( folder ) } )
		{
			files.insert( files.end(), found.begin(), found.end() );
		}
	}
	for( const ResourceFile& file : files )
	{
		const std::string extension = ToLower( std::filesystem::path( file.path ).extension().string() );
		ModelSource       other;
		if( extension != ".obj" && GetStem( file.path ) != GetStem( modelPath ) && FbxFile::Import( file.path, other ) && other.skeletonName == source.skeletonName )
		{
			users.push_back( std::filesystem::path( file.path ).filename().string() );
		}
	}
	return users;
}

bool AnimationFiles::IsSkeletonChanged( const EditableModelSource& source, const std::string& modelPath ) const
{
	const auto saved = m_SavedSkeletons.find( FindPath<SkeletonAsset>( source.skeletonName, modelPath ) );
	if( saved == m_SavedSkeletons.end() )
		return true;

	const SkeletonHierarchy hierarchy = source.GetHierarchy();
	return !saved->second.FindDifference( hierarchy ).empty() || !hierarchy.FindDifference( saved->second ).empty();
}

bool AnimationFiles::AreClipsChanged( const EditableModelSource& source, const std::string& modelPath ) const
{
	const auto saved = m_SavedClips.find( FindPath<ClipDictionary>( source.clipsName, modelPath ) );
	return saved == m_SavedClips.end() ? !source.animationLib.IsEmpty() : saved->second != MakeText( source );
}

template <typename TResource>
std::string AnimationFiles::FindPath( const std::string& name, const std::string& modelPath ) const
{
	const std::string path = m_Manager.Editor_FindFile<TResource>( name, GetFolder( modelPath ) );
	return path.empty() ? m_Manager.Editor_FindFile<TResource>( name, m_Manager.GetCommonPath() ) : path;
}

template <typename TResource>
std::vector<std::string> AnimationFiles::GetNames( const std::string& modelPath ) const
{
	std::vector<std::string> names;
	for( const std::string& folder : { GetFolder( modelPath ), m_Manager.GetCommonPath() } )
	{
		for( const ResourceFile& file : m_Manager.Editor_GetFiles<TResource>( folder ) )
		{
			names.push_back( file.name );
		}
	}
	SortUnique( names );
	return names;
}

template <typename TResource, typename TSaved>
std::string AnimationFiles::MakeNewName( const std::string& modelPath, const std::map<std::string, TSaved>& saved ) const
{
	// Note: After undoing the first save, the file that it made is still the one of this model
	const std::string stem = GetStem( modelPath );
	std::string       name = stem;
	std::string       path = FindPath<TResource>( name, modelPath );
	for( u32 number = 2; !path.empty() && !saved.contains( path ); ++number )
	{
		name = stem + std::to_string( number );
		path = FindPath<TResource>( name, modelPath );
	}
	return name;
}

template <typename TResource>
std::string AnimationFiles::GetSavePath( const std::string& name, const char* extension, const std::string& modelPath ) const
{
	const std::string path = FindPath<TResource>( name, modelPath );
	return path.empty() ? AssetFolders::GetSavePath<TResource>( m_Manager, name + extension, GetFolder( modelPath ), modelPath ) : path;
}

std::string AnimationFiles::GetFolder( const std::string& modelPath ) const
{
	const std::string folder = m_Manager.Editor_FindFolder( modelPath );
	return folder.empty() ? m_Manager.GetAppPath() : folder;
}

void AnimationFiles::OpenSkeleton( EditableModelSource& source, const std::string& modelPath )
{
	const bool bNamed = !source.skeletonName.empty();
	const bool bMoves = ModelOperations::HasJoints( source ) || !source.animationLib.IsEmpty();
	if( !bNamed && !bMoves )
		return;

	const std::string name = bNamed ? source.skeletonName : GetStem( modelPath );
	const std::string path = FindPath<SkeletonAsset>( name, modelPath );
	if( path.empty() )
	{
		if( bNamed )
		{
			GAIA_WARN( "Model Editor: there is no {}.skel, the skeleton of the model. Saving makes it from its bones", name );
		}
		return;
	}

	SkeletonHierarchy skeleton;
	if( !SkeletonAsset::ReadFile( path, skeleton ) )
	{
		GAIA_WARN( "Model Editor: {} isn't a valid skeleton, so the model gets a new one", path );
		source.skeletonName.clear();
		return;
	}

	// Note: A file with the name of the model can still be for something else
	if( !bNamed && source.FindBone( skeleton.bones[0].name ) == ModelSource::kNoIndex )
		return;

	source.skeletonName          = name;
	const std::string difference = skeleton.FindDifference( GetAllBones( source ) );
	if( !difference.empty() )
	{
		GAIA_WARN( "Model Editor: the bones of the model aren't those of {}.skel, {}. They were changed to match it, and saving the model keeps them", name, difference );
	}
	AddSkeletonBones( source, skeleton );
	source.SortBones();
	m_SavedSkeletons[path] = std::move( skeleton );
}

void AnimationFiles::OpenClips( EditableModelSource& source, const std::string& modelPath )
{
	// Note: The clips that came with the model, from another program or a .gmodel of before
	const AnimationLibrary own = source.animationLib;
	if( !source.clipsName.empty() && FindPath<ClipDictionary>( source.clipsName, modelPath ).empty() )
	{
		GAIA_WARN( "Model Editor: there is no {}.clips, the clips of the model", source.clipsName );
	}

	// Note: Without one with its name or the skeleton's, uses the first one for its skeleton
	const std::vector<std::string> names = source.skeletonName.empty() ? std::vector<std::string>() : GetClipsNames( source.skeletonName, modelPath );
	std::string                    name  = names.empty() ? "" : names[0];
	for( const std::string& other : { source.skeletonName, GetStem( modelPath ), source.clipsName } )
	{
		name = Contains( names, other ) ? other : name;
	}
	source.clipsName.clear();
	if( name.empty() || !UseClips( source, name, modelPath ) )
		return;

	std::string added;
	std::string different;
	for( const AnimationClip& clip : own.clips )
	{
		const AnimationClip* saved = source.animationLib.FindClip( clip.name );
		if( saved == nullptr )
		{
			source.animationLib.clips.push_back( clip );
			added += " " + clip.name;
			continue;
		}

		// Note: An FBX doesn't have the marks nor the ground speed, so not having them isn't a difference
		AnimationClip compared = clip;
		if( compared.marks.empty() && compared.groundSpeed == 0.0f )
		{
			compared.marks       = saved->marks;
			compared.groundSpeed = saved->groundSpeed;
		}
		if( MakeClipText( source, *saved ) != MakeClipText( source, compared ) )
		{
			different += " " + clip.name;
		}
	}
	if( !added.empty() )
	{
		GAIA_INFO( "Model Editor: these clips of the model were added to {}.clips, and saving keeps them:{}", name, added );
	}
	if( !different.empty() )
	{
		GAIA_WARN( "Model Editor: these clips of the model aren't the same as in {}.clips, which is the one that is used:{}", name, different );
	}
}

bool AnimationFiles::SaveSkeleton( EditableModelSource& source, const std::string& modelPath )
{
	if( source.skeletonName.empty() )
	{
		source.skeletonName = MakeNewName<SkeletonAsset>( modelPath, m_SavedSkeletons );
	}

	const std::string& name    = source.skeletonName;
	const bool         bExists = !FindPath<SkeletonAsset>( name, modelPath ).empty();
	if( !IsSkeletonChanged( source, modelPath ) )
		return true;

	// Note: Reads the text first, as another program can give two bones the same name
	const SkeletonHierarchy hierarchy = source.GetHierarchy();
	SkeletonHierarchy       read;
	if( !SkeletonAsset::ReadText( SkeletonAsset::Editor_WriteText( hierarchy ), read ) )
	{
		GAIA_ERROR( "Model Editor: the bones of the model can't make a skeleton, so {}.skel isn't saved", name );
		return false;
	}

	const std::string path = GetSavePath<SkeletonAsset>( name, ".skel", modelPath );
	if( !SkeletonAsset::Editor_WriteFile( path, hierarchy ) )
	{
		GAIA_ERROR( "Model Editor: can't write {}", path );
		return false;
	}
	m_Manager.Editor_AddFile( path );
	m_SavedSkeletons[FindPath<SkeletonAsset>( name, modelPath )] = hierarchy;
	GAIA_INFO( "Model Editor: saved {}", path );

	std::string users;
	if( bExists )
	{
		for( const std::string& user : FindSkeletonUsers( source, modelPath ) )
		{
			users += "\n  " + user;
		}
	}
	if( !users.empty() )
	{
		GAIA_WARN( "Model Editor: {}.skel changed, and it is also the skeleton of others. Open and save each model to give it the same bones:{}", name, users );
	}
	return true;
}

bool AnimationFiles::SaveClips( EditableModelSource& source, const std::string& modelPath )
{
	if( source.animationLib.IsEmpty() && source.clipsName.empty() )
		return true;

	if( source.clipsName.empty() )
	{
		source.clipsName = MakeNewName<ClipDictionary>( modelPath, m_SavedClips );
	}

	const std::string& name  = source.clipsName;
	const std::string  text  = MakeText( source );
	const auto         saved = m_SavedClips.find( FindPath<ClipDictionary>( name, modelPath ) );
	if( saved != m_SavedClips.end() && saved->second == text )
		return true;

	ClipDictionaryData read;
	if( !ClipDictionary::ReadText( text, read ) )
	{
		GAIA_ERROR( "Model Editor: the clips of the model can't make a dictionary, so {}.clips isn't saved", name );
		return false;
	}

	const std::string path = GetSavePath<ClipDictionary>( name, ".clips", modelPath );
	if( !JsonText::WriteFile( path, text ) )
	{
		GAIA_ERROR( "Model Editor: can't write {}", path );
		return false;
	}
	m_Manager.Editor_AddFile( path );
	m_SavedClips[FindPath<ClipDictionary>( name, modelPath )] = text;
	GAIA_INFO( "Model Editor: saved {}", path );
	return true;
}
