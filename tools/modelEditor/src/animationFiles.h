#pragma once

#include "editableModelSource.h"

#include <core/model/skeletonAsset.h>

#include <map>
#include <string>
#include <string_view>
#include <vector>

class ResourceManager;

// The .skel and the .clips of the model that is being edited. The model has its own copy of the bones and the clips, which are edited like the
// rest of it. This opens them from their files, and writes the ones that changed
//
// The files are found by name, in the assets folder of the model or the engine's
class AnimationFiles
{
public:
	explicit AnimationFiles( ResourceManager& manager )
	    : m_Manager( manager )
	{
	}

	// Note: For a model that was just read from modelPath. One that doesn't name its files uses the ones called like it. The clips that came with
	// the model are added to the dictionary, or are a new one
	void Open( EditableModelSource& source, const std::string& modelPath );

	// Note: For an edit that can't change the skeleton. The bones that it adds are only of the model. Returns what it would change in the .skel, for a
	// message, or an empty text
	static std::string KeepSkeleton( const EditableModelSource& before, EditableModelSource& edited );

	// Note: Writes the files that changed since they were opened. A new one gets the name of the model, and goes next to it
	bool Save( EditableModelSource& source, const std::string& modelPath );

	// Note: The model gets the bones that it doesn't have, at the end of the list, and those under another bone go where the skeleton says. Its
	// clips are new ones, as they were for another skeleton
	bool UseSkeleton( EditableModelSource& source, const std::string& name, const std::string& modelPath );

	// Note: Changes the clips of the model for those of the file. Returns false when they are for another skeleton
	bool UseClips( EditableModelSource& source, const std::string& name, const std::string& modelPath );

	// Note: With any skeleton
	bool HasClips( const std::string& name, const std::string& modelPath ) const;

	std::vector<std::string> GetSkeletonNames( const std::string& modelPath ) const;

	// Note: Only the ones for that skeleton. Reads each file, so it isn't for every frame
	std::vector<std::string> GetClipsNames( const std::string& skeleton, const std::string& modelPath ) const;

	bool HasSkeletonFile( const EditableModelSource& source, const std::string& modelPath ) const;

	// Note: The other models and dictionaries that have the skeleton, one in each line. Reads all of them, so it isn't for every frame
	std::vector<std::string> FindSkeletonUsers( const EditableModelSource& source, const std::string& modelPath ) const;

	// Note: Whether saving writes them. AreClipsChanged makes the whole text of the file, so it isn't for every frame
	bool IsSkeletonChanged( const EditableModelSource& source, const std::string& modelPath ) const;
	bool AreClipsChanged( const EditableModelSource& source, const std::string& modelPath ) const;

private:
	template <typename TResource>
	std::string FindPath( const std::string& name, const std::string& modelPath ) const;

	template <typename TResource>
	std::vector<std::string> GetNames( const std::string& modelPath ) const;

	// Note: The name of the model, with a number when another file has it
	template <typename TResource, typename TSaved>
	std::string MakeNewName( const std::string& modelPath, const std::map<std::string, TSaved>& saved ) const;

	template <typename TResource>
	std::string GetSavePath( const std::string& name, const char* extension, const std::string& modelPath ) const;

	std::string GetFolder( const std::string& modelPath ) const;

	void OpenSkeleton( EditableModelSource& source, const std::string& modelPath );
	void OpenClips( EditableModelSource& source, const std::string& modelPath );
	bool SaveSkeleton( EditableModelSource& source, const std::string& modelPath );
	bool SaveClips( EditableModelSource& source, const std::string& modelPath );

	ResourceManager& m_Manager;

	// Note: What each file had when it was opened or saved, by path. More than one, as an undo can go back to another file
	std::map<std::string, SkeletonHierarchy> m_SavedSkeletons;
	std::map<std::string, std::string>       m_SavedClips;
};
