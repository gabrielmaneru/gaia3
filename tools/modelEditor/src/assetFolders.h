#pragma once

#include <core/system/resourceManager.h>
#include <core/system/types.h>

#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

struct ModelSource;

// The assets folders that the editor reads files from and writes them to
namespace AssetFolders
{
struct MissingFile
{
	std::string name;

	// Note: The folder where the editor finds the file
	std::string folder;
};

// Note: The name of the project that has the folder, like sandbox for samples/sandbox/assets
std::string GetName( std::string_view folder );

// Note: The files of an exported model that a game with only that folder and the engine's wouldn't find. An .obj needs its material
// libraries, and an .fbx has the materials inside
std::vector<MissingFile> FindMissingFiles( ResourceManager& manager, const ModelSource& source, bool bObj, std::string_view folder );

// Note: Where a file of the model goes in an assets folder. It is next to the model, and a model that isn't in that folder yet gets one of its own
// in it, with its name
template <typename TResource>
std::string GetSavePath( const ResourceManager& manager, std::string_view fileName, std::string_view folder, std::string_view modelPath )
{
	const std::filesystem::path name( fileName );
	const bool                  bThere = !modelPath.empty() && manager.Editor_FindFolder( modelPath ) == folder;
	const std::string           nextTo = bThere ? std::string( modelPath ) : manager.Editor_FindFile<TResource>( name.stem().string(), folder );
	if( nextTo.empty() && !name.has_parent_path() )
		return ( std::filesystem::path( folder ) / name.stem() / name ).string();

	return manager.Editor_GetSavePath<TResource>( fileName, folder, nextTo );
}

// Note: A list with every folder, where the project's goes first
bool DrawPicker( std::string& folder );
} // namespace AssetFolders
