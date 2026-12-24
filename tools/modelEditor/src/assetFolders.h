#pragma once

#include <core/system/types.h>

#include <string>
#include <string_view>
#include <vector>

class ResourceManager;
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

// Note: A list with every folder, where the project's goes first
bool DrawPicker( std::string& folder );
} // namespace AssetFolders
