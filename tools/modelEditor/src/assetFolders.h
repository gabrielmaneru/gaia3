#pragma once

#include <core/system/types.h>

#include <string>
#include <string_view>
#include <vector>

class ResourceManager;
struct ModelSource;

// The assets folders the editor opens files from and writes them to
namespace AssetFolders
{
struct MissingFile
{
	std::string name;

	// Note: Where the editor finds it
	std::string folder;
};

// Note: Of the project it belongs to, like sandbox for samples/sandbox/assets
std::string GetName( std::string_view folder );

// Note: What a game with only that folder and the engine's wouldn't find of an exported model. An .obj needs its libraries,
// and an .fbx has its materials inside
std::vector<MissingFile> FindMissingFiles( ResourceManager& manager, const ModelSource& source, bool bObj, std::string_view folder );

// Note: A dropdown with every folder, the project's first
bool DrawPicker( std::string& folder );
} // namespace AssetFolders
