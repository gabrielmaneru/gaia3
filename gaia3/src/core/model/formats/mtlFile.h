#pragma once

#include <core/model/materialData.h>

#include <string>
#include <string_view>
#include <vector>

class MtlFile
{
public:
	// Note: Unknown lines are skipped, a file without newmtl lines is one unnamed material
	static bool Read( std::string_view path, std::vector<MaterialData>& outMaterials );

	// Note: Read on text already in memory, path only names it in errors
	static bool ReadText( std::string_view text, std::vector<MaterialData>& outMaterials, std::string_view path = "memory" );

	// Note: Keeps the lines a file already has for values it doesn't read or that didn't change
	static bool Write( std::string_view path, const std::vector<MaterialData>& materials );

	// Note: Each material as a new block, all its values written
	static std::string WriteText( const std::vector<MaterialData>& materials );
};
