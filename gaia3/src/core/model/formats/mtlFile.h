#pragma once

#include <core/model/materialData.h>

#include <string>
#include <string_view>
#include <vector>

class MtlFile
{
public:
	// Note: Skips the lines it doesn't know. A file without newmtl lines is a single material without a name
	static bool Read( std::string_view path, std::vector<MaterialData>& outMaterials );

	// Note: Reads from a text. path is only used in errors
	static bool ReadText( std::string_view text, std::vector<MaterialData>& outMaterials, std::string_view path = "memory" );

	// Note: Keeps the lines of the file that it doesn't know or that didn't change
	static bool Write( std::string_view path, const std::vector<MaterialData>& materials );

	// Note: Writes every material as a new block
	static std::string WriteText( const std::vector<MaterialData>& materials );
};
