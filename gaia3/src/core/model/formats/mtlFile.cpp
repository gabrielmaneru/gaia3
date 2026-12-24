#include "mtlFile.h"

#include <core/system/log.h>
#include <core/utils/containers.h>

#include <algorithm>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>

namespace
{
// Note: .mtl colors have no alpha
bool ParseColor( std::istringstream& stream, Color& outValue )
{
	return static_cast<bool>( stream >> outValue.r >> outValue.g >> outValue.b );
}

bool ParseFloat( std::istringstream& stream, float& outValue )
{
	return static_cast<bool>( stream >> outValue );
}

// Note: There can be options before the file name, like "-s 1 1 1"
std::string ReadTextureName( std::istringstream& stream )
{
	std::string word;
	std::string fileName;
	while( stream >> word )
	{
		fileName = word;
	}
	return fileName;
}

// Note: All the bump keywords are the normal map. Empty for a line that Write leaves as it is
std::string GetValueKey( std::string_view keyword )
{
	if( keyword == "map_Bump" || keyword == "map_bump" || keyword == "bump" || keyword == "norm" )
		return "map_Bump";

	for( const char* known : { "Kd", "Ke", "Ns", "Pr", "Pm", "map_Kd", "map_d", "map_Pr", "map_Pm", "map_Ke", "shader", "two_sided" } )
	{
		if( keyword == known )
			return known;
	}
	return "";
}

bool HaveSameValue( std::string_view key, const MaterialData& a, const MaterialData& b )
{
	if( key == "Kd" )
		return a.diffuseColor == b.diffuseColor;
	if( key == "Ke" )
		return a.emissiveColor.has_value() == b.emissiveColor.has_value() && ( !a.emissiveColor.has_value() || *a.emissiveColor == *b.emissiveColor );
	if( key == "Ns" )
		return a.shininess == b.shininess;
	if( key == "Pr" )
		return a.roughness == b.roughness;
	if( key == "Pm" )
		return a.metallic == b.metallic;
	if( key == "map_Kd" )
		return a.diffuseTexture == b.diffuseTexture;
	if( key == "map_d" )
		return a.opacityTexture == b.opacityTexture;
	if( key == "map_Bump" )
		return a.normalTexture == b.normalTexture;
	if( key == "map_Pr" )
		return a.roughnessTexture == b.roughnessTexture;
	if( key == "map_Pm" )
		return a.metallicTexture == b.metallicTexture;
	if( key == "map_Ke" )
		return a.emissiveTexture == b.emissiveTexture;
	if( key == "shader" )
		return a.shader == b.shader;
	return a.bTwoSided == b.bTwoSided;
}

// Note: The shortest text that reads back as the same number
std::string FormatNumber( float value )
{
	char buffer[32];
	const auto [end, errorCode] = std::to_chars( buffer, buffer + sizeof( buffer ), value );
	return std::string( buffer, errorCode == std::errc() ? end : buffer );
}

std::string FormatColor( const char* keyword, const Color& color )
{
	return std::string( keyword ) + " " + FormatNumber( color.r ) + " " + FormatNumber( color.g ) + " " + FormatNumber( color.b );
}

// Note: Values that are the default have no line
std::vector<std::pair<std::string, std::string>> GetValueLines( const MaterialData& material )
{
	std::vector<std::pair<std::string, std::string>> lines = { { "Kd", FormatColor( "Kd", material.diffuseColor ) } };
	auto                                             addIf = [&lines]( bool bHas, const char* key, const std::string& line ) {
		if( bHas )
		{
			lines.push_back( { key, line } );
		}
	};
	addIf( material.emissiveColor.has_value(), "Ke", material.emissiveColor.has_value() ? FormatColor( "Ke", *material.emissiveColor ) : "" );
	addIf( material.shininess > 0.0f, "Ns", "Ns " + FormatNumber( material.shininess ) );
	addIf( material.roughness >= 0.0f, "Pr", "Pr " + FormatNumber( material.roughness ) );
	addIf( material.metallic >= 0.0f, "Pm", "Pm " + FormatNumber( material.metallic ) );
	addIf( !material.diffuseTexture.empty(), "map_Kd", "map_Kd " + material.diffuseTexture );
	addIf( !material.opacityTexture.empty(), "map_d", "map_d " + material.opacityTexture );
	addIf( !material.normalTexture.empty(), "map_Bump", "map_Bump " + material.normalTexture );
	addIf( !material.roughnessTexture.empty(), "map_Pr", "map_Pr " + material.roughnessTexture );
	addIf( !material.metallicTexture.empty(), "map_Pm", "map_Pm " + material.metallicTexture );
	addIf( !material.emissiveTexture.empty(), "map_Ke", "map_Ke " + material.emissiveTexture );
	addIf( material.shader != "default", "shader", "shader " + material.shader );
	addIf( material.bTwoSided, "two_sided", "two_sided" );
	return lines;
}

const MaterialData* FindData( const std::vector<MaterialData>& materials, std::string_view name )
{
	for( const MaterialData& material : materials )
	{
		if( material.name == name )
			return &material;
	}
	return nullptr;
}

// The lines of a .mtl file: those before the first material, and those of each material
struct MtlLines
{
	std::vector<std::string>              header;
	std::vector<std::vector<std::string>> blocks;
};

// Note: Empty when the line has fewer words
std::string GetWord( const std::string& line, u32 index )
{
	std::istringstream stream( line );
	std::string        word;
	for( u32 i = 0; i <= index; ++i )
	{
		word.clear();
		stream >> word;
	}
	return word;
}

MtlLines ReadLines( std::string_view path )
{
	MtlLines      result;
	std::ifstream file{ std::string( path ) };
	std::string   line;
	while( std::getline( file, line ) )
	{
		if( !line.empty() && line.back() == '\r' )
		{
			line.pop_back();
		}

		if( GetWord( line, 0 ) == "newmtl" )
		{
			result.blocks.emplace_back();
		}
		( result.blocks.empty() ? result.header : result.blocks.back() ).push_back( line );
	}
	return result;
}

std::string JoinLines( const std::vector<std::string>& lines )
{
	std::string text;
	for( const std::string& line : lines )
	{
		text += line + "\n";
	}
	return text;
}

// Note: Changes the lines of a material to its new values. The lines of values that are the same don't change
std::vector<std::string> UpdateLines( const std::vector<std::string>& block, const MaterialData& original, const MaterialData& after )
{
	const std::vector<std::pair<std::string, std::string>> valueLines = GetValueLines( after );
	std::vector<std::string>                               lines;
	std::vector<std::string>                               doneKeys;
	for( const std::string& line : block )
	{
		const std::string key = GetValueKey( GetWord( line, 0 ) );
		if( key.empty() || HaveSameValue( key, original, after ) )
		{
			lines.push_back( line );
			continue;
		}

		if( Contains( doneKeys, key ) )
			continue;
		doneKeys.push_back( key );

		for( const auto& [valueKey, valueLine] : valueLines )
		{
			if( valueKey == key )
			{
				lines.push_back( valueLine );
			}
		}
	}

	// Note: Goes after the last line of the material, before its blank ones
	u64 insertAt = lines.size();
	while( insertAt > 1 && lines[insertAt - 1].find_first_not_of( " \t" ) == std::string::npos )
	{
		--insertAt;
	}
	for( const auto& [valueKey, valueLine] : valueLines )
	{
		if( !HaveSameValue( valueKey, original, after ) && !Contains( doneKeys, valueKey ) )
		{
			lines.insert( lines.begin() + static_cast<i64>( insertAt++ ), valueLine );
		}
	}
	return lines;
}

bool SaveText( std::string_view path, const std::string& text )
{
	std::ofstream file( std::string( path ), std::ios::binary );
	if( !file.is_open() )
	{
		GAIA_ERROR( "Material: failed to open {} for writing", path );
		return false;
	}

	file << text;
	if( !file.good() )
	{
		GAIA_ERROR( "Material: failed to write {}", path );
		return false;
	}
	return true;
}
} // namespace

bool MtlFile::Read( std::string_view path, std::vector<MaterialData>& outMaterials )
{
	outMaterials.clear();

	std::ifstream file{ std::string( path ) };
	if( !file.is_open() )
	{
		GAIA_ERROR( "Material: failed to open {}", path );
		return false;
	}

	std::ostringstream text;
	text << file.rdbuf();
	return ReadText( text.str(), outMaterials, path );
}

bool MtlFile::ReadText( std::string_view text, std::vector<MaterialData>& outMaterials, std::string_view path )
{
	outMaterials.clear();
	std::istringstream file{ std::string( text ) };

	// Note: Values before the first newmtl go to a material without a name
	auto currentMaterial = [&outMaterials]() -> MaterialData& {
		if( outMaterials.empty() )
		{
			outMaterials.emplace_back();
		}
		return outMaterials.back();
	};

	u64         lineNumber = 0;
	std::string line;
	while( std::getline( file, line ) )
	{
		++lineNumber;

		std::istringstream lineStream( line );
		std::string        keyword;
		lineStream >> keyword;

		if( keyword == "newmtl" )
		{
			MaterialData material;
			lineStream >> material.name;

			const bool bRepeated = std::any_of( outMaterials.begin(), outMaterials.end(), [&material]( const MaterialData& existing ) {
				return existing.name == material.name;
			} );
			if( bRepeated )
			{
				GAIA_WARN( "Material: {} defines {} twice, the first one is used", path, material.name );
			}

			outMaterials.push_back( material );
		}
		else if( keyword == "Kd" )
		{
			if( !ParseColor( lineStream, currentMaterial().diffuseColor ) )
			{
				GAIA_ERROR( "Material: invalid color at {}:{}", path, lineNumber );
				return false;
			}
		}
		else if( keyword == "Ke" )
		{
			Color color;
			if( !ParseColor( lineStream, color ) )
			{
				GAIA_ERROR( "Material: invalid color at {}:{}", path, lineNumber );
				return false;
			}
			currentMaterial().emissiveColor = color;
		}
		else if( keyword == "map_Ke" )
		{
			currentMaterial().emissiveTexture = ReadTextureName( lineStream );
		}
		else if( keyword == "map_Kd" )
		{
			currentMaterial().diffuseTexture = ReadTextureName( lineStream );
		}
		else if( keyword == "map_d" )
		{
			currentMaterial().opacityTexture = ReadTextureName( lineStream );
		}
		else if( keyword == "map_Bump" || keyword == "map_bump" || keyword == "bump" || keyword == "norm" )
		{
			currentMaterial().normalTexture = ReadTextureName( lineStream );
		}
		else if( keyword == "Ns" || keyword == "Pr" || keyword == "Pm" )
		{
			MaterialData& material = currentMaterial();
			float*        value    = &material.metallic;
			if( keyword == "Ns" )
			{
				value = &material.shininess;
			}
			else if( keyword == "Pr" )
			{
				value = &material.roughness;
			}
			if( !ParseFloat( lineStream, *value ) )
			{
				GAIA_ERROR( "Material: invalid {} at {}:{}", keyword, path, lineNumber );
				return false;
			}
		}
		else if( keyword == "map_Pr" )
		{
			currentMaterial().roughnessTexture = ReadTextureName( lineStream );
		}
		else if( keyword == "map_Pm" )
		{
			currentMaterial().metallicTexture = ReadTextureName( lineStream );
		}
		else if( keyword == "shader" )
		{
			lineStream >> currentMaterial().shader;
		}
		else if( keyword == "two_sided" )
		{
			currentMaterial().bTwoSided = true;
		}
	}

	currentMaterial();
	return true;
}

bool MtlFile::Write( std::string_view path, const std::vector<MaterialData>& materials )
{
	MtlLines                  fileLines;
	std::vector<MaterialData> before;
	if( std::filesystem::exists( std::string( path ) ) )
	{
		if( !Read( path, before ) )
			return false;

		fileLines = ReadLines( path );
	}

	std::string              text = JoinLines( fileLines.header );
	std::vector<std::string> written;
	for( const std::vector<std::string>& block : fileLines.blocks )
	{
		const std::string   name     = GetWord( block[0], 1 );
		const MaterialData* after    = FindData( materials, name );
		const MaterialData* original = FindData( before, name );
		const bool          bUpdated = after != nullptr && original != nullptr && !Contains( written, name );
		text += JoinLines( bUpdated ? UpdateLines( block, *original, *after ) : block );
		if( bUpdated )
		{
			written.push_back( name );
		}
	}

	std::vector<MaterialData> added;
	for( const MaterialData& material : materials )
	{
		if( FindData( before, material.name ) == nullptr )
		{
			added.push_back( material );
		}
	}
	const std::string addedText = WriteText( added );
	text += ( text.empty() || addedText.empty() || text.ends_with( "\n\n" ) ? "" : "\n" ) + addedText;

	return SaveText( path, text );
}

std::string MtlFile::WriteText( const std::vector<MaterialData>& materials )
{
	std::string text;
	for( const MaterialData& material : materials )
	{
		text += ( text.empty() ? "" : "\n" ) + std::string( "newmtl " ) + material.name + "\n";
		for( const auto& [valueKey, valueLine] : GetValueLines( material ) )
		{
			text += valueLine + "\n";
		}
	}
	return text;
}
