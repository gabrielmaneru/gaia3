#include "material.h"

#include <core/app.h>
#include <core/containers.h>
#include <core/log.h>
#include <gfx/shader.h>
#include <gfx/texture.h>
#include <math/mathHelpers.h>

#include <glad/glad.h>

#include <algorithm>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <sstream>

RTTI_DEFINE_RESOURCE( Material,
                      RTTI_RESOURCE_FOLDER( "materials" ),
                      RTTI_RESOURCE_EXTENSIONS( ".mtl" ) )

namespace
{
constexpr u32 kDiffuseTextureUnit = 0;
constexpr u32 kOpacityTextureUnit = 1;
constexpr u32 kNormalTextureUnit  = 2;
constexpr u32 kShadowMapUnit      = 3;
constexpr u32 kRoughnessUnit      = 4;
constexpr u32 kMetallicUnit       = 5;
constexpr u32 kEmissiveUnit       = 6;

// Note: The error texture would only bend or tint the result in a checker pattern
shared<Texture> FindOptionalTexture( ResourceManager& manager, const std::string& textureName, std::string_view what, std::string_view materialName, std::string_view libraryName )
{
	if( textureName.empty() )
		return nullptr;

	shared<Texture> texture = manager.FindResource<Texture>( textureName, true );
	if( texture == nullptr )
	{
		GAIA_WARN( "Material {}: {} {} of {} is not available, drawing without it", libraryName, what, textureName, materialName );
	}
	return texture;
}

void BindOptionalTexture( const Shader& shader, const shared<Texture>& texture, u32 unit, const char* useName, const char* samplerName )
{
	shader.SetInt( useName, texture != nullptr ? 1 : 0 );
	if( texture != nullptr )
	{
		texture->Bind( unit );
		shader.SetInt( samplerName, static_cast<int>( unit ) );
	}
}

// Note: Every material sets culling itself, so a two-sided one never leaves it off for the next
void SetCulling( bool bTwoSided )
{
	if( bTwoSided )
	{
		glDisable( GL_CULL_FACE );
	}
	else
	{
		glEnable( GL_CULL_FACE );
	}
}

void BindCutOut( const MaterialEntry& material, const Shader& shader, bool bAlphaTest )
{
	shader.SetInt( "u_UseTexture", material.diffuseTexture != nullptr ? 1 : 0 );
	if( material.diffuseTexture != nullptr )
	{
		material.diffuseTexture->Bind( kDiffuseTextureUnit );
		shader.SetInt( "u_Texture", kDiffuseTextureUnit );
	}

	shader.SetInt( "u_AlphaTest", bAlphaTest ? 1 : 0 );
	shader.SetInt( "u_UseOpacityTexture", material.opacityTexture != nullptr ? 1 : 0 );
	if( material.opacityTexture != nullptr )
	{
		material.opacityTexture->Bind( kOpacityTextureUnit );
		shader.SetInt( "u_OpacityTexture", kOpacityTextureUnit );
		shader.SetInt( "u_OpacityFromAlpha", material.opacityTexture->HasAlphaChannel() ? 1 : 0 );
	}
}

// Note: .mtl colors have no alpha
bool ParseColor( std::istringstream& stream, Color& outValue )
{
	return static_cast<bool>( stream >> outValue.r >> outValue.g >> outValue.b );
}

bool ParseFloat( std::istringstream& stream, float& outValue )
{
	return static_cast<bool>( stream >> outValue );
}

// Note: The bump keywords all set the normal map, empty for lines writing keeps as they are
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

// Note: The shortest text that reads back as exactly the same number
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

// Note: Values at their defaults have no line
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

// The lines of a .mtl file, those before its first material and those of each one
struct MtlLines
{
	std::vector<std::string>              header;
	std::vector<std::vector<std::string>> blocks;
};

// Note: Empty past the last one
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

// Note: A material's lines with its new values. Those of unchanged values stay word for word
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

	// Note: After the material's last line, before any blank ones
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

bool WriteText( std::string_view path, const std::string& text )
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

// Note: Options like "-s 1 1 1" come before the file name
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
} // namespace

float MaterialData::GetRoughness() const
{
	if( roughness >= 0.0f )
		return roughness;

	if( !roughnessTexture.empty() )
		return 1.0f;

	// Note: The usual match between a Blinn-Phong exponent and GGX roughness
	if( shininess > 0.0f )
		return sqrtf( 2.0f / ( shininess + 2.0f ) );

	return 0.5f;
}

float MaterialData::GetMetallic() const
{
	if( metallic >= 0.0f )
		return metallic;

	return metallicTexture.empty() ? 0.0f : 1.0f;
}

Color MaterialData::GetEmissiveColor() const
{
	if( emissiveColor.has_value() )
		return *emissiveColor;

	return emissiveTexture.empty() ? Color::V_Black : Color::V_White;
}

void MaterialEntry::BindShader( const DrawContext& context, const Shader& shader )
{
	// Note: A sampler2DShadow sharing a unit with a sampler2D fails to draw, so the shadow map gets its own
	glActiveTexture( GL_TEXTURE0 + kShadowMapUnit );
	glBindTexture( GL_TEXTURE_2D, context.shadowMap );

	shader.Use();
	shader.SetMatrix44( "u_View", context.view );
	shader.SetMatrix44( "u_Projection", context.projection );
	shader.SetInt( "u_DrawMode", static_cast<int>( context.drawMode ) );

	const u64 lightCount = Min<u64>( context.lights.size(), kMaxLights );
	shader.SetInt( "u_LightCount", static_cast<int>( lightCount ) );
	for( u64 i = 0; i < lightCount; ++i )
	{
		const LightParameters& light = context.lights[i];
		const std::string      index = "[" + std::to_string( i ) + "]";

		shader.SetInt( ( "u_LightType" + index ).c_str(), static_cast<int>( light.type ) );
		shader.SetColorRGB( ( "u_LightColor" + index ).c_str(), light.color );
		shader.SetVec3( ( "u_LightPosition" + index ).c_str(), light.position );
		shader.SetVec3( ( "u_LightDirection" + index ).c_str(), light.direction );
		shader.SetFloat( ( "u_LightRange" + index ).c_str(), light.range );
	}

	shader.SetVec3( "u_CameraPosition", context.cameraPosition );

	shader.SetInt( "u_ShadowMap", kShadowMapUnit );
	shader.SetInt( "u_ShadowLight", context.shadowLight );
	if( context.shadowLight >= 0 )
	{
		shader.SetMatrix44( "u_ShadowMatrix", context.shadowMatrix );
		shader.SetFloat( "u_ShadowDepthBias", context.shadowDepthBias );
		shader.SetFloat( "u_ShadowNormalOffset", context.shadowNormalOffset );
	}
}

void MaterialEntry::BindMaterial( const DrawContext& context ) const
{
	if( shader == nullptr )
		return;

	SetCulling( data.bTwoSided );

	shader->SetColorRGB( "u_Color", data.diffuseColor );
	BindCutOut( *this, *shader, IsAlphaTested() && context.bAlphaTest );

	BindOptionalTexture( *shader, normalTexture, kNormalTextureUnit, "u_UseNormalTexture", "u_NormalTexture" );

	shader->SetFloat( "u_Roughness", data.GetRoughness() );
	shader->SetFloat( "u_Metallic", data.GetMetallic() );
	BindOptionalTexture( *shader, roughnessTexture, kRoughnessUnit, "u_UseRoughnessTexture", "u_RoughnessTexture" );
	BindOptionalTexture( *shader, metallicTexture, kMetallicUnit, "u_UseMetallicTexture", "u_MetallicTexture" );

	shader->SetColorRGB( "u_EmissiveColor", data.GetEmissiveColor() );
	BindOptionalTexture( *shader, emissiveTexture, kEmissiveUnit, "u_UseEmissiveTexture", "u_EmissiveTexture" );
}

void MaterialEntry::BindSurfaceShader( const Shader& shader, const Matrix44& viewProjection )
{
	shader.Use();
	shader.SetMatrix44( "u_ViewProjection", viewProjection );
}

void MaterialEntry::BindSurfaceMaterial( const DrawContext& context, const Shader& shader ) const
{
	SetCulling( data.bTwoSided );
	BindCutOut( *this, shader, IsAlphaTested() && context.bAlphaTest );
}

void MaterialEntry::BindSurface( const DrawContext& context, const Matrix44& viewProjection, const Shader& shader ) const
{
	BindSurfaceShader( shader, viewProjection );
	BindSurfaceMaterial( context, shader );
	shader.SetMatrix44( "u_Model", context.model );
}
Material::Material( std::string_view path, ResourceState state )
    : Resource( path, state )
{
}

bool Material::ReadMtl( std::string_view path, std::vector<MaterialData>& outMaterials )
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
	return ParseMtl( text.str(), outMaterials, path );
}

bool Material::ParseMtl( std::string_view text, std::vector<MaterialData>& outMaterials, std::string_view path )
{
	outMaterials.clear();
	std::istringstream file{ std::string( text ) };

	// Note: Lines before the first newmtl start an unnamed material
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

shared<Material> Material::FindOrError( std::string_view libraryName, std::string_view requester )
{
	ResourceManager& manager = App::GetSession().GetResourceManager();

	if( shared<Material> library = manager.FindResource<Material>( libraryName, true ) )
		return library;

	GAIA_WARN( "{}: material {} is not available, using {}", requester, libraryName, kErrorName );

	shared<Material> errorLibrary = manager.FindResource<Material>( kErrorName, true );
	if( errorLibrary == nullptr )
	{
		GAIA_ERROR( "{}: the {} material is not available either, so nothing draws in its place", requester, kErrorName );
	}

	return errorLibrary;
}

const MaterialEntry* Material::FindErrorEntry( std::string_view requester )
{
	shared<Material>     errorLibrary = App::GetSession().GetResourceManager().FindResource<Material>( kErrorName, true );
	const MaterialEntry* errorEntry   = errorLibrary != nullptr ? errorLibrary->FindEntry( "" ) : nullptr;
	if( errorEntry == nullptr )
	{
		GAIA_ERROR( "{}: the {} material is not available, so nothing draws in its place", requester, kErrorName );
	}

	return errorEntry;
}

bool Material::MakeEntry( MaterialData data, std::string_view owner, MaterialEntry& outEntry )
{
	ResourceManager& manager = App::GetSession().GetResourceManager();

	outEntry        = MaterialEntry();
	outEntry.shader = manager.FindResource<Shader>( data.shader, true );
	if( outEntry.shader == nullptr )
	{
		GAIA_ERROR( "Material {}: shader {} of {} is not available", owner, data.shader, data.name );
		return false;
	}

	if( !data.diffuseTexture.empty() )
	{
		outEntry.diffuseTexture = Texture::FindOrError( data.diffuseTexture, "Material " + std::string( owner ) );
	}

	// Note: The error texture as a mask would only punch a checker pattern of holes
	if( !data.opacityTexture.empty() )
	{
		outEntry.opacityTexture = manager.FindResource<Texture>( data.opacityTexture, true );
		if( outEntry.opacityTexture == nullptr )
		{
			GAIA_WARN( "Material {}: opacity texture {} of {} is not available, using the alpha of its color texture", owner, data.opacityTexture, data.name );
		}
	}

	outEntry.normalTexture    = FindOptionalTexture( manager, data.normalTexture, "normal map", data.name, owner );
	outEntry.roughnessTexture = FindOptionalTexture( manager, data.roughnessTexture, "roughness texture", data.name, owner );
	outEntry.metallicTexture  = FindOptionalTexture( manager, data.metallicTexture, "metallic texture", data.name, owner );
	outEntry.emissiveTexture  = FindOptionalTexture( manager, data.emissiveTexture, "emissive texture", data.name, owner );

	outEntry.data = std::move( data );
	return true;
}

bool Material::LoadInternal()
{
	std::vector<MaterialData> materials;
	if( !ReadMtl( GetPath(), materials ) )
		return false;

	for( MaterialData& data : materials )
	{
		MaterialEntry entry;
		if( !MakeEntry( std::move( data ), GetName(), entry ) )
		{
			m_Entries.clear();
			return false;
		}
		m_Entries.push_back( std::move( entry ) );
	}

	return true;
}

bool Material::UnloadInternal()
{
	m_Entries.clear();
	return true;
}

const MaterialEntry* Material::FindEntry( std::string_view materialName ) const
{
	if( GetEntries().empty() )
		return nullptr;

	if( materialName.empty() )
		return &GetEntries().front();

	for( const MaterialEntry& entry : GetEntries() )
	{
		if( entry.data.name == materialName )
			return &entry;
	}

	return nullptr;
}

std::string Material::Editor_ToMtl( const std::vector<MaterialData>& materials )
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

bool Material::Editor_WriteMtl( std::string_view path, const std::vector<MaterialData>& materials )
{
	MtlLines                  fileLines;
	std::vector<MaterialData> before;
	if( std::filesystem::exists( std::string( path ) ) )
	{
		if( !ReadMtl( path, before ) )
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
	const std::string addedText = Editor_ToMtl( added );
	text += ( text.empty() || addedText.empty() || text.ends_with( "\n\n" ) ? "" : "\n" ) + addedText;

	return WriteText( path, text );
}

bool Material::Editor_UpdateEntry( const MaterialData& data )
{
	for( MaterialEntry& entry : m_Entries )
	{
		if( entry.data.name != data.name )
			continue;

		// Note: Replaced in place, so pointers to it stay valid
		MaterialEntry updated;
		if( !MakeEntry( data, GetName(), updated ) )
			return false;

		entry = std::move( updated );
		return true;
	}
	return false;
}

bool Material::Editor_SaveEntries() const
{
	std::vector<MaterialData> materials;
	for( const MaterialEntry& entry : GetEntries() )
	{
		materials.push_back( entry.data );
	}
	return Editor_WriteMtl( GetPath(), materials );
}
