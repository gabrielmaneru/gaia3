#include "material.h"

#include <core/gfx/shader.h>
#include <core/gfx/texture.h>
#include <core/math/mathHelpers.h>
#include <core/model/formats/mtlFile.h>
#include <core/system/log.h>

#include <glad/glad.h>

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

void CheckOptionalTexture( const ResourceRef<Texture>& texture, std::string_view what, std::string_view materialName, std::string_view owner )
{
	if( !texture.GetName().empty() && texture.GetPointer() == nullptr )
	{
		GAIA_WARN( "Material {}: {} {} of {} is not available, drawing without it", owner, what, texture.GetName(), materialName );
	}
}

void BindOptionalTexture( const Shader& shader, const ResourceRef<Texture>& reference, u32 unit, const char* useName, const char* samplerName )
{
	const Texture* texture = reference.GetPointer();
	shader.SetInt( useName, texture != nullptr ? 1 : 0 );
	if( texture != nullptr )
	{
		texture->Bind( unit );
		shader.SetInt( samplerName, static_cast<int>( unit ) );
	}
}

// Note: Every material sets culling, so a two-sided one doesn't leave it off for the next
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
	BindOptionalTexture( shader, material.diffuseTexture, kDiffuseTextureUnit, "u_UseTexture", "u_Texture" );

	shader.SetInt( "u_AlphaTest", bAlphaTest ? 1 : 0 );
	BindOptionalTexture( shader, material.opacityTexture, kOpacityTextureUnit, "u_UseOpacityTexture", "u_OpacityTexture" );
	if( const Texture* opacityTexture = material.opacityTexture.GetPointer() )
	{
		shader.SetInt( "u_OpacityFromAlpha", opacityTexture->HasAlphaChannel() ? 1 : 0 );
	}
}
} // namespace

MaterialEntry::MaterialEntry( MaterialData materialData )
    : data( std::move( materialData ) ), shader( data.shader ), diffuseTexture( data.diffuseTexture, Texture::kErrorName ), opacityTexture( data.opacityTexture ), normalTexture( data.normalTexture ), roughnessTexture( data.roughnessTexture ), metallicTexture( data.metallicTexture ), emissiveTexture( data.emissiveTexture )
{
	// Note: Only the color texture falls back to the error one. As a mask it would make holes, and in the others it would only change the
	// lighting in a checker pattern
}

void MaterialEntry::GetReferences( std::vector<ResourceRefBase*>& outReferences )
{
	outReferences.insert( outReferences.end(), { &shader, &diffuseTexture, &opacityTexture, &normalTexture, &roughnessTexture, &metallicTexture, &emissiveTexture } );
}

bool MaterialEntry::CheckReferences( std::string_view owner ) const
{
	if( shader.GetPointer() == nullptr )
	{
		GAIA_ERROR( "Material {}: shader {} of {} is not available", owner, data.shader, data.name );
		return false;
	}

	const bool bMissingDiffuse = !data.diffuseTexture.empty() && diffuseTexture.GetPointer() == nullptr;
	if( bMissingDiffuse || diffuseTexture.UsesFallback() )
	{
		GAIA_WARN( "Material {}: texture {} is not available, using {}", owner, data.diffuseTexture, Texture::kErrorName );
	}
	if( bMissingDiffuse )
	{
		GAIA_ERROR( "Material {}: the {} texture is not available either, using the color alone", owner, Texture::kErrorName );
	}

	if( !data.opacityTexture.empty() && opacityTexture.GetPointer() == nullptr )
	{
		GAIA_WARN( "Material {}: opacity texture {} of {} is not available, using the alpha of its color texture", owner, data.opacityTexture, data.name );
	}

	CheckOptionalTexture( normalTexture, "normal map", data.name, owner );
	CheckOptionalTexture( roughnessTexture, "roughness texture", data.name, owner );
	CheckOptionalTexture( metallicTexture, "metallic texture", data.name, owner );
	CheckOptionalTexture( emissiveTexture, "emissive texture", data.name, owner );
	return true;
}

void MaterialEntry::BindShader( const DrawContext& context, const Shader& shader )
{
	// Note: The shadow map needs its own unit, as a sampler2DShadow can't share one with a sampler2D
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
	const Shader* program = shader.GetPointer();
	if( program == nullptr )
		return;

	SetCulling( data.bTwoSided );

	program->SetColorRGB( "u_Color", data.diffuseColor );
	BindCutOut( *this, *program, IsAlphaTested() && context.bAlphaTest );

	BindOptionalTexture( *program, normalTexture, kNormalTextureUnit, "u_UseNormalTexture", "u_NormalTexture" );

	program->SetFloat( "u_Roughness", data.GetRoughness() );
	program->SetFloat( "u_Metallic", data.GetMetallic() );
	BindOptionalTexture( *program, roughnessTexture, kRoughnessUnit, "u_UseRoughnessTexture", "u_RoughnessTexture" );
	BindOptionalTexture( *program, metallicTexture, kMetallicUnit, "u_UseMetallicTexture", "u_MetallicTexture" );

	program->SetColorRGB( "u_EmissiveColor", data.GetEmissiveColor() );
	BindOptionalTexture( *program, emissiveTexture, kEmissiveUnit, "u_UseEmissiveTexture", "u_EmissiveTexture" );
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

bool Material::LoadInternal()
{
	std::vector<MaterialData> materials;
	if( !MtlFile::Read( GetPath(), materials ) )
		return false;

	for( MaterialData& data : materials )
	{
		m_Entries.emplace_back( std::move( data ) );
	}
	return true;
}

bool Material::UnloadInternal()
{
	m_Entries.clear();
	return true;
}

void Material::GetReferences( std::vector<ResourceRefBase*>& outReferences )
{
	for( MaterialEntry& entry : m_Entries )
	{
		entry.GetReferences( outReferences );
	}
}

bool Material::LinkInternal()
{
	for( const MaterialEntry& entry : GetEntries() )
	{
		if( !entry.CheckReferences( GetName() ) )
			return false;
	}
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

bool Material::Editor_UpdateEntry( MaterialEntry updated )
{
	for( MaterialEntry& entry : m_Entries )
	{
		if( entry.data.name != updated.data.name )
			continue;

		if( !updated.CheckReferences( GetName() ) )
			return false;

		// Note: Replaced in the same place, so pointers to it are still valid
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
	return MtlFile::Write( GetPath(), materials );
}
