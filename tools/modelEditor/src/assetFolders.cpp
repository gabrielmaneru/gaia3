#include "assetFolders.h"

#include <core/app.h>
#include <editor/inspector.h>
#include <gfx/material.h>
#include <gfx/model/modelAsset.h>
#include <gfx/shader.h>
#include <gfx/texture.h>
#include <system/resourceManager.h>

#include <imgui.h>

#include <algorithm>
#include <filesystem>

namespace AssetFolders
{
namespace
{
const MaterialData* FindMaterial( const std::vector<MaterialData>& materials, std::string_view name )
{
	const auto material = std::find_if( materials.begin(), materials.end(), [name]( const MaterialData& data ) { return data.name == name; } );
	return material != materials.end() ? &*material : nullptr;
}
} // namespace

std::string GetName( std::string_view folder )
{
	// Note: Past the assets folder itself and shared ones like labs/_common
	std::filesystem::path path = std::filesystem::path( folder ).lexically_normal();
	while( path.has_relative_path() && ( path.filename().empty() || path.filename() == "assets" || path.filename().string().starts_with( "_" ) ) )
	{
		path = path.parent_path();
	}
	return path.filename().empty() ? std::string( folder ) : path.filename().string();
}

std::vector<MissingFile> FindMissingFiles( ResourceManager& manager, const ModelAsset& asset, bool bObj, std::string_view folder )
{
	std::vector<MissingFile> missing;

	// Note: What the editor can't find either is missing everywhere, so it isn't because of the folder
	const auto check = [&]<typename TResource>( const std::string& name ) {
		if( name.empty() || !manager.FindFile<TResource>( name, folder ).empty() || !manager.FindFile<TResource>( name, manager.GetCommonPath() ).empty() )
			return;

		const shared<TResource> resource = manager.FindResource<TResource>( name );
		if( resource == nullptr )
			return;

		const std::string file = std::filesystem::path( resource->GetPath() ).filename().string();
		if( std::none_of( missing.begin(), missing.end(), [&file]( const MissingFile& other ) { return other.name == file; } ) )
		{
			missing.push_back( MissingFile{ file, manager.FindFolder( resource->GetPath() ) } );
		}
	};

	std::vector<std::string> slots;
	for( const ModelAsset::Mesh& mesh : asset.meshes )
	{
		const std::vector<std::string> meshSlots = mesh.geometry.GetMaterialSlots();
		slots.insert( slots.end(), meshSlots.begin(), meshSlots.end() );
	}
	std::sort( slots.begin(), slots.end() );
	slots.erase( std::unique( slots.begin(), slots.end() ), slots.end() );

	std::vector<MaterialData> used;
	for( const std::string& slot : slots )
	{
		const MaterialData* material = bObj ? nullptr : asset.FindMaterial( slot );
		if( material != nullptr )
		{
			used.push_back( *material );
		}
	}

	for( const std::string& libraryFile : asset.materialLibraries )
	{
		const shared<Material>    library = manager.FindResource<Material>( std::filesystem::path( libraryFile ).stem().string() );
		std::vector<MaterialData> materials;
		if( library == nullptr || !Material::ReadMtl( library->GetPath(), materials ) )
			continue;

		bool bUsed = false;
		for( const std::string& slot : slots )
		{
			const MaterialData* material = FindMaterial( materials, slot );
			if( material != nullptr && FindMaterial( used, slot ) == nullptr )
			{
				used.push_back( *material );
				bUsed = true;
			}
		}
		if( bUsed && bObj )
		{
			check.template operator()<Material>( std::filesystem::path( libraryFile ).stem().string() );
		}
	}

	for( const MaterialData& material : used )
	{
		for( const std::string& texture : { material.diffuseTexture, material.opacityTexture, material.normalTexture, material.roughnessTexture, material.metallicTexture, material.emissiveTexture } )
		{
			check.template operator()<Texture>( texture );
		}
		check.template operator()<Shader>( material.shader );
	}
	return missing;
}

bool DrawPicker( std::string& folder )
{
	bool bChanged = false;
	Inspector::PropertyLabel( "Folder" );
	if( ImGui::BeginCombo( "##Folder", GetName( folder ).c_str() ) )
	{
		const std::vector<std::string>& folders = App::GetSession().GetResourceManager().GetFolders();
		for( auto other = folders.rbegin(); other != folders.rend(); ++other )
		{
			ImGui::PushID( other->c_str() );
			if( ImGui::Selectable( GetName( *other ).c_str(), *other == folder ) && *other != folder )
			{
				folder   = *other;
				bChanged = true;
			}
			ImGui::SetItemTooltip( "%s", other->c_str() );
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	ImGui::SetItemTooltip( "The assets folder it is written to, %s", folder.c_str() );
	return bChanged;
}
} // namespace AssetFolders
