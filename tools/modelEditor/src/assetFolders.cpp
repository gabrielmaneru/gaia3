#include "assetFolders.h"

#include <app/app.h>
#include <app/editor/inspector.h>
#include <core/gfx/material.h>
#include <core/gfx/shader.h>
#include <core/gfx/texture.h>
#include <core/model/formats/mtlFile.h>
#include <core/model/modelSource.h>
#include <core/system/resourceManager.h>
#include <core/utils/containers.h>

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

// Note: A file that the editor can't find either is missing everywhere, so the chosen folder isn't the reason
template <typename TResource>
void AddIfMissing( ResourceManager& manager, const std::string& name, std::string_view folder, std::vector<MissingFile>& outMissing )
{
	if( name.empty() || !manager.Editor_FindFile<TResource>( name, folder ).empty() || !manager.Editor_FindFile<TResource>( name, manager.GetCommonPath() ).empty() )
		return;

	const shared<TResource> resource = manager.FindResource<TResource>( name );
	if( resource == nullptr )
		return;

	const std::string file = std::filesystem::path( resource->GetPath() ).filename().string();
	if( std::none_of( outMissing.begin(), outMissing.end(), [&file]( const MissingFile& other ) { return other.name == file; } ) )
	{
		outMissing.push_back( MissingFile{ file, manager.Editor_FindFolder( resource->GetPath() ) } );
	}
}
} // namespace

std::string GetName( std::string_view folder )
{
	// Note: Skips the assets folder and the shared ones like labs/_common, to get to the name of the project
	std::filesystem::path path = std::filesystem::path( folder ).lexically_normal();
	while( path.has_relative_path() && ( path.filename().empty() || path.filename() == "assets" || path.filename().string().starts_with( "_" ) ) )
	{
		path = path.parent_path();
	}
	return path.filename().empty() ? std::string( folder ) : path.filename().string();
}

std::vector<MissingFile> FindMissingFiles( ResourceManager& manager, const ModelSource& source, bool bObj, std::string_view folder )
{
	std::vector<MissingFile> missing;

	std::vector<std::string> slots;
	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		const std::vector<std::string> meshSlots = mesh.geometry.GetMaterialSlots();
		slots.insert( slots.end(), meshSlots.begin(), meshSlots.end() );
	}
	SortUnique( slots );

	std::vector<MaterialData> used;
	for( const std::string& slot : slots )
	{
		const MaterialData* material = bObj ? nullptr : source.FindMaterial( slot );
		if( material != nullptr )
		{
			used.push_back( *material );
		}
	}

	for( const std::string& libraryFile : source.materialLibraries )
	{
		const shared<Material>    library = manager.FindResource<Material>( std::filesystem::path( libraryFile ).stem().string() );
		std::vector<MaterialData> materials;
		if( library == nullptr || !MtlFile::Read( library->GetPath(), materials ) )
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
			AddIfMissing<Material>( manager, std::filesystem::path( libraryFile ).stem().string(), folder, missing );
		}
	}

	for( const MaterialData& material : used )
	{
		for( const std::string& texture : { material.diffuseTexture, material.opacityTexture, material.normalTexture, material.roughnessTexture, material.metallicTexture, material.emissiveTexture } )
		{
			AddIfMissing<Texture>( manager, texture, folder, missing );
		}
		AddIfMissing<Shader>( manager, material.shader, folder, missing );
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
