#include "materialPanel.h"

#include "assetFolders.h"
#include "editableModel.h"
#include "modelOperations.h"
#include "panelWidgets.h"

#include <app/app.h>
#include <app/editor/editorShell.h>
#include <app/editor/inspector.h>
#include <core/gfx/material.h>
#include <core/gfx/shader.h>
#include <core/gfx/texture.h>
#include <core/model/formats/mtlFile.h>
#include <core/system/log.h>
#include <core/system/resourceManager.h>
#include <core/utils/color.h>
#include <core/utils/containers.h>

#include <imgui.h>

#include <filesystem>
#include <optional>

using namespace PanelWidgets;

namespace
{
constexpr const char* kEditPopup = "Edit Material";
constexpr const char* kNewPopup  = "New Material";

void DrawTexturePicker( const char* label, std::string& textureName, const char* tooltip )
{
	Inspector::PropertyLabel( label );
	if( ImGui::BeginCombo( Inspector::HiddenLabel( label ).c_str(), textureName.empty() ? "(none)" : textureName.c_str(), ImGuiComboFlags_HeightLarge ) )
	{
		if( ImGui::Selectable( "(none)", textureName.empty() ) )
		{
			textureName.clear();
		}
		for( const std::string& name : App::GetSession().GetResourceManager().GetResourceNames<Texture>() )
		{
			if( ImGui::Selectable( name.c_str(), name == textureName ) )
			{
				textureName = name;
			}
		}
		ImGui::EndCombo();
	}
	ShowTooltip( tooltip );
}

void DrawShaderPicker( std::string& shader )
{
	Inspector::PropertyLabel( "Shader" );
	if( ImGui::BeginCombo( "##Shader", shader.c_str() ) )
	{
		for( const std::string& name : App::GetSession().GetResourceManager().GetResourceNames<Shader>() )
		{
			if( ImGui::Selectable( name.c_str(), name == shader ) )
			{
				shader = name;
			}
		}
		ImGui::EndCombo();
	}
	ShowTooltip( "The shader the material draws with" );
}

// Note: The value goes from 0 to 1, or is negative while the checkbox is off. When it is checked, it starts at startValue
void DrawOptionalSlider( const char* label, float& value, float startValue, const char* tooltip )
{
	bool bOn = value >= 0.0f;
	Inspector::PropertyLabel( label );
	if( ImGui::Checkbox( ( Inspector::HiddenLabel( label ) + "On" ).c_str(), &bOn ) )
	{
		value = bOn ? startValue : -1.0f;
	}
	ShowTooltip( tooltip );
	if( bOn )
	{
		ImGui::SameLine();
		ImGui::SliderFloat( Inspector::HiddenLabel( label ).c_str(), &value, 0.0f, 1.0f, "%.2f" );
	}
}

void DrawColorFields( MaterialData& material )
{
	ImGui::SeparatorText( "Color" );
	Inspector::PropertyLabel( "Color" );
	ImGui::ColorEdit3( "##Color", &material.diffuseColor.r );
	ShowTooltip( "The surface's color, multiplied by the color texture when there is one" );
	DrawTexturePicker( "Color texture", material.diffuseTexture, "The surface's color, its alpha the cut-out when there is no mask" );
	DrawTexturePicker( "Cut-out mask", material.opacityTexture, "Pixels the mask marks as see-through aren't drawn, like the gaps between leaves. Its alpha, or its red channel for a gray mask" );
	DrawTexturePicker( "Normal map", material.normalTexture, "Bends the surface's lighting with a tangent-space normal map" );
}

void DrawEmissiveFields( MaterialData& material )
{
	ImGui::SeparatorText( "Emissive" );
	bool bEmissiveColor = material.emissiveColor.has_value();
	Inspector::PropertyLabel( "Emissive color" );
	if( ImGui::Checkbox( "##EmissiveColorOn", &bEmissiveColor ) )
	{
		material.emissiveColor = bEmissiveColor ? std::optional<Color>( material.GetEmissiveColor() ) : std::nullopt;
	}
	ShowTooltip( "Without it the emissive texture glows as painted, and nothing glows without a texture" );
	if( material.emissiveColor.has_value() )
	{
		ImGui::SameLine();
		ImGui::ColorEdit3( "##EmissiveColor", &material.emissiveColor->r, ImGuiColorEditFlags_HDR | ImGuiColorEditFlags_Float );
		ShowTooltip( "Light the surface gives off whatever lights the scene has, above 1 for a stronger glow. It multiplies the emissive texture" );
	}
	DrawTexturePicker( "Emissive texture", material.emissiveTexture, "Where the surface glows and in which color, black gives off nothing" );
}

void DrawSurfaceFields( MaterialData& material, bool bModelMaterial )
{
	ImGui::SeparatorText( "Surface" );

	// Note: The materials of an FBX file are Phong and can't store these values
	ImGui::BeginDisabled( bModelMaterial );
	DrawOptionalSlider( "Roughness", material.roughness, material.GetRoughness(), "PBR roughness from 0, a mirror, to 1, chalk. Without it the shininess sets it" );
	DrawTexturePicker( "Roughness texture", material.roughnessTexture, "Roughness per pixel, from the texture's red channel, multiplied by the value above" );
	DrawOptionalSlider( "Metallic", material.metallic, material.GetMetallic(), "PBR metallic, 0 for everything but bare metal, 1 for metal" );
	DrawTexturePicker( "Metallic texture", material.metallicTexture, "Metallic per pixel, from the texture's red channel, multiplied by the value above" );
	ImGui::EndDisabled();

	Inspector::PropertyLabel( "Shininess" );
	ImGui::DragFloat( "##Shininess", &material.shininess, 1.0f, 0.0f, 1000.0f, "%.1f" );
	ShowTooltip( "The classic shininess exponent, only used for roughness when there is no roughness value or texture" );

	ImGui::BeginDisabled( bModelMaterial );
	Inspector::PropertyLabel( "Two-sided" );
	ImGui::Checkbox( "##TwoSided", &material.bTwoSided );
	ShowTooltip( "Draws both sides of each face, for single sheets like leaves" );
	DrawShaderPicker( material.shader );
	ImGui::EndDisabled();

	if( bModelMaterial )
	{
		ShowWrappedNote( "An FBX material has no place for roughness, metallic, two-sided or the shader, they come from its shininess and the engine's defaults" );
	}
}
} // namespace

const char* MaterialPanel::GetSlotLabel( const std::string& slot )
{
	return slot.empty() ? "(no material)" : slot.c_str();
}

std::vector<std::string> MaterialPanel::GetChoices() const
{
	const ModelDrawData&     data    = m_Model.GetDrawData();
	std::vector<std::string> choices = { "" };
	for( const MaterialData& material : data.materials )
	{
		if( !Contains( choices, material.name ) )
		{
			choices.push_back( material.name );
		}
	}

	ResourceManager& manager = App::GetSession().GetResourceManager();
	for( const std::string& libraryFile : data.materialLibraries )
	{
		const shared<Material> library = manager.FindResource<Material>( std::filesystem::path( libraryFile ).stem().string(), true );
		if( library == nullptr )
			continue;

		for( const MaterialEntry& entry : library->GetEntries() )
		{
			if( !Contains( choices, entry.data.name ) )
			{
				choices.push_back( entry.data.name );
			}
		}
	}
	return choices;
}

void MaterialPanel::RequestEdit( const std::string& materialName )
{
	// Note: Looks in the model's own materials first, like the drawing does
	if( const MaterialData* material = m_Model.GetSource().FindMaterial( materialName ) )
	{
		m_Edited                = *material;
		m_bEditingModelMaterial = true;
		m_EditedLibrary.clear();
		m_bEditRequested = true;
		return;
	}

	ResourceManager& manager = App::GetSession().GetResourceManager();
	for( const std::string& libraryFile : m_Model.GetDrawData().materialLibraries )
	{
		const std::string      libraryName = std::filesystem::path( libraryFile ).stem().string();
		const shared<Material> library     = manager.FindResource<Material>( libraryName, true );
		const MaterialEntry*   entry       = library != nullptr && !materialName.empty() ? library->FindEntry( materialName ) : nullptr;
		if( entry == nullptr )
			continue;

		m_Edited                = entry->data;
		m_bEditingModelMaterial = false;
		m_EditedLibrary         = libraryName;
		m_bEditRequested        = true;
		return;
	}

	GAIA_WARN( "Model Editor: {} is the engine's material or isn't in the model's libraries, it can't be edited here, make a new one instead", GetSlotLabel( materialName ) );
}

void MaterialPanel::DrawEditPopup( float displayScale )
{
	if( m_bEditRequested )
	{
		m_bEditRequested = false;
		ImGui::OpenPopup( kEditPopup );
	}

	if( !ImGui::BeginPopupModal( kEditPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return;

	DrawSource();
	ImGui::Separator();

	constexpr float kFieldWidth = 320.0f;
	ImGui::PushItemWidth( kFieldWidth * displayScale );
	DrawColorFields( m_Edited );
	DrawEmissiveFields( m_Edited );
	DrawSurfaceFields( m_Edited, m_bEditingModelMaterial );
	ImGui::PopItemWidth();

	ImGui::Separator();
	if( ImGui::Button( "Apply" ) )
	{
		ApplyEdit();
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if( ImGui::Button( "Cancel" ) )
	{
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void MaterialPanel::DrawSource() const
{
	ImGui::Text( "Material %s", m_Edited.name.c_str() );
	if( m_bEditingModelMaterial )
	{
		ShowWrappedNote( "Stored in the model. Apply makes it an undo step, saved with the model" );
		return;
	}

	ShowWrappedNote( "In a .mtl library. Apply writes it to its file, every model using it changes" );
	ResourceManager&       manager = App::GetSession().GetResourceManager();
	const shared<Material> library = manager.FindResource<Material>( m_EditedLibrary );
	const std::string      path( library != nullptr ? library->GetPath() : "" );
	ImGui::Text( "%s.mtl in %s", m_EditedLibrary.c_str(), AssetFolders::GetName( manager.Editor_FindFolder( path ) ).c_str() );
	ShowTooltip( path );
}

bool MaterialPanel::ApplyEdit()
{
	if( m_bEditingModelMaterial )
		return ApplyEditToModel();

	// Note: Changes the loaded library, so every model that uses it is drawn with the change
	ResourceManager&       manager = App::GetSession().GetResourceManager();
	const shared<Material> library = manager.FindResource<Material>( m_EditedLibrary, true );

	MaterialEntry                 updated( m_Edited );
	std::vector<ResourceRefBase*> references;
	updated.GetReferences( references );
	manager.Resolve( references );
	if( library == nullptr || !library->Editor_UpdateEntry( std::move( updated ) ) )
	{
		GAIA_ERROR( "Model Editor: material {} of {} couldn't be changed", m_Edited.name, m_EditedLibrary );
		return false;
	}
	if( !library->Editor_SaveEntries() )
		return false;

	GAIA_INFO( "Model Editor: saved material {} to {}", m_Edited.name, library->GetPath() );
	return true;
}

bool MaterialPanel::ApplyEditToModel()
{
	return m_Model.Apply( "Edit Material", [this]( ModelSource& source ) {
		for( MaterialData& material : source.materials )
		{
			if( material.name == m_Edited.name )
			{
				material = m_Edited;
				return true;
			}
		}
		return false;
	} );
}

void MaterialPanel::RequestNew( int bone, int subMeshIndex )
{
	m_NewBone       = bone;
	m_NewSubMesh    = subMeshIndex;
	m_NewName[0]    = '\0';
	m_bNewRequested = true;
}

bool MaterialPanel::DrawNewPopup()
{
	if( m_bNewRequested )
	{
		m_bNewRequested = false;
		ImGui::OpenPopup( kNewPopup );
	}

	if( !ImGui::BeginPopupModal( kNewPopup, nullptr, ImGuiWindowFlags_AlwaysAutoResize ) )
		return false;

	ImGui::TextDisabled( "Saved as <name>.mtl next to the model in %s, or in its materials", AssetFolders::GetName( m_Model.GetFolder() ).c_str() );
	const bool bMade = EditorShell::DrawNamePrompt( "Create", m_NewName, sizeof( m_NewName ) ) && Create();
	ImGui::EndPopup();
	if( bMade )
	{
		RequestEdit( m_NewName );
	}
	return bMade;
}

bool MaterialPanel::CanCreate( const std::string& name ) const
{
	// Note: A name in a .mtl file ends at the first space. A repeated name isn't valid either, as only one of the two would be found
	const bool bValid = !name.empty() && name.find_first_of( " \t" ) == std::string::npos;
	return bValid && !m_Model.GetFolder().empty() && !Contains( GetChoices(), name ) && App::GetSession().GetResourceManager().FindResource<Material>( name ) == nullptr;
}

bool MaterialPanel::Create()
{
	const std::string name = m_NewName;
	if( !CanCreate( name ) )
	{
		GAIA_ERROR( "Model Editor: can't make a material called {}, the name is taken, has spaces, or there is no assets folder", name );
		return false;
	}

	const ResourceManager&      manager = App::GetSession().GetResourceManager();
	const std::filesystem::path path    = manager.Editor_GetSavePath<Material>( name + ".mtl", m_Model.GetFolder(), m_Model.GetPath() );
	std::error_code             error;
	std::filesystem::create_directories( path.parent_path(), error );
	if( std::filesystem::exists( path ) )
	{
		GAIA_ERROR( "Model Editor: {} is already there", path.string() );
		return false;
	}

	MaterialData material;
	material.name = name;
	if( !MtlFile::Write( path.string(), { material } ) || App::GetSession().GetResourceManager().Editor_AddFile( path.string() ).empty() )
		return false;

	const std::string libraryFile = name + ".mtl";
	const int         meshIndex   = m_Model.GetBoneMesh( m_NewBone );
	const bool        bApplied    = m_Model.Apply( "New Material", [&]( ModelSource& source ) {
		if( !Contains( source.materialLibraries, libraryFile ) )
		{
			source.materialLibraries.push_back( libraryFile );
		}
		if( meshIndex >= 0 && m_NewSubMesh >= 0 )
		{
			ModelOperations::SetMaterialSlot( source.meshes[meshIndex].geometry, static_cast<u64>( m_NewSubMesh ), name );
		}
		return true;
	} );
	if( bApplied )
	{
		GAIA_INFO( "Model Editor: made material {} in {}", name, path.string() );
	}
	return bApplied;
}
