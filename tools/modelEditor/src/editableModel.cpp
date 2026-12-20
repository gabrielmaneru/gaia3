#include "editableModel.h"

#include "bodyOperations.h"
#include "gmodelFile.h"

#include <core/app.h>
#include <core/log.h>
#include <core/text.h>
#include <gfx/material.h>
#include <gfx/model.h>
#include <gfx/model/utils/fbxFile.h>
#include <gfx/model/utils/objFile.h>
#include <physics/colliderAsset.h>

#include <filesystem>

namespace
{
std::string GetLowerExtension( std::string_view path )
{
	return ToLower( std::filesystem::path( path ).extension().string() );
}

// Note: FBX can't point at .mtl libraries, so the library materials the meshes use are copied into the asset
void AddLibraryMaterials( ModelAsset& asset )
{
	ResourceManager& manager = App::GetSession().GetResourceManager();
	for( const ModelAsset::Mesh& mesh : asset.meshes )
	{
		for( const std::string& slot : mesh.geometry.GetMaterialSlots() )
		{
			for( u64 i = 0; i < asset.materialLibraries.size() && !slot.empty() && asset.FindMaterial( slot ) == nullptr; ++i )
			{
				const shared<Material> library = manager.FindResource<Material>( std::filesystem::path( asset.materialLibraries[i] ).stem().string(), true );
				if( const MaterialEntry* entry = library != nullptr ? library->FindEntry( slot ) : nullptr )
				{
					asset.materials.push_back( entry->data );
				}
			}
		}
	}
}

// Note: Exported again they can be in another order, and their bodies follow them
void WarnAboutMissingBones( EditableModelAsset& asset )
{
	for( const std::string& label : BodyOperations::FindBones( asset.collider, asset ) )
	{
		GAIA_WARN( "Model Editor: the model has no bone {}, so the body of the collider that moved it has none", label );
	}
}
} // namespace

void EditableModel::WarnAboutObjLosses() const
{
	// Note: OBJ keeps polygons and material names only
	u64 bonesWithoutMesh = 0;
	for( u32 bone = 0; bone < m_Asset.GetBoneCount(); ++bone )
	{
		bonesWithoutMesh += GetBoneMesh( static_cast<int>( bone ) ) < 0 ? 1 : 0;
	}

	const bool bHasSkinOrAnimation = !m_Asset.animationLib.IsEmpty() || m_Asset.HasSkins();
	if( bonesWithoutMesh > 0 || bHasSkinOrAnimation || !m_Asset.materials.empty() )
	{
		GAIA_WARN( "Model Editor: OBJ can't keep {} bones without a mesh, the hierarchy{}{}, they are left out of the saved file", bonesWithoutMesh, bHasSkinOrAnimation ? ", skins and animation" : "", !m_Asset.materials.empty() ? ", and the materials stored in the model, which only keep their names" : "" );
	}
}

EditableModel::~EditableModel()
{
	ReleaseGpuModel();
}

bool EditableModel::Import( std::string_view pathView )
{
	// Note: A copy, the path may be this model's own and is replaced below
	const std::string path( pathView );

	const std::string extension = GetLowerExtension( path );
	ModelAsset        asset;
	if( extension == ".obj" )
	{
		if( !ObjFile::Import( path, asset ) )
			return false;
	}
	else if( extension == ".fbx" )
	{
		if( !FbxFile::Import( path, asset ) )
			return false;
	}
	else
	{
		GAIA_ERROR( "Model Editor: can't import {}, only .obj and .fbx files are supported", path );
		return false;
	}

	// Note: The one beside it, as another folder can have a different model with the same name
	EditableModelAsset     model( std::move( asset ) );
	const ResourceManager& manager  = App::GetSession().GetResourceManager();
	const std::string      collider = manager.Editor_FindFile<ColliderAsset>( std::filesystem::path( path ).stem().string(), manager.Editor_FindFolder( path ) );
	if( !collider.empty() && !ColliderAsset::ReadFile( collider, model.collider ) )
	{
		GAIA_WARN( "Model Editor: {} isn't a valid collider, so the model comes without one", collider );
	}
	WarnAboutMissingBones( model );

	Replace( std::move( model ), path );
	m_SourcePath.clear();
	m_ExportPath = path;
	return Rebuild();
}

std::string EditableModel::GetFolder() const
{
	const ResourceManager& manager = App::GetSession().GetResourceManager();
	const std::string      folder  = manager.Editor_FindFolder( m_SourcePath.empty() ? m_ExportPath : m_SourcePath );
	return folder.empty() ? manager.GetAppPath() : folder;
}

bool EditableModel::Load( std::string_view pathView )
{
	const std::string  path( pathView );
	EditableModelAsset asset;
	if( !GModelFile::Load( path, asset ) )
		return false;

	WarnAboutMissingBones( asset );

	Replace( std::move( asset ), path );
	m_SourcePath = path;
	m_ExportPath.clear();
	return Rebuild();
}

void EditableModel::Replace( EditableModelAsset asset, const std::string& path )
{
	ReleaseGpuModel();
	m_bLiveEditing = false;
	m_Asset        = std::move( asset );
	m_Name         = std::filesystem::path( path ).stem().string();
	m_UndoSteps.clear();
	m_RedoSteps.clear();
	m_bModified = false;
}

void EditableModel::Clear()
{
	ReleaseGpuModel();
	m_bLiveEditing = false;
	m_Asset        = EditableModelAsset();
	m_DrawData     = ModelData();
	m_Lookups      = ModelAsset::Lookups();
	m_EdgeCount    = 0;
	++m_Revision;
	m_Name.clear();
	m_SourcePath.clear();
	m_ExportPath.clear();
	m_UndoSteps.clear();
	m_RedoSteps.clear();
	m_bModified = false;
}

bool EditableModel::Save()
{
	if( m_SourcePath.empty() )
	{
		GAIA_ERROR( "Model Editor: the model has no .gmodel yet, use Save As" );
		return false;
	}

	return SaveAs( m_SourcePath );
}

bool EditableModel::SaveAs( std::string_view path )
{
	EndLiveEdit();

	std::filesystem::path filePath( path );
	if( !filePath.has_extension() )
	{
		filePath.replace_extension( ".gmodel" );
	}
	if( GetLowerExtension( filePath.string() ) != ".gmodel" )
	{
		GAIA_ERROR( "Model Editor: {} isn't a .gmodel, use Export for .obj and .fbx", filePath.string() );
		return false;
	}
	if( !GModelFile::Save( filePath.string(), m_Asset ) )
		return false;

	// Note: The GPU model keeps the old name, it is only a copy to draw
	m_SourcePath = filePath.string();
	m_Name       = filePath.stem().string();
	m_bModified  = false;
	GAIA_INFO( "Model Editor: saved {}", m_SourcePath );
	return true;
}

bool EditableModel::Export( std::string_view path )
{
	EndLiveEdit();

	std::filesystem::path filePath( path );
	if( !filePath.has_extension() )
	{
		filePath.replace_extension( ".fbx" );
	}

	const std::string extension = GetLowerExtension( filePath.string() );
	if( extension != ".fbx" && extension != ".obj" )
	{
		GAIA_ERROR( "Model Editor: can't export {}, only .obj and .fbx files are supported", filePath.string() );
		return false;
	}
	if( extension == ".fbx" )
	{
		ModelAsset withLibraries = m_Asset;
		AddLibraryMaterials( withLibraries );
		if( !FbxFile::Export( filePath.string(), withLibraries ) )
			return false;
	}
	else
	{
		WarnAboutObjLosses();
		if( !ObjFile::Export( filePath.string(), m_Asset ) )
			return false;
	}

	m_ExportPath = filePath.string();
	GAIA_INFO( "Model Editor: exported {}", m_ExportPath );
	return true;
}

bool EditableModel::Apply( std::string_view label, const std::function<bool( EditableModelAsset& )>& edit )
{
	EndLiveEdit();

	EditableModelAsset before = m_Asset;
	if( !edit( m_Asset ) )
		return false;

	if( m_bGrouping && m_bGroupStarted )
	{
		m_bModified = true;
		return Rebuild();
	}

	m_bGroupStarted = m_bGrouping;
	PushUndoStep( Step{ std::string( label ), std::move( before ) } );
	return Rebuild();
}

bool EditableModel::ApplyToCollider( std::string_view label, const std::function<bool( ColliderData& )>& edit )
{
	EndLiveEdit();

	EditableModelAsset before = m_Asset;
	if( !edit( m_Asset.collider ) )
		return false;

	PushUndoStep( Step{ std::string( label ), std::move( before ) } );

	// Note: Its first joint needs a skeleton to bend
	if( !m_Asset.collider.joints.empty() && m_DrawData.skeletonData.IsEmpty() )
		return Rebuild( false );

	return true;
}

void EditableModel::UpdateLiveCollider( const std::function<void( ColliderData& )>& edit )
{
	if( m_bLiveEditing )
	{
		edit( m_Asset.collider );
	}
}

void EditableModel::BeginGroup()
{
	EndLiveEdit();
	m_bGrouping     = true;
	m_bGroupStarted = false;
}

void EditableModel::EndGroup()
{
	m_bGrouping     = false;
	m_bGroupStarted = false;
}

void EditableModel::SetMeshHidden( u32 meshIndex, bool bHidden )
{
	if( meshIndex >= m_Asset.meshes.size() )
		return;

	// Note: The same mesh is the one at the index with the name, in a step from before it was added or deleted it isn't
	const std::string name = m_Asset.meshes[meshIndex].name;
	auto              hide = [&]( EditableModelAsset& asset ) {
		if( meshIndex < asset.meshes.size() && asset.meshes[meshIndex].name == name )
		{
			asset.meshStates[meshIndex].bHidden = bHidden;
		}
	};
	for( Step& step : m_UndoSteps )
	{
		hide( step.asset );
	}
	for( Step& step : m_RedoSteps )
	{
		hide( step.asset );
	}
	hide( m_LiveEditStep.asset );
	hide( m_Asset );
}

void EditableModel::BeginLiveEdit( std::string_view label )
{
	EndLiveEdit();
	m_LiveEditStep = Step{ std::string( label ), m_Asset };
	m_bLiveEditing = true;
}

bool EditableModel::UpdateLiveEdit( const std::function<void( EditableModelAsset& )>& edit )
{
	if( !m_bLiveEditing )
		return false;

	edit( m_Asset );
	return Rebuild( false );
}

void EditableModel::EndLiveEdit()
{
	if( !m_bLiveEditing )
		return;

	m_bLiveEditing = false;
	PushUndoStep( std::move( m_LiveEditStep ) );
	m_LiveEditStep = Step();
}

void EditableModel::PushUndoStep( Step step )
{
	if( m_UndoSteps.size() >= kMaxUndoSteps )
	{
		m_UndoSteps.erase( m_UndoSteps.begin() );
	}

	m_UndoSteps.push_back( std::move( step ) );
	m_RedoSteps.clear();
	m_bModified = true;
}

const std::string& EditableModel::GetUndoLabel() const
{
	static const std::string kNone;
	return m_UndoSteps.empty() ? kNone : m_UndoSteps.back().label;
}

const std::string& EditableModel::GetRedoLabel() const
{
	static const std::string kNone;
	return m_RedoSteps.empty() ? kNone : m_RedoSteps.back().label;
}

bool EditableModel::Undo()
{
	EndLiveEdit();
	if( m_UndoSteps.empty() )
		return false;

	Step step = std::move( m_UndoSteps.back() );
	m_UndoSteps.pop_back();
	std::swap( m_Asset, step.asset );
	m_RedoSteps.push_back( std::move( step ) );
	m_bModified = true;
	return Rebuild();
}

bool EditableModel::Redo()
{
	EndLiveEdit();
	if( m_RedoSteps.empty() )
		return false;

	Step step = std::move( m_RedoSteps.back() );
	m_RedoSteps.pop_back();
	std::swap( m_Asset, step.asset );
	m_UndoSteps.push_back( std::move( step ) );
	m_bModified = true;
	return Rebuild();
}

bool EditableModel::Rebuild( bool bCountEdges )
{
	// Note: An edit that adds or removes meshes through ModelOperations rather than EditableModelAsset leaves them behind
	GAIA_ASSERT( m_Asset.meshStates.size() == m_Asset.meshes.size() );

	// Note: The joints of its collider can be bent, which moves its bones
	m_Asset.BuildModelData( m_DrawData, &m_Lookups, !m_Asset.collider.joints.empty() );
	++m_Revision;
	if( bCountEdges )
	{
		m_EdgeCount = m_Asset.GetEdgeCount();
	}

	if( m_GpuModel == nullptr )
	{
		// Note: Made from data, so it isn't one of the ResourceManager's models
		m_GpuModel = new_shared<Model>( m_SourcePath, ResourceState::New );
	}

	return m_GpuModel->Build( m_DrawData );
}

void EditableModel::ReleaseGpuModel()
{
	// Note: Built by hand, so its GPU buffers are freed by hand too
	if( m_GpuModel != nullptr )
	{
		m_GpuModel->UnloadInternal();
		m_GpuModel.reset();
	}
}

int EditableModel::GetBoneMesh( int bone ) const
{
	for( int meshIndex = 0; bone >= 0 && meshIndex < static_cast<int>( m_Asset.meshes.size() ); ++meshIndex )
	{
		if( m_Asset.meshes[meshIndex].bone == static_cast<u32>( bone ) )
			return meshIndex;
	}
	return -1;
}

const PolygonMesh* EditableModel::GetBoneGeometry( int bone ) const
{
	const int meshIndex = GetBoneMesh( bone );
	return meshIndex >= 0 ? &m_Asset.meshes[meshIndex].geometry : nullptr;
}
