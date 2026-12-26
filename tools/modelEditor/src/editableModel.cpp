#include "editableModel.h"

#include "bodyOperations.h"
#include "gmodelFile.h"
#include "modelOperations.h"

#include <app/app.h>
#include <core/gfx/material.h>
#include <core/gfx/model.h>
#include <core/model/formats/fbxFile.h>
#include <core/model/formats/objFile.h>
#include <core/physics/colliderAsset.h>
#include <core/system/log.h>
#include <core/utils/containers.h>
#include <core/utils/text.h>

#include <algorithm>
#include <filesystem>

namespace
{
std::string GetLowerExtension( std::string_view path )
{
	return ToLower( std::filesystem::path( path ).extension().string() );
}

// Note: FBX files can't name .mtl libraries, so the materials that the meshes use are copied from them into the model
void AddLibraryMaterials( ModelSource& source )
{
	ResourceManager& manager = App::GetSession().GetResourceManager();
	for( const ModelSource::Mesh& mesh : source.meshes )
	{
		for( const std::string& slot : mesh.geometry.GetMaterialSlots() )
		{
			for( u64 i = 0; i < source.materialLibraries.size() && !slot.empty() && source.FindMaterial( slot ) == nullptr; ++i )
			{
				const shared<Material> library = manager.FindResource<Material>( std::filesystem::path( source.materialLibraries[i] ).stem().string(), true );
				if( const MaterialEntry* entry = library != nullptr ? library->FindEntry( slot ) : nullptr )
				{
					source.materials.push_back( entry->data );
				}
			}
		}
	}
}

// Note: The bones can be in another order when the file is exported again, so the bodies find them by name
void WarnAboutMissingBones( EditableModelSource& source )
{
	for( const std::string& label : BodyOperations::FindBones( source.collider, source ) )
	{
		GAIA_WARN( "Model Editor: the model has no bone {}, so the body of the collider that moved it has none", label );
	}
}
} // namespace

void EditableModel::WarnAboutObjLosses() const
{
	// Note: OBJ files only keep the polygons and the names of the materials
	u64 bonesWithoutMesh = 0;
	for( u32 bone = 0; bone < m_Source.GetBoneCount(); ++bone )
	{
		bonesWithoutMesh += GetBoneMesh( static_cast<int>( bone ) ) < 0 ? 1 : 0;
	}

	const bool bHasSkinOrAnimation = !m_Source.animationLib.IsEmpty() || m_Source.HasSkins();
	if( bonesWithoutMesh > 0 || bHasSkinOrAnimation || !m_Source.materials.empty() )
	{
		GAIA_WARN( "Model Editor: OBJ can't keep {} bones without a mesh, the hierarchy{}{}, they are left out of the saved file", bonesWithoutMesh, bHasSkinOrAnimation ? ", skins and animation" : "", !m_Source.materials.empty() ? ", and the materials stored in the model, which only keep their names" : "" );
	}
}

void EditableModel::WarnAboutUnsavedClips() const
{
	if( m_AnimationFiles.AreClipsChanged( m_Source, GetPath() ) )
	{
		GAIA_WARN( "Model Editor: the clips that were shown had changes that aren't saved. Undo brings them back" );
	}
}

void EditableModel::UpdateSkeletonState()
{
	m_bSkeletonChanged = m_AnimationFiles.IsSkeletonChanged( m_Source, GetPath() );
	m_bHasSkeletonFile = m_AnimationFiles.HasSkeletonFile( m_Source, GetPath() );
}

EditableModel::EditableModel()
    : m_AnimationFiles( App::GetSession().GetResourceManager() )
{
}

EditableModel::~EditableModel()
{
	ReleaseGpuModel();
}

bool EditableModel::Import( std::string_view pathView )
{
	// Note: Copied, as pathView can point to this model's own path, which is replaced below
	const std::string path( pathView );

	const std::string extension = GetLowerExtension( path );
	ModelSource       source;
	if( extension == ".obj" )
	{
		if( !ObjFile::Import( path, source ) )
			return false;
	}
	else if( extension == ".fbx" )
	{
		if( !FbxFile::Import( path, source ) )
			return false;
	}
	else
	{
		GAIA_ERROR( "Model Editor: can't import {}, only .obj and .fbx files are supported", path );
		return false;
	}

	// Note: Uses the collider with its name in the same assets folder, and first the one next to it. Another assets folder can have a different
	// model with that name
	EditableModelSource    model( std::move( source ) );
	const ResourceManager& manager  = App::GetSession().GetResourceManager();
	const std::string      folder   = manager.Editor_FindFolder( path );
	const std::string      collider = manager.Editor_FindFile<ColliderAsset>( std::filesystem::path( path ).replace_extension( ".collider" ).lexically_relative( folder ).generic_string(), folder );
	if( !collider.empty() && !ColliderAsset::ReadFile( collider, model.collider ) )
	{
		GAIA_WARN( "Model Editor: {} isn't a valid collider, so the model comes without one", collider );
	}
	m_AnimationFiles.Open( model, path );
	WarnAboutMissingBones( model );

	Replace( std::move( model ), path );
	m_SourcePath.clear();
	m_ExportPath = path;
	return Rebuild();
}

std::string EditableModel::GetFolder() const
{
	const ResourceManager& manager = App::GetSession().GetResourceManager();
	const std::string      folder  = manager.Editor_FindFolder( GetPath() );
	return folder.empty() ? manager.GetAppPath() : folder;
}

bool EditableModel::Load( std::string_view pathView )
{
	const std::string   path( pathView );
	EditableModelSource source;
	if( !GModelFile::Load( path, source ) )
		return false;

	m_AnimationFiles.Open( source, path );
	WarnAboutMissingBones( source );

	Replace( std::move( source ), path );
	m_SourcePath = path;
	m_ExportPath.clear();
	return Rebuild();
}

void EditableModel::Replace( EditableModelSource source, const std::string& path )
{
	ReleaseGpuModel();
	m_bLiveEditing = false;
	m_NewBones.clear();
	m_Source = std::move( source );
	m_Name   = std::filesystem::path( path ).stem().string();
	m_UndoSteps.clear();
	m_RedoSteps.clear();
	m_bModified     = false;
	m_bEditSkeleton = false;
}

void EditableModel::Clear()
{
	ReleaseGpuModel();
	m_bLiveEditing = false;
	m_Source       = EditableModelSource();
	m_Definition   = ModelDefinition();
	m_DrawData     = ModelDrawData();
	m_Lookups      = ModelSource::Lookups();
	m_EdgeCount    = 0;
	++m_Revision;
	m_Name.clear();
	m_SourcePath.clear();
	m_ExportPath.clear();
	m_UndoSteps.clear();
	m_RedoSteps.clear();
	m_bModified        = false;
	m_bSkeletonChanged = false;
	m_bHasSkeletonFile = false;
	m_bEditSkeleton    = false;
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
	if( !m_AnimationFiles.Save( m_Source, filePath.string() ) || !GModelFile::Save( filePath.string(), m_Source ) )
		return false;

	// Note: The GPU model keeps its old name, which doesn't matter as it is only used to draw
	m_SourcePath = filePath.string();
	m_Name       = filePath.stem().string();
	m_bModified  = false;
	UpdateSkeletonState();
	GAIA_INFO( "Model Editor: saved {}", m_SourcePath );
	return true;
}

bool EditableModel::Export( std::string_view path, bool bClips )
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
		if( !m_AnimationFiles.Save( m_Source, filePath.string() ) )
			return false;

		ModelSource exported = m_Source;
		AddLibraryMaterials( exported );
		if( !bClips )
		{
			exported.animationLib.clips.clear();
		}
		if( !FbxFile::Export( filePath.string(), exported ) )
			return false;
	}
	else
	{
		WarnAboutObjLosses();
		if( !ObjFile::Export( filePath.string(), m_Source ) )
			return false;
	}

	m_ExportPath = filePath.string();
	UpdateSkeletonState();
	GAIA_INFO( "Model Editor: exported {}", m_ExportPath );
	return true;
}

bool EditableModel::SaveClips()
{
	EndLiveEdit();
	if( !m_AnimationFiles.Save( m_Source, GetPath() ) )
		return false;

	UpdateSkeletonState();
	return true;
}

bool EditableModel::UseSkeleton( const std::string& name )
{
	m_bEditSkeleton = false;
	return Apply( "Use Skeleton", [this, &name]( EditableModelSource& source ) { return m_AnimationFiles.UseSkeleton( source, name, GetPath() ); } );
}

bool EditableModel::UseClips( const std::string& name )
{
	WarnAboutUnsavedClips();
	return Apply( "Use Clips", [this, &name]( EditableModelSource& source ) { return m_AnimationFiles.UseClips( source, name, GetPath() ); } );
}

bool EditableModel::MakeNewSkeleton( const std::string& name )
{
	if( name.empty() || Contains( GetSkeletonNames(), name ) )
		return false;

	// Note: The clips were for the other skeleton, so they get their own file too
	return Apply( "New Skeleton", [&name]( EditableModelSource& source ) {
		source.skeletonName = name;
		source.clipsName.clear();
		return true;
	} );
}

bool EditableModel::MakeNewClips( const std::string& name, bool bKeepClips )
{
	if( name.empty() || m_AnimationFiles.HasClips( name, GetPath() ) )
		return false;

	if( !bKeepClips )
	{
		WarnAboutUnsavedClips();
	}
	return Apply( "New Clips", [&name, bKeepClips]( EditableModelSource& source ) {
		source.clipsName = name;
		if( !bKeepClips )
		{
			source.animationLib.clips.clear();
		}
		return true;
	} );
}

bool EditableModel::Apply( std::string_view label, const std::function<bool( EditableModelSource& )>& edit )
{
	EndLiveEdit();

	EditableModelSource before = m_Source;
	if( !edit( m_Source ) )
		return false;

	if( IsSkeletonLocked() && m_Source.skeletonName == before.skeletonName )
	{
		const std::string change = AnimationFiles::KeepSkeleton( before, m_Source );
		if( !change.empty() )
		{
			m_Source     = std::move( before );
			m_LockedEdit = "After " + std::string( label ) + " the model wouldn't match " + m_Source.skeletonName + ".skel: " + change;
			return false;
		}
	}

	m_NewBones = m_Source.SortBones();
	if( std::is_sorted( m_NewBones.begin(), m_NewBones.end() ) )
	{
		m_NewBones.clear();
	}

	if( m_bGrouping && m_bGroupStarted )
	{
		m_bModified = true;
		return Rebuild();
	}

	m_bGroupStarted = m_bGrouping;
	PushUndoStep( Step{ std::string( label ), std::move( before ), m_NewBones } );
	return Rebuild();
}

bool EditableModel::ApplyToCollider( std::string_view label, const std::function<bool( ColliderData& )>& edit )
{
	EndLiveEdit();

	EditableModelSource before = m_Source;
	if( !edit( m_Source.collider ) )
		return false;

	PushUndoStep( Step{ std::string( label ), std::move( before ) } );

	// Note: The first joint gives the model a skeleton, as the bodies can be bent to test it
	if( !m_Source.collider.joints.empty() && m_Definition.skeletonData.IsEmpty() )
		return Rebuild( false );

	return true;
}

void EditableModel::UpdateLiveCollider( const std::function<void( ColliderData& )>& edit )
{
	if( m_bLiveEditing )
	{
		edit( m_Source.collider );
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
	if( meshIndex >= m_Source.meshes.size() )
		return;

	// Note: The same mesh has the same index and name in an undo step. In a step from before it was added or deleted it can't be found
	const std::string name = m_Source.meshes[meshIndex].name;
	auto              hide = [&]( EditableModelSource& source ) {
		if( meshIndex < source.meshes.size() && source.meshes[meshIndex].name == name )
		{
			source.meshStates[meshIndex].bHidden = bHidden;
		}
	};
	for( Step& step : m_UndoSteps )
	{
		hide( step.source );
	}
	for( Step& step : m_RedoSteps )
	{
		hide( step.source );
	}
	hide( m_LiveEditStep.source );
	hide( m_Source );
}

void EditableModel::BeginLiveEdit( std::string_view label )
{
	EndLiveEdit();
	m_LiveEditStep = Step{ std::string( label ), m_Source };
	m_bLiveEditing = true;
}

bool EditableModel::UpdateLiveEdit( const std::function<void( EditableModelSource& )>& edit )
{
	if( !m_bLiveEditing )
		return false;

	edit( m_Source );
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
	std::swap( m_Source, step.source );
	m_NewBones.assign( step.newBones.size(), 0 );
	for( u32 i = 0; i < step.newBones.size(); ++i )
	{
		m_NewBones[step.newBones[i]] = i;
	}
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
	std::swap( m_Source, step.source );
	m_NewBones = step.newBones;
	m_UndoSteps.push_back( std::move( step ) );
	m_bModified = true;
	return Rebuild();
}

bool EditableModel::Rebuild( bool bCountEdges )
{
	// Note: Fails when an edit adds or removes meshes with ModelOperations instead of the functions of EditableModelSource
	GAIA_ASSERT( m_Source.meshStates.size() == m_Source.meshes.size() );

	// Note: With joints the bodies can be bent, which moves the bones, so the model needs a skeleton
	m_Source.Build( m_Definition, m_DrawData, &m_Lookups, !m_Source.collider.joints.empty() );
	++m_Revision;
	if( bCountEdges )
	{
		m_EdgeCount = ModelOperations::GetEdgeCount( m_Source );
		UpdateSkeletonState();
	}

	if( m_GpuModel == nullptr )
	{
		// Note: Made from data, so the ResourceManager doesn't know it
		m_GpuModel = new_shared<Model>( m_SourcePath, ResourceState::New );
	}

	// Note: Not checked against the .skel here, as the bones can be different until it is saved
	ModelDefinition definition = m_Definition;
	definition.skeletonName.clear();
	m_GpuModel->Build( std::move( definition ), m_DrawData );
	return App::GetSession().GetResourceManager().LinkResource( *m_GpuModel );
}

void EditableModel::ReleaseGpuModel()
{
	// Note: Released now, as the preview still holds the model until it gets the next one
	if( m_GpuModel != nullptr )
	{
		m_GpuModel->UnloadInternal();
		m_GpuModel.reset();
	}
}

int EditableModel::GetBoneMesh( int bone ) const
{
	for( int meshIndex = 0; bone >= 0 && meshIndex < static_cast<int>( m_Source.meshes.size() ); ++meshIndex )
	{
		if( m_Source.meshes[meshIndex].bone == static_cast<u32>( bone ) )
			return meshIndex;
	}
	return -1;
}

const PolygonMesh* EditableModel::GetBoneGeometry( int bone ) const
{
	const int meshIndex = GetBoneMesh( bone );
	return meshIndex >= 0 ? &m_Source.meshes[meshIndex].geometry : nullptr;
}
