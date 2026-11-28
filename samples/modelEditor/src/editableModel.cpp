#include "editableModel.h"

#include <core/log.h>
#include <gfx/model.h>
#include <gfx/model/fbxFile.h>
#include <gfx/model/fbxDocument.h>
#include <gfx/model/objFile.h>

#include <algorithm>
#include <cctype>
#include <filesystem>

namespace
{
std::string GetLowerExtension( std::string_view path )
{
	std::string extension = std::filesystem::path( path ).extension().string();
	std::transform( extension.begin(), extension.end(), extension.begin(), []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
	return extension;
}
} // namespace

void EditableModel::WarnAboutObjLosses() const
{
	// Note: OBJ keeps polygons and material names only, its geometry lands where the nodes put it
	u64 nodesWithoutGeometry = 0;
	for( const ModelNode& node : m_Asset.nodes )
	{
		nodesWithoutGeometry += node.geometry >= m_Asset.geometries.size() ? 1 : 0;
	}

	bool bHasSkinOrAnimation = false;
	if( m_Asset.sourceDocument != nullptr )
	{
		if( const FbxNode* objects = m_Asset.sourceDocument->FindNode( "Objects" ) )
		{
			bHasSkinOrAnimation = objects->FindChild( "Deformer" ) != nullptr || objects->FindChild( "AnimationStack" ) != nullptr;
		}
	}

	if( nodesWithoutGeometry > 0 || bHasSkinOrAnimation || !m_Asset.materials.empty() )
	{
		GAIA_WARN( "Model Editor: OBJ can't keep {} nodes without a geometry, the hierarchy{}{}, they are left out of the saved file", nodesWithoutGeometry,
		           bHasSkinOrAnimation ? ", skins and animation" : "", !m_Asset.materials.empty() ? ", and the materials stored in the model, which only keep their names" : "" );
	}
}

EditableModel::~EditableModel()
{
	ReleaseGpuModel();
}

bool EditableModel::Import( std::string_view pathView )
{
	// Note: A copy, as the path may be this model's own, like reopening its file, which is replaced below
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

	// Note: A new GPU model too, it is named after the file it came from
	ReleaseGpuModel();
	m_bLiveEditing = false;
	m_Asset        = std::move( asset );
	m_SourcePath   = path;
	m_Name         = std::filesystem::path( path ).stem().string();
	m_UndoSteps.clear();
	m_RedoSteps.clear();
	m_bModified = false;
	return Rebuild();
}

void EditableModel::Clear()
{
	ReleaseGpuModel();
	m_bLiveEditing = false;
	m_Asset     = ModelAsset();
	m_DrawData  = ModelData();
	m_Lookups   = ModelAssetLookups();
	m_EdgeCount = 0;
	m_Name.clear();
	m_SourcePath.clear();
	m_UndoSteps.clear();
	m_RedoSteps.clear();
	m_bModified = false;
}

bool EditableModel::Save()
{
	if( m_SourcePath.empty() )
	{
		GAIA_ERROR( "Model Editor: the model has no file yet, use Save As" );
		return false;
	}

	return SaveAs( m_SourcePath );
}

bool EditableModel::SaveAs( std::string_view path )
{
	EndLiveEdit();

	// Note: Without an extension the model keeps the format it came from
	std::filesystem::path filePath( path );
	if( !filePath.has_extension() )
	{
		filePath.replace_extension( m_Asset.sourceDocument != nullptr ? ".fbx" : ".obj" );
	}

	const std::string extension = GetLowerExtension( filePath.string() );
	if( extension == ".fbx" )
	{
		if( !FbxFile::Export( filePath.string(), m_Asset ) )
			return false;
	}
	else
	{
		WarnAboutObjLosses();
		if( !ObjFile::Export( filePath.string(), m_Asset ) )
			return false;
	}

	// Note: The GPU model keeps the old name, it is only a copy to draw
	m_SourcePath = filePath.string();
	m_Name       = filePath.stem().string();
	m_bModified  = false;
	GAIA_INFO( "Model Editor: saved {}", m_SourcePath );
	return true;
}

bool EditableModel::Apply( std::string_view label, const std::function<bool( ModelAsset& )>& edit )
{
	EndLiveEdit();

	ModelAsset before = m_Asset;
	if( !edit( m_Asset ) )
		return false;

	PushUndoStep( Step{ std::string( label ), std::move( before ) } );
	return Rebuild();
}

void EditableModel::BeginLiveEdit( std::string_view label )
{
	EndLiveEdit();
	m_LiveEditStep = Step{ std::string( label ), m_Asset };
	m_bLiveEditing = true;
}

bool EditableModel::UpdateLiveEdit( const std::function<void( ModelAsset& )>& edit )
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
	// Note: The oldest step goes once the history is full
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

	// Note: The current asset becomes the redo step, under the same label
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
	m_Asset.BuildModelData( m_DrawData, &m_Lookups );
	if( bCountEdges )
	{
		m_EdgeCount = m_Asset.GetEdgeCount();
	}

	if( m_GpuModel == nullptr )
	{
		// Note: Made from data rather than loaded, so it isn't one of the ResourceManager's models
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

const PolygonMesh* EditableModel::GetNodeGeometry( int nodeIndex ) const
{
	if( nodeIndex < 0 || nodeIndex >= static_cast<int>( m_Asset.nodes.size() ) )
		return nullptr;

	const u32 geometry = m_Asset.nodes[nodeIndex].geometry;
	return geometry < m_Asset.geometries.size() ? &m_Asset.geometries[geometry] : nullptr;
}