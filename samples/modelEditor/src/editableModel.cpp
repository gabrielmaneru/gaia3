#include "editableModel.h"

#include <core/log.h>
#include <gfx/model.h>
#include <gfx/objFile.h>

#include <filesystem>

EditableModel::~EditableModel()
{
	ReleaseGpuModel();
}

bool EditableModel::Import( std::string_view pathView )
{
	// Note: A copy, as the path may be this model's own, like reopening its file, which is replaced below
	const std::string path( pathView );

	// Note: Only OBJ for now, the plan adds other formats through Assimp later
	const std::string extension = std::filesystem::path( path ).extension().string();
	if( extension != ".obj" && extension != ".OBJ" )
	{
		GAIA_ERROR( "Model Editor: can't import {}, only .obj files are supported for now", path );
		return false;
	}

	PolygonMesh mesh;
	if( !ObjFile::Import( path, mesh ) )
		return false;

	// Note: A new GPU model too, it is named after the file it came from
	ReleaseGpuModel();
	m_bLiveEditing = false;
	m_Mesh         = std::move( mesh );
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
	m_Mesh      = PolygonMesh();
	m_DrawData  = ModelData();
	m_Lookups   = PolygonMeshLookups();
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

	std::filesystem::path filePath( path );
	if( !filePath.has_extension() )
	{
		filePath.replace_extension( ".obj" );
	}

	if( !ObjFile::Export( filePath.string(), m_Mesh ) )
		return false;

	// Note: The GPU model keeps the old name, it is only a copy to draw
	m_SourcePath = filePath.string();
	m_Name       = filePath.stem().string();
	m_bModified  = false;
	GAIA_INFO( "Model Editor: saved {}", m_SourcePath );
	return true;
}

bool EditableModel::Apply( std::string_view label, const std::function<bool( PolygonMesh& )>& edit )
{
	EndLiveEdit();

	PolygonMesh before = m_Mesh;
	if( !edit( m_Mesh ) )
		return false;

	PushUndoStep( Step{ std::string( label ), std::move( before ) } );
	return Rebuild();
}

void EditableModel::BeginLiveEdit( std::string_view label )
{
	EndLiveEdit();
	m_LiveEditStep = Step{ std::string( label ), m_Mesh };
	m_bLiveEditing = true;
}

bool EditableModel::UpdateLiveEdit( const std::function<void( PolygonMesh& )>& edit )
{
	if( !m_bLiveEditing )
		return false;

	edit( m_Mesh );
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

	// Note: The current polygons become the redo step, under the same label
	Step step = std::move( m_UndoSteps.back() );
	m_UndoSteps.pop_back();
	std::swap( m_Mesh, step.mesh );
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
	std::swap( m_Mesh, step.mesh );
	m_UndoSteps.push_back( std::move( step ) );
	m_bModified = true;
	return Rebuild();
}

bool EditableModel::Rebuild( bool bCountEdges )
{
	m_Mesh.BuildModelData( m_DrawData, &m_Lookups );
	if( bCountEdges )
	{
		m_EdgeCount = m_Mesh.GetEdges().size();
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
