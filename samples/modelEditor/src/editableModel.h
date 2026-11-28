#pragma once

#include <gfx/model/modelData.h>
#include <gfx/model/modelAsset.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

class Model;

// Note: The model being edited: its ModelAsset, which edits change, the ModelData built from it to draw, and the GPU
// Model uploaded from that. Both are built again after every change. Each edit keeps a copy of the asset from before
// it, so it can be undone
class EditableModel
{
public:
	// Note: How many edits can be undone. Each keeps a whole copy of the asset, a few MB for Sponza
	static constexpr u64 kMaxUndoSteps = 16;

	EditableModel() = default;
	~EditableModel();

	EditableModel( const EditableModel& )            = delete;
	EditableModel& operator=( const EditableModel& ) = delete;

	// Note: Reads a model file, keeping the current model when it fails. Starts a new undo history
	bool Import( std::string_view path );

	// Note: Back to no model
	void Clear();

	// Note: Writes the asset as an .obj or .fbx file, by the path's extension, or the format the model came from when it
	// has none. SaveAs makes the file the model's from then on, Save writes back to the file it came from
	bool Save();
	bool SaveAs( std::string_view path );

	// Note: True once an edit changed the model since it was opened or saved
	bool IsModified() const { return m_bModified; }

	// Note: Runs edit on the asset and rebuilds the rest. edit returns false when it changed nothing, then no undo
	// step is kept. label names the step in the Edit menu
	bool Apply( std::string_view label, const std::function<bool( ModelAsset& )>& edit );

	// Note: An edit made over many frames, like dragging vertices with the gizmo, kept as one undo step. Begin keeps
	// the asset as it was, each Update changes it and shows the result, and End keeps the step. Updates leave the
	// polygons' layout alone, so edges aren't counted again
	void BeginLiveEdit( std::string_view label );
	bool UpdateLiveEdit( const std::function<void( ModelAsset& )>& edit );
	void EndLiveEdit();
	bool IsLiveEditing() const { return m_bLiveEditing; }

	bool               CanUndo() const { return !m_UndoSteps.empty(); }
	bool               CanRedo() const { return !m_RedoSteps.empty(); }
	const std::string& GetUndoLabel() const;
	const std::string& GetRedoLabel() const;
	bool               Undo();
	bool               Redo();

	bool IsEmpty() const { return m_Asset.IsEmpty(); }

	const ModelAsset&        GetAsset() const { return m_Asset; }
	const ModelData&         GetDrawData() const { return m_DrawData; }
	const ModelAssetLookups& GetLookups() const { return m_Lookups; }
	u64                      GetEdgeCount() const { return m_EdgeCount; }

	// Note: The geometry a node draws, nullptr for an index out of range or a node without one
	const PolygonMesh* GetNodeGeometry( int nodeIndex ) const;

	const std::string&   GetName() const { return m_Name; }
	const std::string&   GetSourcePath() const { return m_SourcePath; }
	const shared<Model>& GetGpuModel() const { return m_GpuModel; }

private:
	struct Step
	{
		std::string label;
		ModelAsset  asset;
	};

	// Note: Builds the drawing data from m_Asset and uploads it, needs the OpenGL context
	bool Rebuild( bool bCountEdges = true );
	void ReleaseGpuModel();

	// Note: Logs what an OBJ file can't hold of the model, before saving one
	void WarnAboutObjLosses() const;
	void PushUndoStep( Step step );

	ModelAsset        m_Asset;
	ModelData         m_DrawData;
	ModelAssetLookups m_Lookups;
	u64               m_EdgeCount = 0;

	std::string   m_Name;
	std::string   m_SourcePath;
	shared<Model> m_GpuModel;

	std::vector<Step> m_UndoSteps;
	std::vector<Step> m_RedoSteps;

	bool m_bLiveEditing = false;
	Step m_LiveEditStep;
	bool m_bModified = false;
};
