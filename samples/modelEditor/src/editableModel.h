#pragma once

#include <gfx/modelData.h>
#include <gfx/polygonMesh.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

class Model;

// Note: The model being edited: its PolygonMesh, which edits change, the ModelData built from it to draw, and the GPU
// Model uploaded from that. Both are built again after every change. Each edit keeps a copy of the polygons from
// before it, so it can be undone
class EditableModel
{
public:
	// Note: How many edits can be undone. Each keeps a whole copy of the polygons, a few MB for Sponza
	static constexpr u64 kMaxUndoSteps = 16;

	EditableModel() = default;
	~EditableModel();

	EditableModel( const EditableModel& )            = delete;
	EditableModel& operator=( const EditableModel& ) = delete;

	// Note: Reads a model file, keeping the current model when it fails. Starts a new undo history
	bool Import( std::string_view path );

	// Note: Back to no model
	void Clear();

	// Note: Writes the polygons as an .obj file, adding the extension when the path has none. SaveAs makes the file the
	// model's from then on, Save writes back to the file it came from
	bool Save();
	bool SaveAs( std::string_view path );

	// Note: True once an edit changed the model since it was opened or saved
	bool IsModified() const { return m_bModified; }

	// Note: Runs edit on the polygons and rebuilds the rest. edit returns false when it changed nothing, then no undo
	// step is kept. label names the step in the Edit menu
	bool Apply( std::string_view label, const std::function<bool( PolygonMesh& )>& edit );

	// Note: An edit made over many frames, like dragging vertices with the gizmo, kept as one undo step. Begin keeps
	// the polygons as they were, each Update changes them and shows the result, and End keeps the step. Updates leave
	// the polygons' layout alone, so edges aren't counted again
	void BeginLiveEdit( std::string_view label );
	bool UpdateLiveEdit( const std::function<void( PolygonMesh& )>& edit );
	void EndLiveEdit();
	bool IsLiveEditing() const { return m_bLiveEditing; }

	bool               CanUndo() const { return !m_UndoSteps.empty(); }
	bool               CanRedo() const { return !m_RedoSteps.empty(); }
	const std::string& GetUndoLabel() const;
	const std::string& GetRedoLabel() const;
	bool               Undo();
	bool               Redo();

	bool IsEmpty() const { return m_Mesh.polygons.empty(); }

	const PolygonMesh&        GetMesh() const { return m_Mesh; }
	const ModelData&          GetDrawData() const { return m_DrawData; }
	const PolygonMeshLookups& GetLookups() const { return m_Lookups; }
	u64                       GetEdgeCount() const { return m_EdgeCount; }

	const std::string&   GetName() const { return m_Name; }
	const std::string&   GetSourcePath() const { return m_SourcePath; }
	const shared<Model>& GetGpuModel() const { return m_GpuModel; }

private:
	struct Step
	{
		std::string label;
		PolygonMesh mesh;
	};

	// Note: Builds the drawing data from m_Mesh and uploads it, needs the OpenGL context
	bool Rebuild( bool bCountEdges = true );
	void ReleaseGpuModel();
	void PushUndoStep( Step step );

	PolygonMesh        m_Mesh;
	ModelData          m_DrawData;
	PolygonMeshLookups m_Lookups;
	u64                m_EdgeCount = 0;

	std::string   m_Name;
	std::string   m_SourcePath;
	shared<Model> m_GpuModel;

	std::vector<Step> m_UndoSteps;
	std::vector<Step> m_RedoSteps;

	bool m_bLiveEditing = false;
	Step m_LiveEditStep;
	bool m_bModified = false;
};
