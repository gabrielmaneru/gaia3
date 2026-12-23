#pragma once

#include "editableModelSource.h"

#include <core/model/modelDefinition.h>
#include <core/model/modelDrawData.h>
#include <core/model/modelSource.h>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

class Model;

// The model being edited, its definition, draw data and GPU model rebuilt after every change, with undo
class EditableModel
{
public:
	// Note: Each keeps a whole copy of the source, a few MB for Sponza
	static constexpr u64 kMaxUndoSteps = 16;

	EditableModel() = default;
	~EditableModel();

	EditableModel( const EditableModel& )            = delete;
	EditableModel& operator=( const EditableModel& ) = delete;

	// Note: A .gmodel, the editor's own file. Keeps the current model when it fails, starts a new undo history
	bool Load( std::string_view path );

	// Note: An .obj or .fbx, which has no .gmodel until it is saved. Like Load otherwise
	bool Import( std::string_view path );

	void Clear();

	// Note: To the .gmodel it was loaded from or last saved as, SaveAs gives the path .gmodel when it has no extension
	bool Save();
	bool SaveAs( std::string_view path );

	// Note: An .obj or .fbx by the path's extension, .fbx without one. The model stays unsaved
	bool Export( std::string_view path );

	bool IsModified() const { return m_bModified; }

	// Note: edit returns false when it changed nothing, then no undo step is kept
	bool Apply( std::string_view label, const std::function<bool( EditableModelSource& )>& edit );

	// Note: Not an edit, so it isn't undone and doesn't need saving. The undo steps' same mesh changes too
	void SetMeshHidden( u32 meshIndex, bool bHidden );

	// Note: Like Apply and UpdateLiveEdit, without making the drawn model again, as only the first joint changes it
	bool ApplyToCollider( std::string_view label, const std::function<bool( ColliderData& )>& edit );
	void UpdateLiveCollider( const std::function<void( ColliderData& )>& edit );

	// Note: The edits in between are one undo step, under the first one's label
	void BeginGroup();
	void EndGroup();

	// Note: Many frames of an edit, like a gizmo drag, kept as one undo step
	void BeginLiveEdit( std::string_view label );
	bool UpdateLiveEdit( const std::function<void( EditableModelSource& )>& edit );
	void EndLiveEdit();
	bool IsLiveEditing() const { return m_bLiveEditing; }

	bool               CanUndo() const { return !m_UndoSteps.empty(); }
	bool               CanRedo() const { return !m_RedoSteps.empty(); }
	const std::string& GetUndoLabel() const;
	const std::string& GetRedoLabel() const;
	bool               Undo();
	bool               Redo();

	bool IsEmpty() const { return m_Source.IsEmpty(); }

	const EditableModelSource& GetSource() const { return m_Source; }
	const ModelDrawData&       GetDrawData() const { return m_DrawData; }

	// Note: As it is drawn, empty for a model nothing moves
	const SkeletonData& GetSkeletonData() const { return m_Definition.skeletonData; }

	const ModelSource::Lookups& GetLookups() const { return m_Lookups; }
	u64                         GetEdgeCount() const { return m_EdgeCount; }

	// Note: Another one each time the model changes, for what is worked out from it
	u64 GetRevision() const { return m_Revision; }

	// Note: The editor shows a bone and the mesh it carries as one row, so it keeps at most one mesh per bone, -1 for none
	int                GetBoneMesh( int bone ) const;
	const PolygonMesh* GetBoneGeometry( int bone ) const;

	const std::string& GetName() const { return m_Name; }
	const std::string& GetSourcePath() const { return m_SourcePath; }
	const std::string& GetExportPath() const { return m_ExportPath; }

	// Note: The assets folder its file is in, the project's for a new one
	std::string GetFolder() const;

	const shared<Model>& GetGpuModel() const { return m_GpuModel; }

private:
	struct Step
	{
		std::string         label;
		EditableModelSource source;
	};

	// Note: Needs the OpenGL context
	bool Rebuild( bool bCountEdges = true );
	void ReleaseGpuModel();

	void WarnAboutObjLosses() const;

	// Note: A new model, without undo history or a GPU model yet
	void Replace( EditableModelSource source, const std::string& path );
	void PushUndoStep( Step step );

	EditableModelSource  m_Source;
	ModelDefinition      m_Definition;
	ModelDrawData        m_DrawData;
	ModelSource::Lookups m_Lookups;
	u64                  m_EdgeCount = 0;
	u64                  m_Revision  = 0;

	std::string   m_Name;
	std::string   m_SourcePath;
	std::string   m_ExportPath; // Note: The file imported or last exported, where Export starts
	shared<Model> m_GpuModel;

	std::vector<Step> m_UndoSteps;
	std::vector<Step> m_RedoSteps;

	bool m_bGrouping     = false;
	bool m_bGroupStarted = false;

	bool m_bLiveEditing = false;
	Step m_LiveEditStep;
	bool m_bModified = false;
};
